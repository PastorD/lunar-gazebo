"""Measure six CPU and OpenGL shading paths on identical low-Sun inputs."""

import argparse
import json
import platform
from importlib.metadata import version
from pathlib import Path
from statistics import median
from time import perf_counter_ns
from typing import Any

import numpy as np
from numpy.typing import NDArray

from lunar_sim.gpu import GPUPhotometry
from lunar_sim.photometry import MODELS, shade


def _cpu() -> str:
    path = Path("/proc/cpuinfo")
    if path.exists():
        for row in path.read_text().splitlines():
            if row.startswith("model name"):
                return row.split(":", 1)[-1].strip()
    return platform.processor() or platform.machine()


def _scene(
    count: int, seed: int
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]]:
    """Lit, visible samples as passed from the terrain intersection pass."""
    rng = np.random.default_rng(seed)
    altitude = np.radians(5.5)
    sun = np.array([np.cos(altitude), 0.0, np.sin(altitude)])
    normals = np.column_stack(
        (
            rng.uniform(-0.09, 0.35, count),
            rng.uniform(-0.3, 0.3, count),
            np.ones(count),
        )
    )
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    view = rng.normal(size=(count, 3))
    # Fold directions below the tangent plane into the visible hemisphere.
    dot = (view * normals).sum(axis=1, keepdims=True)
    view -= 2 * np.minimum(dot, 0) * normals
    view /= np.linalg.norm(view, axis=1, keepdims=True)
    return normals, sun, view, rng.uniform(0.7, 1.3, count)


def benchmark(
    samples: int = 65536, repeat: int = 9, seed: int = 42, require_hardware: bool = True
) -> dict[str, Any]:
    """Exclude compilation and allocation. Intentionally retain upload and readback."""
    if samples < 1 or repeat < 1:
        raise ValueError("Choose positive sample and repeat counts")
    normals, sun, view, albedo = _scene(samples, seed)
    with GPUPhotometry(require_hardware=require_hardware) as gl:
        result: dict[str, Any] = {
            "processor": _cpu(),
            "renderer": gl.renderer,
            "vendor": gl.vendor,
            "gl_version": gl.version,
            "software_renderer": gl.software,
            "python": platform.python_version(),
            "numpy": np.__version__,
            "moderngl": version("moderngl"),
            "samples": samples,
            "seed": seed,
            "repeat": repeat,
            "description": "Median shading milliseconds. GL total includes host packing, upload, compute and readback. Separate synchronized stage medians are nonadditive. Excludes Embree and Gazebo.",
            "models": {},
        }
        for model in MODELS:
            args = (normals, sun, view, model)
            # Warm the driver and CPU paths, and compare the actual timed data.
            cpu = shade(*args, relative_albedo=albedo)
            output = gl.shade(*args, relative_albedo=albedo)
            np.testing.assert_allclose(output, cpu, rtol=2e-4, atol=2e-5)
            error = np.abs(cpu - output)
            timings: dict[str, list[float]] = {"cpu": [], "gl": []}
            stages = []
            for i in range(repeat):
                funcs = [("cpu", shade), ("gl", gl.shade)]
                if i % 2:
                    funcs.reverse()
                for key, func in funcs:
                    start = perf_counter_ns()
                    func(*args, relative_albedo=albedo)
                    timings[key].append((perf_counter_ns() - start) * 1e-6)
            # Finish after each transfer or kernel here only. This synchronizes
            # driver work without contaminating the total wall-time measurement.
            for _ in range(repeat):
                _, stage = gl.profile(*args, relative_albedo=albedo)
                stages.append(stage)
            cpu_ms, gl_ms = median(timings["cpu"]), median(timings["gl"])
            result["models"][model] = {
                "cpu_ms": round(cpu_ms, 6),
                "gl_total_ms": round(gl_ms, 6),
                "cpu_over_gl": round(cpu_ms / gl_ms, 4),
                "stages_ms": {k: round(median(item[k] for item in stages), 6) for k in stages[0]},
                "max_abs_if": float(error.max()),
                "rms_if": float(np.sqrt(np.mean(error**2))),
            }
    return result


def main() -> None:
    """Print CPU and OpenGL timings and optionally save the JSON report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=int, default=65536)
    parser.add_argument("--repeat", type=int, default=9)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=Path, help="Also write a JSON report")
    parser.add_argument(
        "--allow-software",
        action="store_true",
        help="Permit e.g. Mesa llvmpipe for software-only CI",
    )
    args = parser.parse_args()
    try:
        report = benchmark(args.samples, args.repeat, args.seed, not args.allow_software)
    except (RuntimeError, ValueError) as err:
        parser.error(str(err).replace("--backend gl", "--allow-software"))
    print(report["processor"])
    print(report["renderer"], report["gl_version"])
    if report["software_renderer"]:
        print("Software OpenGL on CPU. No physical GPU was measured.")
    print("Model              CPU ms    GL ms     Pack   Upload   Dispatch   Readback   Max |ΔI/F|")
    for model, result in report["models"].items():
        s = result["stages_ms"]
        print(
            f"{model:<16} {result['cpu_ms']:8.3f} {result['gl_total_ms']:8.3f} "
            f"{s['pack']:8.3f} {s['upload']:8.3f} {s['dispatch']:10.3f} "
            f"{s['readback']:10.3f} {result['max_abs_if']:11.2e}"
        )
    if args.output:
        args.output.parent.mkdir(exist_ok=True, parents=True)
        args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
