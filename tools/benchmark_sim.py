"""Benchmark repeated, moving, headless Gazebo Jetty drives on this computer."""

import argparse
import json
import math
import os
import platform
import shutil
import subprocess
import sys
import time
import uuid
from collections.abc import Iterator, Sequence
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory

from lunar_sim.cli import add_world_options, world_config
from lunar_sim.obj_writer import native_writer
from lunar_sim.timing import DriveWindow
from lunar_sim.world import Scene
from tools.benchmark_photo import _cpu
from tools.performance_report import PROFILES, write_report

SOILS = ("rigid", "bekker-wong", "scm")


def options(argv: Sequence[str]) -> argparse.Namespace:
    """Parse and validate the drive and benchmark settings."""
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    p.add_argument(
        "--duration", type=float, default=10, help="measured simulation seconds per drive"
    )
    p.add_argument(
        "--warmup", type=float, default=2, help="unmeasured simulation seconds per drive"
    )
    p.add_argument("--repeat", type=int, default=3, help="fresh drives per combination")
    p.add_argument("--timeout", type=float, default=900, help="wall seconds per live session")
    p.add_argument("--rtf-limit", type=float, default=0, help="Gazebo pacing limit, 0 for uncapped")
    p.add_argument(
        "--profile",
        choices=(*PROFILES, "sweep"),
        default="full",
        help="cumulative sensor workload. sweep runs all four levels",
    )
    p.add_argument("--all-soils", action="store_true", help="repeat for all three contact models")
    p.add_argument(
        "--photo-hz", type=float, default=1, help="target photometric sets per sim second"
    )
    add_world_options(p)
    p.set_defaults(
        speed=0.8, soil="scm", out=Path("output") / datetime.now().strftime("bench-%Y%m%d-%H%M%S")
    )
    a = p.parse_args(argv)
    if not all(math.isfinite(x) for x in vars(a).values() if isinstance(x, float)):
        p.error("numeric options must be finite")
    if min(a.duration, a.repeat, a.photo_hz, a.timeout, a.disc_samples) <= 0:
        p.error("duration, repeat, photo-hz, timeout and disc-samples must be positive")
    if min(a.rtf_limit, a.warmup, a.clear_radius) < 0 or not 0 < abs(a.speed) <= 1:
        p.error("use nonnegative pacing, warmup and pad radius, and a nonzero speed up to 1 m/s")
    return a


def schedule(a: argparse.Namespace) -> Iterator[tuple[int, str, str]]:
    """Yield the repeat, soil and sensor profile in alternating trial order."""
    # Reverse alternate rounds to reduce bias from machine warmup and thermal throttling.
    soils = SOILS if a.all_soils else (a.soil,)
    profiles = PROFILES if a.profile == "sweep" else (a.profile,)
    cases = [(soil, profile) for soil in soils for profile in profiles]
    for i in range(a.repeat):
        for soil, profile in reversed(cases) if i % 2 else cases:
            yield i + 1, soil, profile


def machine_info() -> dict[str, str | int | float | None]:
    """Collect hardware, software and thread settings for the report."""

    def version(*command: str) -> str:
        """Read the first version line from a benchmark dependency."""
        try:
            r = subprocess.run(command, check=False, capture_output=True, text=True, timeout=10)
            if r.returncode == 0 and r.stdout.strip():
                return r.stdout.strip().splitlines()[0]
        except (OSError, subprocess.TimeoutExpired):
            pass
        return "unknown"

    gz = os.environ.get("LUNAR_GZ_SERVER")
    return {
        "os": platform.platform(),
        "cpu": _cpu(),
        "logical_cpus": os.cpu_count(),
        "available_cpus": len(os.sched_getaffinity(0))
        if hasattr(os, "sched_getaffinity")
        else None,
        "memory_gib": round(os.sysconf("SC_PHYS_PAGES") * os.sysconf("SC_PAGE_SIZE") / 2**30, 2),
        "python": platform.python_version(),
        "obj_writer": "native" if native_writer() is not None else "python",
        "gazebo": version(gz, "--version") if gz else version("gz", "sim", "--versions"),
        "git": version("git", "describe", "--always", "--dirty", "--abbrev=12"),
        "omp_num_threads": os.environ.get("OMP_NUM_THREADS", "unset"),
        "openblas_num_threads": os.environ.get("OPENBLAS_NUM_THREADS", "unset"),
        "software_gl_requested": os.environ.get("LIBGL_ALWAYS_SOFTWARE", "unset"),
    }


def ogre_device(after: float) -> str:
    """Report only a renderer logged during this benchmark."""
    log = Path(os.environ.get("GZ_HOMEDIR", Path.home())) / ".gz/rendering/ogre2.log"
    try:
        if log.stat().st_mtime >= after:
            with log.open(errors="replace") as f:
                for line in f:
                    if "GL_RENDERER =" in line:
                        return line.partition("GL_RENDERER =")[2].strip()
    except OSError:
        pass
    return "unknown"


def drive(a: argparse.Namespace, repeat: int, soil: str, profile: str, directory: Path) -> None:
    """Measure a single live drive and save its pose history and timing data."""
    # A fresh interpreter owns the transport node and the server for exactly one trial.
    from lunar_sim.live import launch

    start = time.perf_counter()
    timing = DriveWindow(directory, a.warmup, a.duration)
    rate = a.photo_hz if profile == "full" else 0
    with TemporaryDirectory(dir=directory) as world_dir:
        a.out = Path(world_dir)
        a.soil = soil
        cfg = world_config(a, sensors=profile != "physics", live=True)
        if profile in ("physics", "lidar"):
            cfg.cameras = ()
        scene = Scene(cfg)
        # Keep the SCM visual refresh workload constant across sensor profiles.
        if soil == "scm":
            scene.enable_tracks()
        world = scene.build(benchmark_rtf=a.rtf_limit)
        shutil.copyfile(cfg.out / "scene.json", directory / "scene.json")
        targets: dict[str, float] = {}
        if cfg.sensors:
            assert scene.rover is not None
            hz = float(scene.rover.profile["rate_hz"])
            targets = {"native." + name: hz for name in ("os1", *cfg.cameras)}
            if rate:
                targets.update({"photo." + name: rate for name in ("os1", *cfg.cameras)})
        launch(
            scene,
            world,
            headless=True,
            rate=rate,
            disc_samples=cfg.disc_samples,
            until=0,
            timeout=a.timeout,
            record=False,
            timing=timing,
        )
        data = timing.results(soil, targets)
        assert timing.first is not None
        device = cfg.out / "renderer.txt"
        renderer = device.read_text().strip() if device.exists() else ("NumPy" if rate else "off")
        data.update(
            soil=soil,
            profile=profile,
            repeat=repeat,
            renderer=renderer,
            setup_s=timing.first_wall - start,
            warmup_s=data["start_s"] - timing.first,
        )
        with (directory / "poses.csv").open("w") as f:
            f.write("sim_s,wall_s,x_m,y_m\n")
            for t, w, x, y in timing.poses:
                f.write(f"{t},{w - timing.poses[0][1]},{x},{y}\n")
        (directory / "trial.json").write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def main(argv: Sequence[str] | None = None) -> None:
    """Run trials in isolated processes and aggregate the measured results."""
    argv = sys.argv[1:] if argv is None else argv
    a = options(argv)
    out = a.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        raise SystemExit(f"Use an empty output directory. Existing data in {out} was preserved.")
    machine = machine_info()
    start = time.time()
    cases = list(schedule(a))
    trials = []
    for i, (repeat, soil, profile) in enumerate(cases, 1):
        path = out / f"{repeat:02d}-{soil}-{profile}"
        path.mkdir()
        print(f"[{i}/{len(cases)}] {path.name}", flush=True)
        cmd = [
            sys.executable,
            "-m",
            "tools.benchmark_sim",
            "_drive",
            str(path),
            str(repeat),
            soil,
            profile,
            *argv,
        ]
        log = path / "drive.log"
        with log.open("w") as stream:
            proc = subprocess.run(
                cmd,
                check=False,
                stdout=stream,
                stderr=subprocess.STDOUT,
                env=dict(os.environ, GZ_PARTITION="lunar-bench-" + uuid.uuid4().hex),
            )
        if proc.returncode:
            raise SystemExit(f"Drive failed. See {log}\n" + log.read_text(errors="replace")[-1500:])
        result = json.loads((path / "trial.json").read_text())
        trials.append(result)
        print(
            f"  {result['rtf']:.3f}x    {result['distance_m']:.2f} m    "
            f"{result['sim_s']:.3f} sim s / {result['wall_s']:.3f} wall s",
            flush=True,
        )
    settings = {k: str(v) if isinstance(v, Path) else v for k, v in vars(a).items()}
    if a.profile != "physics":
        machine["ogre2_renderer"] = ogre_device(start)
    write_report(out, machine, settings, trials)
    print(f"Results in {out}")


if __name__ == "__main__":
    if sys.argv[1:2] == ["_drive"]:
        drive(options(sys.argv[6:]), int(sys.argv[3]), sys.argv[4], sys.argv[5], Path(sys.argv[2]))
    else:
        main()
