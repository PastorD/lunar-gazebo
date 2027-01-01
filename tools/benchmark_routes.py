"""Force each planner backend in turn, even above the production cutoff of 100 m."""

import argparse
import os
from pathlib import Path
from statistics import median
from time import perf_counter
from unittest.mock import patch

import numpy as np

from lunar_sim import routes
from lunar_sim.terrain import Terrain


def _run(planner: routes.Planner, distance: int, repeat: int, count: int, seed: int) -> None:
    step = routes._native_step()
    if step is None:
        raise RuntimeError("Build the LunarRoute CMake target before benchmarking")
    times: dict[bool, list[float]] = {False: [], True: []}
    # Warm NumPy, the lattice cache, and the shared library before measuring.
    for i in range(-1, repeat):
        pair = {}
        for use_native in (False, True) if i % 2 else (True, False):
            with patch.object(routes, "_choose_step", lambda _: step if use_native else None):
                t0 = perf_counter()
                generated = list(planner.generate(count, distance, distance, seed, 3000))
                duration = perf_counter() - t0
            if i >= 0:
                times[use_native].append(duration)
            pair[use_native] = (generated, planner.attempts, planner.rejected.copy())
        assert pair[False][1:] == pair[True][1:]
        for (a, sa), (b, sb) in zip(pair[False][0], pair[True][0], strict=True):
            assert sa == sb and a.keys() == b.keys()
            for name in a:
                np.testing.assert_array_equal(a[name], b[name])
    ref, native = times[False], times[True]
    print(f"{distance} m, {planner.attempts} attempts")
    for label, series in (("NumPy", ref), ("C++", native)):
        print(f"{label} wall ms: " + ", ".join(f"{t * 1000:.1f}" for t in series))
    diffs = [1 - b / a for a, b in zip(ref, native)]
    print(
        f"Median times {median(ref):.3f} s vs {median(native):.3f} s, "
        f"{1 - median(native) / median(ref):.1%} lower. "
        f"Faster in {sum(d > 0 for d in diffs)}/{repeat}, "
        f"at least 30% lower in {sum(d >= 0.3 for d in diffs)}/{repeat}.",
        flush=True,
    )


def main() -> None:
    """Compare both backends using the same real or synthetic elevation field."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mouton", action="store_true", help="Use the actual Mons Mouton elevation grid"
    )
    parser.add_argument("--repeat", type=int, default=7)
    parser.add_argument("--count", type=int, default=2)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--distances", type=int, nargs="+", default=[50, 100, 150])
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    print("Comparing forced NumPy and C++ search, including any chords over 100 m.")

    def slope(x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Provide a reproducible regional slope for the offline comparison."""
        return 0.02 * x

    if args.mouton:
        from lunar_sim.dem import SITES, PolarDEM
        from lunar_sim.world import Config

        dem = PolarDEM(*SITES["mouton"], Path(os.environ.get("LUNAR_DEM_CACHE", Config.cache)))
    else:
        dem = slope
    terrain = Terrain(dem, seed=18, crater_density=0.6, rock_density=0.7)
    planner = routes.Planner(terrain, (-120, -120, 120, 120))
    for distance in args.distances:
        _run(planner, distance, args.repeat, args.count, args.seed)


if __name__ == "__main__":
    main()
