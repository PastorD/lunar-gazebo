"""Summarize the three matched Mons Mouton traverses from tools.ci_smoke drive."""

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

MODES = ("rigid", "bekker-wong", "scm")
START, END = 2, 10  # World x in metres, after launch and before the final wheel positions
DURATION = 18


def first_crossing(t: NDArray[np.float64], x: NDArray[np.float64], target: float) -> float:
    """Time at the first positive crossing, even if the rover later backs up."""
    hits = np.flatnonzero((x[:-1] < target) & (x[1:] >= target))
    if not len(hits):
        raise ValueError(f"No crossing of x = {target} m")
    i = hits[0]
    return float(np.interp(target, x[i : i + 2], t[i : i + 2]))


def motion(path: Path) -> dict[str, Any]:
    """Interpolate the traverse and measure speed across the shared test sector."""
    t, x, y = np.loadtxt(path, delimiter=",", skiprows=1, usecols=(0, 1, 2), unpack=True)
    if (
        not np.isfinite([t, x, y]).all()
        or np.any(np.diff(t) <= 0)
        or t[0] > 0.25
        or t[-1] < DURATION
    ):
        raise ValueError(f"Need ordered poses covering 0.25–{DURATION} s in {path}")
    entry, exit_ = (first_crossing(t, x, d) for d in (START, END))
    grid = np.arange(0.25, DURATION + 0.25, 0.25)
    east = np.interp(grid, t, x)
    north = np.interp(grid, t, y)
    return {
        "entry_s": entry,
        "exit_s": exit_,
        "sector_speed_m_s": (END - START) / (exit_ - entry),
        "time_s": grid.tolist(),
        "east_m": east.round(6).tolist(),
        "north_m": north.round(6).tolist(),
    }


def reactions(path: Path, start: float, end: float) -> dict[str, float]:
    """Summarize complete six-wheel samples while the base traverses the sector."""
    frames: defaultdict[float, dict[str, tuple[float, float]]] = defaultdict(dict)
    with path.open() as f:
        for row in csv.DictReader(f):
            t = float(row["time_s"])
            if start <= t < end:
                wheel = row["wheel"]
                if wheel in frames[t]:
                    raise ValueError(f"Duplicate wheel at {t} in {path}")
                frames[t][wheel] = float(row["fz"]), float(row["sinkage"])
    wheels = set().union(*(row.keys() for row in frames.values()))
    if len(wheels) != 6 or any(set(row) != wheels for row in frames.values()):
        raise ValueError(f"Expected all six wheels at each time in {path}")
    times = sorted(frames)
    if np.max(np.diff([start, *times, end])) > 0.1:
        raise ValueError(f"Missing wheel telemetry in {path}")
    samples = np.array([list(frames[t].values()) for t in times])
    if not np.isfinite(samples).all():
        raise ValueError(f"Nonfinite wheel telemetry in {path}")
    support = samples[:, :, 0].sum(axis=1)
    depth = 1000 * samples[:, :, 1]
    return {
        "frames": len(times),
        "mean_fz_N": float(support.mean()),
        "std_fz_N": float(support.std()),
        "median_intrusion_mm": float(np.median(depth)),
        "p95_intrusion_mm": float(np.percentile(depth, 95)),
    }


def tracks(path: Path) -> dict[str, float]:
    """Compute residual track depth statistics in millimetres over the test sector."""
    x, y, depth = np.loadtxt(path, skiprows=1, delimiter=",", unpack=True)
    if not np.isfinite([x, y, depth]).all() or np.any(depth <= 0):
        raise ValueError(f"Expected finite, positive permanent depths in {path}")
    mm = 1000 * depth[(x >= START) & (x < END)]
    if not len(mm):
        raise ValueError(f"No track cells in the measured sector in {path}")
    return {
        "cells": len(mm),
        "median_depth_mm": float(np.median(mm)),
        "p95_depth_mm": float(np.percentile(mm, 95)),
        "peak_depth_mm": float(mm.max()),
    }


def compare(root: Path) -> dict[str, Any]:
    """Verify matching terrain and configuration, then compare the three soil runs."""
    results: dict[str, Any] = {"sector_m": [START, END], "models": {}}
    for mode in MODES:
        folder = root / mode
        scene = json.loads((folder / "scene.json").read_text())
        config = scene["config"]
        if config.pop("soil") != mode or config["yaw"] != 0 or config["speed"] <= 0:
            raise ValueError(f"Expected a forward, eastbound {mode} run")
        for key in ("out", "cache"):
            config.pop(key)
        for key in ("config", "dem_sources"):
            if results.setdefault(key, scene[key]) != scene[key]:
                raise ValueError(f"Unmatched {key} for {mode}")
        row = motion(folder / "motion.csv")
        if mode != "rigid":
            row["contact"] = reactions(folder / "forces.csv", row["entry_s"], row["exit_s"])
        if mode == "scm":
            row["tracks"] = tracks(folder / "tracks.csv")
        results["models"][mode] = row
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="directory with rigid, bekker-wong and scm runs")
    parser.add_argument("--out", type=Path, default=Path("output/soil-traverse.json"))
    parser.add_argument("--map", type=Path, help="also save the SCM track map as a PNG")
    args = parser.parse_args()
    comparison = compare(args.root)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(comparison, indent=2, allow_nan=False) + "\n")
    if args.map:
        from tools.plot_tracks import plot_tracks

        args.map.parent.mkdir(parents=True, exist_ok=True)
        plot_tracks(args.root / "scm/tracks.csv", args.map)
    for mode, row in comparison["models"].items():
        print(
            f"{mode}: x(18 s) = {row['east_m'][-1]:.3f} m, "
            f"sector speed = {row['sector_speed_m_s']:.3f} m/s"
        )
        if "contact" in row:
            print(row["contact"])
        if "tracks" in row:
            print(row["tracks"])
