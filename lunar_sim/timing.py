"""Opt-in clocks for live drives. No Gazebo bindings required to analyze a trial."""

from __future__ import annotations

import csv
import math
from collections import defaultdict
from collections.abc import Generator, Sequence
from contextlib import contextmanager
from pathlib import Path
from time import perf_counter
from typing import Any

import numpy as np


class DriveWindow:
    """Pair pose timestamps with receipt times, independent of the GUI and render worker."""

    def __init__(self, directory: Path, warmup: float, duration: float) -> None:
        self.directory = directory
        self.warmup = warmup
        self.duration = duration
        self.first = None
        self.poses = []
        self.done = False
        self.spans = []
        self.events = defaultdict(list)

    def pose(self, stamp: float, wall: float, xyz: Sequence[float] | np.ndarray) -> None:
        """Track displacement and end the measurement after the requested simulated time."""
        if self.done:
            return
        if self.first is None:
            self.first = stamp
            self.first_wall = wall
        if stamp - self.first < self.warmup - 1e-9:
            return
        if self.poses and stamp <= self.poses[-1][0]:
            return
        self.poses.append((stamp, wall, float(xyz[0]), float(xyz[1])))
        self.done = stamp - self.poses[0][0] >= self.duration - 1e-9

    @contextmanager
    def span(self, name: str) -> Generator[None, None, None]:
        """Time a named stage using the wall clock."""
        start = perf_counter()
        try:
            yield
        finally:
            self.spans.append((name, start, perf_counter()))

    def lap(self, name: str, start: float) -> float:
        """Store an interval and return the start time for the next stage."""
        end = perf_counter()
        self.spans.append((name, start, end))
        return end

    def event(self, name: str) -> None:
        """Count a sensor event at the current wall time."""
        self.events[name].append(perf_counter())

    def results(self, soil: str, targets: dict[str, float]) -> dict[str, Any]:
        """Summarize measured timings, rates and displacement after warmup."""
        if not self.done:
            raise RuntimeError("Gazebo stopped before the measured drive completed")
        start, t0, x0, y0 = self.poses[0]
        end, t1, x1, y1 = self.poses[-1]
        sim, wall = end - start, t1 - t0
        if not (sim > 0 and wall > 0):
            raise RuntimeError("Invalid measured time interval")
        displacement = math.hypot(x1 - x0, y1 - y0)
        distance = sum(
            math.hypot(b[2] - a[2], b[3] - a[3]) for a, b in zip(self.poses, self.poses[1:])
        )
        if not math.isfinite(distance) or displacement < 0.02:
            raise RuntimeError(
                "Rover did not travel 2 cm during measurement. Check motion or run longer."
            )

        stages = defaultdict(lambda: {"calls": 0, "wall_s": 0.0})
        warnings = []
        for name, a, b in self.spans:
            # Work scheduled before warmup or drained after stopping only
            # contributes the part which actually overlapped the drive.
            elapsed = min(b, t1) - max(a, t0)
            if elapsed > 0:
                stages[name]["calls"] += 1
                stages[name]["wall_s"] += elapsed

        def read(name: str, stage: str) -> None:
            """Accumulate plugin timings within the simulation measurement window."""
            path = self.directory / f"{name}.csv"
            if path.exists():
                with path.open() as f:
                    for row in csv.DictReader(f):
                        if start < float(row["time_s"]) <= end:
                            stages[stage]["calls"] += int(row["calls"])
                            stages[stage]["wall_s"] += float(row["wall_s"])
                            if name == "soil":
                                stages["soil.contact"]["calls"] += int(row["contact_calls"])
                                stages["soil.contact"]["wall_s"] += float(row["contact_s"])
            if stage not in stages:
                if name == "render":
                    warnings.append(
                        "Native render timer unavailable. Use the profile sweep for deltas."
                    )
                else:
                    raise RuntimeError(f"No {name} timing data in {path}. Rebuild libLunarSoil.so.")

        read("server", "server")
        read("rocker", "rocker")
        if soil != "rigid":
            read("soil", "soil")
        if targets:
            read("render", "native.render")

        def count(name: str) -> int:
            """Count events received during the measured wall time."""
            return sum(t0 < stamp <= t1 for stamp in self.events[name])

        rates = {}
        for name, hz in targets.items():
            n = count(name)
            rates[name] = {"count": n, "target_hz": hz}
            if not n:
                warnings.append(f"No {name} deliveries in the measured window. Try a longer drive.")
            elif n + 1 < hz * sim:
                warnings.append(f"{name} delivered {n / sim:.2f} of {hz:g} requested Hz.")
        return {
            "start_s": start,
            "end_s": end,
            "sim_s": sim,
            "wall_s": wall,
            "rtf": sim / wall,
            "distance_m": distance,
            "displacement_m": displacement,
            "pose_count": len(self.poses),
            "rolls": count("terrain.roll"),
            "surface_updates": count("terrain.surface"),
            "stages": dict(stages),
            "rates": rates,
            "warnings": warnings,
        }
