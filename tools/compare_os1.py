"""Recast a recorded Gazebo OS1 scan at the nearest head pose against the same terrain."""

import argparse
import json
from pathlib import Path

import numpy as np

from lunar_sim.render import RaySensors
from lunar_sim.world import Config, Scene


def compare(out):
    config = json.loads((out / "scene.json").read_text())["config"]
    for key in ("out", "cache", "promise"):
        config[key] = Path(config[key])
    record = np.load(out / "os1_gazebo.npz")
    scene = Scene(Config(**config))
    head = record["world_from_head"]
    scene.update(*head[:2, 3], export=False)
    reference, _ = RaySensors(scene).scan(head)
    actual = record["ranges_m"]
    clear = scene.rover.aperture()
    if actual.shape != reference.shape or np.isfinite(actual[~clear]).any():
        raise ValueError("Grid shape or head mask mismatch")
    both = np.isfinite(actual) & np.isfinite(reference)
    if not both.any():
        raise ValueError("No matching beams")
    err = np.abs(actual[both] - reference[both])
    report = dict(
        pose_error_ms=float(1000 * abs(record["stamp"] - record["pose_stamp"])),
        head_clear=int(clear.sum()),
        native=int(np.isfinite(actual).sum()),
        embree=int(np.isfinite(reference).sum()),
        matched=int(both.sum()),
        median_absolute_difference_m=float(np.median(err)),
        p95_absolute_difference_m=float(np.percentile(err, 95)),
        within_5cm_fraction=float(np.mean(err < 0.05)),
    )
    (out / "os1_comparison.json").write_text(json.dumps(report, indent=2) + "\n")
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    print(json.dumps(compare(p.parse_args().out), indent=2))
