"""Recast a recorded Gazebo OS1 scan at the nearest head pose against the same terrain."""

import argparse
import json
from pathlib import Path

import numpy as np

from lunar_sim.render import RaySensors
from lunar_sim.world import Config, Scene


def compare(out):
    metadata = json.loads((out / "scene.json").read_text())
    config = metadata["config"]
    for key in ("out", "cache"):
        config[key] = Path(config[key])
    record = np.load(out / "os1_gazebo.npz")
    # Instantiate all stones for a single recast, including any between the
    # activation and retirement radii that were still moving at the scan.
    config["stream_rocks"] = False
    scene = Scene(Config(**config))
    if metadata.get("dem_sources") != scene.dem.sources:
        raise ValueError(
            "DEM sources differ from the recording. Capture a new scan before comparing."
        )
    if "deformation" in record and record["deformation"].size:
        scene.enable_tracks(record["deformation"].tobytes())
    head = record["world_from_head"]
    base = record.get("world_from_base", head)
    scene.update(*base[:2, 3], export=False)
    sensors = RaySensors(scene)
    if "rock_names" in record:
        sensors.update_rocks(dict(zip(record["rock_names"], record["rock_poses"], strict=True)))
    reference, _ = sensors.scan(head)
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
    # Bin by reference range to separate near-ground agreement from the
    # more distant, grazing rays. Keep per-beam residuals for inspection.
    report["by_reference_range_m"] = {}
    for lo, hi in [(0.5, 5), (5, 10), (10, 20), (20, 50), (50, 170)]:
        use = both & (reference >= lo) & ((reference < hi) if hi < 170 else (reference <= hi))
        delta = np.abs(actual[use] - reference[use])
        if delta.size:
            report["by_reference_range_m"][f"{lo}-{hi}"] = dict(
                matched=int(delta.size),
                median_m=float(np.median(delta)),
                p95_m=float(np.percentile(delta, 95)),
                within_5cm_fraction=float(np.mean(delta < 0.05)),
            )
    np.savez_compressed(
        out / "os1_residuals.npz",
        reference_m=reference,
        gazebo_minus_reference_m=actual - reference,
        matched=both,
        aperture=clear,
    )
    (out / "os1_comparison.json").write_text(json.dumps(report, indent=2) + "\n")
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    print(json.dumps(compare(p.parse_args().out), indent=2))
