"""Repeatable six-wheel drive test using the bundled rover."""

import csv
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from statistics import mean

import numpy as np
from gazebo_drop import run_gazebo

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lunar_sim.rover import CAMERAS, Rover


def test_geometry(rover: Rover) -> None:
    with tempfile.TemporaryDirectory() as work:
        model = ET.parse(rover.write(Path(work), "rigid", 0.0, CAMERAS, 320))
    names = {link.get("name") for link in model.findall("link")}
    frames = {sensor.findtext("frame_id") for sensor in model.findall("gazebo/sensor")}
    if len(frames) != 5 or not frames <= names or model.findall(".//mesh"):
        raise RuntimeError(
            "The generated rover must include all five frames and no external meshes"
        )
    for camera in CAMERAS:
        pose = rover.frames[camera + "_optical_frame"]
        np.testing.assert_allclose(pose[:3, 2], [1, 0, 0], atol=1e-10)
    for wheel, cylinder in rover.wheels.items():
        bottom = rover.frames[wheel][2, 3] - float(cylinder["radius"])
        np.testing.assert_allclose(bottom, -0.90)
    if len(rover.wheels) != 6 or rover.aperture().sum() != 38484:
        raise RuntimeError("Unexpected wheel count or lidar opening")


def test_rover(plugin: Path, work: Path, rover: Rover, mode: str) -> None:
    urdf = rover.write(work, mode, 0.3, (), 512, sensors=False)
    (work / "soil.bin").write_bytes(b"2 2 -10 -10 20\n" + bytes(16))
    world = work / "flat.sdf"
    world.write_text(f"""<sdf version="1.11"><world name="flat">
      <physics name="physics" type="dart">
        <max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor>
      </physics>
      <gravity>0 0 -1.62</gravity>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <include><uri>{urdf.as_uri()}</uri><name>rover</name>
        <pose>0 0 0.905 0 0 0</pose></include>
      </world></sdf>""")
    run_gazebo(plugin, world, 5000)
    with (work / "rocker.csv").open() as f:
        rocker_error = max(abs(float(a["sum_rad"])) for a in csv.DictReader(f))
    steps = {}
    with (work / "forces.csv").open() as f:
        for row in csv.DictReader(f):
            steps.setdefault(float(row["time_s"]), {})[row["wheel"]] = row
    if max(steps) < 4.9 or any(set(w) != set(rover.wheels) for w in steps.values()):
        raise RuntimeError("Incomplete six-wheel telemetry")

    def center_x(t):
        return mean(float(w["x"]) for w in steps[t].values())

    travel = center_x(max(steps)) - center_x(min(steps))
    force = mean(
        sum(float(w["fz"]) for w in wheels.values())
        for t, wheels in steps.items()
        if t > max(steps) - 1
    )
    mass = sum(float(m.get("value")) for m in rover.description.findall("link/inertial/mass"))
    print(
        f"{mode} travel {travel:.3f} m, mean Fz {force:.2f} N, "
        f"peak rocker sum {rocker_error:.5f} rad"
    )
    if not (1.0 < travel < 1.65 and abs(force / (mass * 1.62) - 1) < 0.05 and rocker_error < 0.02):
        raise RuntimeError(f"rover {mode} traction, load or rocker check failed")


if __name__ == "__main__":
    rover = Rover()
    test_geometry(rover)
    for soil in ("bekker-wong", "scm"):
        with tempfile.TemporaryDirectory() as tmp:
            test_rover(Path(sys.argv[1]).resolve(strict=True), Path(tmp), rover, soil)
