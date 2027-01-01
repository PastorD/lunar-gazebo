"""Repeatable six-wheel drive test using the bundled rover."""

import csv
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from statistics import mean

import numpy as np
from gazebo_drop import check_deformation, run_gazebo

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lunar_sim.rover import CAMERAS, Rover


def test_geometry(rover: Rover) -> None:
    """Validate the generated robot frames, wheel geometry and sensor alignment."""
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
        tilt = np.deg2rad(12 if camera.startswith("stereo") else 24)
        np.testing.assert_allclose(pose[:3, 2], [np.cos(tilt), 0, -np.sin(tilt)], atol=1e-10)
    for wheel, cylinder in rover.wheels.items():
        bottom = rover.frames[wheel][2, 3] - float(cylinder["radius"])
        np.testing.assert_allclose(bottom, -0.90)
    if len(rover.wheels) != 6 or rover.aperture().sum() != 38484:
        raise RuntimeError("Unexpected wheel count or lidar opening")


def check_crater_tracks(cells: dict[tuple[int, int], float]) -> None:
    """Check that the left tire bridges the crater while the right stays loaded."""
    # At 2 cm pitch the bowl centre is (84, 44.5) in SCM cells.
    for ix in range(81, 88):
        for iy in range(43, 47):
            if (ix, iy) in cells or cells.get((ix, -iy), 0) <= 0.001:
                raise RuntimeError("expected only right track at crater centre")
        for edge in (range(36, 43), range(47, 54)):
            if max(cells.get((ix, iy), 0) for iy in edge) <= 0.001:
                raise RuntimeError("missing loaded left tire edge at crater rim")
    left = cells.get((84, 44), 0)
    print(f"Crater centre left {1000 * left:.2f} mm, right {1000 * cells[84, -44]:.2f} mm")


def test_rover(plugin: Path, work: Path, rover: Rover, mode: str, crater: bool = False) -> None:
    """Measure traction, support and rocker coupling during a five-second drive."""
    urdf = rover.write(work, mode, 0.3, (), 512, sensors=False)
    if crater:
        # A 40 cm bowl beneath the front-left wheel. The tire bridges the
        # centre but still bears load at its edges, alongside the bowl.
        x, y = np.meshgrid(np.linspace(-3, 4, 351), np.linspace(-2, 2, 201))
        r2 = (x - 1.68) ** 2 + (y - 0.89) ** 2
        z = -0.12 * np.maximum(0, 1 - r2 / 0.20**2) ** 2
        (work / "soil.bin").write_bytes(b"351 201 -3 -2 0.02\n" + z.astype("<f4").tobytes())
    else:
        (work / "soil.bin").write_bytes(b"2 2 -10 -10 20\n" + bytes(16))
    world = work / "drive.sdf"
    world.write_text(f"""<sdf version="1.11"><world name="drive">
      <physics name="physics" type="dart">
        <max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor>
      </physics>
      <gravity>0 0 -1.62</gravity>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <include><uri>{urdf.as_uri()}</uri><name>rover</name>
        <pose>0 0 0.905 0 0 0</pose></include>
      </world></sdf>""")
    run_gazebo(plugin, world, 5000)
    if mode == "scm":
        cells = check_deformation(work)
        if crater:
            check_crater_tracks(cells)
    with (work / "rocker.csv").open() as f:
        rocker_error = max(abs(float(a["sum_rad"])) for a in csv.DictReader(f))
    steps: dict[float, dict[str, dict[str, str]]] = {}
    with (work / "forces.csv").open() as f:
        for row in csv.DictReader(f):
            steps.setdefault(float(row["time_s"]), {})[row["wheel"]] = row
    if max(steps) < 4.9 or any(set(w) != set(rover.wheels) for w in steps.values()):
        raise RuntimeError("Incomplete six-wheel telemetry")

    def center_x(t: float) -> float:
        """Average the wheel positions at one simulation time."""
        return mean(float(w["x"]) for w in steps[t].values())

    travel = center_x(max(steps)) - center_x(min(steps))
    force = mean(
        sum(float(w["fz"]) for w in wheels.values())
        for t, wheels in steps.items()
        if t > max(steps) - 1
    )
    mass = sum(float(m.attrib["value"]) for m in rover.description.findall("link/inertial/mass"))
    print(
        f"{mode} travel {travel:.3f} m, mean Fz {force:.2f} N, "
        f"peak rocker sum {rocker_error:.5f} rad"
    )
    if not (1.0 < travel < 1.65 and abs(force / (mass * 1.62) - 1) < 0.05 and rocker_error < 0.02):
        raise RuntimeError(f"rover {mode} traction, load or rocker check failed")


if __name__ == "__main__":
    rover = Rover()
    test_geometry(rover)
    for soil, crater in (("bekker-wong", False), ("scm", False), ("scm", True)):
        with tempfile.TemporaryDirectory() as tmp:
            test_rover(Path(sys.argv[1]).resolve(strict=True), Path(tmp), rover, soil, crater)
