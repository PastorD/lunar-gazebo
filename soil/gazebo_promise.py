"""Repeatable six-wheel drive test using an external PROMISE checkout."""

import csv
from pathlib import Path
from statistics import mean
import sys
import tempfile

from gazebo_drop import run_gazebo

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lunar_sim.promise import Rover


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
      <include><uri>{urdf.as_uri()}</uri><name>promise</name>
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
    force = mean(sum(float(w["fz"]) for w in wheels.values())
                 for t, wheels in steps.items() if t > max(steps) - 1)
    mass = sum(float(m.get("value")) for m in rover.description.findall("link/inertial/mass"))
    print(f"{mode} travel {travel:.3f} m, mean Fz {force:.2f} N, "
          f"peak rocker sum {rocker_error:.5f} rad")
    if not (1.0 < travel < 1.65 and abs(force/(mass*1.62)-1) < 0.05 and rocker_error < 0.02):
        raise RuntimeError(f"PROMISE {mode} traction, load or rocker check failed")


if __name__ == "__main__":
    rover = Rover(Path(sys.argv[2]))
    for soil in ("bekker-wong", "scm"):
        with tempfile.TemporaryDirectory() as tmp:
            test_rover(Path(sys.argv[1]).resolve(strict=True), Path(tmp), rover, soil)
