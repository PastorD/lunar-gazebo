"""Headless Jetty integration test. Pass the built system plugin as argv[1]."""

import csv
import os
import struct
import subprocess
import sys
import tempfile
from pathlib import Path
from xml.sax.saxutils import escape


def check_deformation(work: Path) -> dict[tuple[int, int], float]:
    """Validate the SCM snapshot and return the residual depth at each cell."""
    data = (work / "deformation.bin").read_bytes()
    magic, pitch, timestamp = struct.unpack_from("<8sdd", data)
    if magic != b"LSCM0001" or pitch != 0.02 or timestamp <= 0:
        raise RuntimeError("invalid SCM render snapshot")
    cells = {(x, y): depth for x, y, depth in struct.iter_unpack("<iif", data[24:])}
    if max(cells.values(), default=0) <= 0.001:
        raise RuntimeError("no residual SCM footprint in render snapshot")
    return cells


def run_gazebo(plugin: Path, world: Path, iterations: int) -> None:
    """Run a fixed number of physics steps on an isolated Gazebo partition."""
    env = os.environ.copy()
    key = "GZ_SIM_SYSTEM_PLUGIN_PATH"
    env[key] = os.pathsep.join([str(plugin.parent), env.get(key, "")])
    env["GZ_PARTITION"] = f"lunar_drop_{os.getpid()}"
    cmd = [env["LUNAR_GZ_SERVER"]] if env.get("LUNAR_GZ_SERVER") else ["gz", "sim"]
    subprocess.run(
        [*cmd, "-s", "-r", "--iterations", str(iterations), str(world)],
        check=True,
        env=env,
        timeout=45,
    )


def test_drop(plugin: Path, work: Path) -> None:
    """Check tire equilibrium, rocker coupling and permanent soil deformation."""
    raster = work / "flat.bin"
    raster.write_bytes(b"2 2 -10 -10 20\n" + bytes(16))
    modes = ("bekker-wong", "scm")
    sdf = """<sdf version="1.11"><world name="drop">
      <physics name="physics" type="dart">
        <max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor>
      </physics>
      <gravity>0 0 -1.62</gravity>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>"""
    for i, mode in enumerate(modes):
        sdf += f"""
        <model name="tire{i}">
          <pose>{i} 0 0.27 0 0 0</pose>
          <link name="wheel"><inertial><mass>100</mass>
            <inertia><ixx>2</ixx><iyy>3</iyy><izz>2</izz></inertia>
          </inertial></link>
          <plugin filename="{escape(plugin.name)}" name="lunar::SoilSystem">
            <heightmap>{escape(str(raster))}</heightmap><mode>{mode}</mode>
            <telemetry>{escape(str(work))}/{mode}.csv</telemetry>
            <tracks>{escape(str(work))}/tracks.csv</tracks>
            <deformation>{escape(str(work))}/deformation.bin</deformation>
            <wheel axis="0 1 0" radius="0.26" width="0.34">wheel</wheel>
          </plugin>
        </model>"""
    # Gravity drives one lever only. Coupling should rotate the unloaded
    # lever the other way while keeping their sum close to zero.
    sdf += '<model name="rocker_test">'
    for side, offset in (("left", 0.1), ("right", 0.0)):
        sdf += f"""
        <link name="{side}">
          <inertial><pose>{offset} 0 0 0 0 0</pose><mass>10</mass>
            <inertia><ixx>10</ixx><iyy>10</iyy><izz>10</izz></inertia>
          </inertial>
        </link>
        <joint name="rocker_{side}_joint" type="revolute">
          <parent>world</parent><child>{side}</child><axis><xyz>0 1 0</xyz></axis>
        </joint>"""
    sdf += f"""
        <plugin filename="{escape(plugin.name)}" name="lunar::RockerCoupling">
          <telemetry>{escape(str(work))}/rocker.csv</telemetry>
        </plugin></model>"""
    world = work / "drop.sdf"
    world.write_text(sdf + "</world></sdf>")
    run_gazebo(plugin, world, 3000)
    for mode in modes:
        with (work / f"{mode}.csv").open() as f:
            history = list(csv.DictReader(f))
        final = history[-1]
        force = float(final["fz"])
        sink = float(final["sinkage"])
        print(f"{mode} after {final['time_s']} s: {force:.2f} N at {1000 * sink:.2f} mm")
        if float(history[0]["fz"]) != 0 or float(final["time_s"]) < 2.9:
            raise RuntimeError(f"{mode} incomplete drop test")
        if not (abs(force - 162) < 3 and 0.004 < sink < 0.016):
            raise RuntimeError(f"{mode} equilibrium check failed")
    with (work / "rocker.csv").open() as f:
        angles = list(csv.DictReader(f))
    if not (float(angles[-1]["left_rad"]) > 0.1 and float(angles[-1]["right_rad"]) < -0.1):
        raise RuntimeError("asymmetric rocker load did not produce opposite rotations")
    error = max(abs(float(a["sum_rad"])) for a in angles)
    print(f"maximum rocker sum {error:.6f} rad")
    if error > 0.001:
        raise RuntimeError("rocker differential error too large")
    with (work / "tracks.csv").open() as f:
        if not any(float(r["depth"]) > 0.001 for r in csv.DictReader(f)):
            raise RuntimeError("no residual SCM footprint")
    check_deformation(work)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        test_drop(Path(sys.argv[1]).resolve(strict=True), Path(tmp))
