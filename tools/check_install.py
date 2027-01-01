"""Check an installed ROS package from outside its checkout, without uv or extra Python deps."""

import argparse
import ast
import csv
import json
import math
import os
import statistics
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

PACKAGE = "lunar_gazebo"


def check(ok: bool, reason: str) -> None:
    """Raise an installation error when a required condition fails."""
    if not ok:
        raise RuntimeError(reason)


def output(*args: str | Path) -> str:
    """Run a command and return its trimmed standard output."""
    return subprocess.check_output(args, text=True, timeout=60).strip()


def installed() -> Path:
    """Check installed assets and entry points and return the examples directory."""
    import lunar_sim

    prefix = Path(output("ros2", "pkg", "prefix", PACKAGE)).resolve(strict=True)
    share = prefix / "share" / PACKAGE
    module = Path(lunar_sim.__file__).resolve().parent
    version = ET.parse(share / "package.xml").findtext("version")
    check(module.is_relative_to(prefix), f"Imported lunar_sim from outside {prefix}: {module}")
    check(lunar_sim.__version__ == version, "Python and ROS versions differ")
    check((module / "survey.html").is_file(), f"Missing survey.html in {module}")
    check((module / "recording.yaml").is_file(), f"Missing recording QoS settings in {module}")
    for asset in (
        "configs/trajectories.toml",
        "ros2/bridge.yaml",
        "examples/scout.urdf",
        "examples/scout.urdf.xacro",
        "examples/scout.yaml",
    ):
        check((share / asset).is_file(), f"Missing installed asset {asset}")

    plugin_dir = prefix / "lib"
    check((plugin_dir / "libLunarSoil.so").is_file(), f"Missing soil plugin in {plugin_dir}")
    check((plugin_dir / "libLunarObj.so").is_file(), f"Missing OBJ writer in {plugin_dir}")
    check((plugin_dir / "libLunarRoute.so").is_file(), f"Missing route planner in {plugin_dir}")
    paths = os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "").split(os.pathsep)
    check(plugin_dir in {Path(p).resolve() for p in paths if p}, "Missing Gazebo plugin path hook")

    entries = output("ros2", "pkg", "executables", PACKAGE).splitlines()
    for exe in ("lunar", "lunar-collect", "commands"):
        check(f"{PACKAGE} {exe}" in entries, f"Missing ROS executable {exe}: {entries}")
    for exe in ("lunar", "lunar-collect"):
        reported = output("ros2", "run", PACKAGE, exe, "--version")
        check(f"lunar-gazebo {version}" in reported.splitlines(), f"{exe} reported {reported!r}")
    for launch, option in (("simulation", "robot_config"), ("world", "follow")):
        args = output("ros2", "launch", PACKAGE, launch + ".launch.py", "--show-args")
        check(option in args and "site" in args, f"Unexpected {launch} launch arguments: {args}")

    scout = share / "examples/scout.urdf.xacro"
    expanded = ET.fromstring(output("xacro", scout, "use_imu:=true"))
    check(expanded.find("link[@name='chassis']") is not None, "Xacro include failed")
    check(expanded.find("gazebo/sensor[@type='imu']") is not None, "Xacro argument failed")
    print(f"Verified {PACKAGE} {version} at {prefix}", flush=True)
    return share / "examples"


def check_frames(out: Path) -> None:
    """Validate the dimensions and radiance of both Scout camera outputs."""
    report = json.loads((out / "run.json").read_text())
    check(report["images"]["bow_camera"]["nonzero_pixels"] > 1000, "Empty native image")
    check(report["photometric_pairs"] > 0, "No photometric frames")
    for kind in ("ogre", "live"):
        raw = (out / f"bow_camera_{kind}.png").read_bytes()
        check(
            raw.startswith(b"\x89PNG\r\n\x1a\n") and struct.unpack(">II", raw[16:24]) == (320, 180),
            f"Invalid {kind} image",
        )

    # Read the simple floating-point NPY written by the camera. The checking
    # interpreter does not need access to the simulator's NumPy installation.
    raw = (out / "bow_camera_if.npy").read_bytes()
    check(raw.startswith(b"\x93NUMPY\x01\x00"), "Expected a NumPy v1 radiance frame")
    start = 10 + int.from_bytes(raw[8:10], "little")
    header = ast.literal_eval(raw[10:start].decode("ascii"))
    check(header["shape"] == (180, 320), f"Unexpected radiance shape {header}")
    fmt = {"<f4": "<f", "<f8": "<d"}[header["descr"]]
    values = [v for (v,) in struct.iter_unpack(fmt, raw[start:])]
    check(len(values) == 320 * 180 and all(map(math.isfinite, values)), "Invalid radiance samples")
    check(statistics.pstdev(values) > 0.0001, "Flat radiance frame")


def live(examples: Path, cache: Path, out: Path) -> None:
    """Launch a bare world and the Scout Xacro model from the installed package."""
    out.mkdir(parents=True, exist_ok=True)
    bare, scout = out / "bare", out / "xacro"
    common = ["site:=mouton", "headless:=true", "quality:=fast", "timeout:=180", f"cache:={cache}"]

    def launch(name: str, dest: Path, *args: str) -> None:
        """Run the installed launch file in a fresh directory."""
        # Never pass off recordings from a previous test as fresh simulation output.
        dest.mkdir()
        cmd = ["ros2", "launch", PACKAGE, name + ".launch.py", *common, f"out:={dest}", *args]
        subprocess.run(cmd, check=True, timeout=300)

    launch("world", bare, "physics_only:=true", "until:=1")
    check(ET.parse(bare / "lunar.sdf").find("world/include") is None, "World contains a robot")
    check(
        json.loads((bare / "scene.json").read_text())["tracked_model"] is None, "Unexpected target"
    )
    check((bare / "run.json").is_file(), "World launch did not finish")
    launch(
        "simulation",
        scout,
        "until:=3",
        "record:=true",
        "soil:=bekker-wong",
        f"robot:={examples / 'scout.urdf.xacro'}",
        "xacro_args:=use_imu=true",
        f"robot_config:={examples / 'scout.yaml'}",
    )
    robot = ET.parse(scout / "robot.urdf")
    check(robot.find("gazebo/sensor[@type='imu']") is not None, "Missing requested Scout IMU")
    with (scout / "forces.csv").open() as stream:
        loaded = {row["wheel"] for row in csv.DictReader(stream) if float(row["fz"]) > 0}
    check(loaded == {"wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"}, f"Loaded wheels: {loaded}")
    check_frames(scout)
    print(f"Verified both launches, wheel contact and Scout camera frames in {out}")


def main() -> None:
    """Check package installation and optionally run live Gazebo checks."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, help="DEM cache for optional live Jetty checks")
    parser.add_argument("--out", type=Path, help="Live output directory without bare/ or xacro/")
    args = parser.parse_args()
    if bool(args.cache) != bool(args.out):
        parser.error("Supply both --cache and --out to run live checks")
    # ROS writes its own logs even for --show-args. A container UID may have
    # neither a passwd entry nor write access to the inherited home directory.
    with tempfile.TemporaryDirectory(prefix="lunar-check-") as home:
        os.environ.update(HOME=home, ROS_HOME=home, XDG_RUNTIME_DIR=home)
        examples = installed()
        if args.out:
            live(examples, args.cache.resolve(), args.out.resolve())


if __name__ == "__main__":
    main()
