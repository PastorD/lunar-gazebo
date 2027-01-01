"""Integration checks with real grids and the Jetty server from a built checkout."""

import argparse
import csv
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

from lunar_sim.dem import SITES, PolarDEM
from lunar_sim.rover import CAMERAS
from lunar_sim.world import Config
from tools.compare_os1 import compare

ROOT = Path("output/ci")
CACHE = Path(os.environ.get("LUNAR_DEM_CACHE", Config.cache)).resolve()


def data() -> None:
    """Populate the test DEM cache, retrying transient download errors."""
    for site in ("mouton", "pole"):
        for i in range(3):
            try:
                PolarDEM(*SITES[site], CACHE)
                break
            except OSError:
                if i == 2:
                    raise
                time.sleep(3 * (i + 1))


def argv(target: Path, *args: str) -> list[str]:
    """Build the headless simulator command for a CI run."""
    return [
        sys.executable,
        "-m",
        "lunar_sim",
        "run",
        "--cache",
        str(CACHE),
        "--headless",
        "--out",
        str(target),
        "--timeout",
        "240",
        "--quality",
        "fast",
        *args,
    ]


def drive() -> None:
    """Verify motion, contact forces and rolling terrain across all soil modes."""
    # Keep an identical traverse for the wheel–soil comparison in docs/soil.md.
    for mode in ("rigid", "bekker-wong", "scm"):
        d = ROOT / mode
        subprocess.run(
            argv(
                d,
                "--site",
                "mouton",
                "--seed",
                "42",
                "--yaw",
                "0",
                "--soil",
                mode,
                "--speed",
                "0.86",
                "--physics-only",
                "--until",
                "18",
            ),
            check=True,
            timeout=300,
        )
        end = list(csv.DictReader((d / "motion.csv").read_text().splitlines()))[-1]
        assert float(end["time_s"]) >= 18, end
        assert float(end["x_m"]) > 0.5 and np.isfinite(float(end["z_m"])), end
        if mode != "rigid":
            assert (d / "forces.csv").stat().st_size > 1000
        if mode == "scm":
            assert int(end["window_updates"]) >= 1 and float(end["x_m"]) > 8, end
            assert (d / "tracks.csv").stat().st_size > 1000
        print(mode, end, flush=True)
    rocks()


def rocks() -> None:
    """Test rock contact in a dedicated drop world."""
    from tools.rock_contact import run

    run(ROOT / "rocks", CACHE)


def night() -> None:
    """Compare native RGB and photometric exposures with the Sun below the ridge."""
    for enabled in (False, True):
        d = ROOT / ("night-on" if enabled else "night-off")
        command = argv(
            d,
            "--record",
            "--site",
            "mouton",
            "--hour",
            "0",
            "--season",
            "90",
            "--yaw",
            "68",
            "--seed",
            "43",
            "--width",
            "320",
            "--cameras",
            "left",
            "--until",
            "0.72",
        )
        if enabled:
            command.append("--headlights")
        subprocess.run(command, check=True, timeout=300)
        scene = json.loads((d / "scene.json").read_text())
        assert scene["sun_disc_fraction"] == 0 and scene["sun"]["elevation_deg"] < 0
        result = json.loads((d / "run.json").read_text())
        assert result["images"]["stereo_left"]["width"] == 320 and result["valid"] > 30000
        assert result["photometric_pairs"] > 0
        rgb = np.asarray(Image.open(d / "stereo_left_ogre.png").convert("RGB"))
        reflectance = np.load(d / "stereo_left_if.npy")
        assert np.isfinite(reflectance).all()
        if enabled:
            assert rgb.std() > 3 and reflectance.std() > 1e-4, (
                rgb.std(),
                reflectance.std(),
            )
        else:
            assert not rgb.any() and not reflectance.any()


def sensors() -> None:
    """Check camera and lidar measurements against the recorded scene."""
    d = ROOT / "sensors"
    subprocess.run(
        argv(
            d,
            "--soil",
            "scm",
            "--record",
            "--backend",
            "gl",
            "--width",
            "320",
            "--cameras",
            "all",
            "--disc-samples",
            "3",
            "--rock-shadows",
            "ground",
            "--until",
            "1.5",
        ),
        check=True,
        timeout=300,
    )
    result = json.loads((d / "run.json").read_text())
    assert result["surface_updates"] > 0
    for name in CAMERAS:
        assert result["images"][name]["nonzero_pixels"] > 1000
        assert Image.open(d / f"{name}_ogre.png").size == (320, 180)
        a = np.load(d / f"{name}_if.npy")
        assert a.shape == (180, 320) and np.isfinite(a).all() and a.std() > 0.0001
    assert (d / "renderer.txt").read_text().strip()
    with np.load(d / "os1_live.npz") as scan:
        assert scan["ranges_m"].shape == (128, 1024)
        assert np.isclose(scan["stamp"], result["photometric_stamp_s"])
    comparison = compare(d)
    assert comparison["matched"] > 30000 and comparison["median_absolute_difference_m"] < 0.08, (
        comparison
    )
    print(json.dumps(comparison, indent=2))
    benchmark()


def benchmark() -> None:
    """Check timing and sensor coverage during two short drives."""
    # Test the measurements, never a particular machine's speed.
    out = ROOT / "performance"
    subprocess.run(
        [
            sys.executable,
            "-m",
            "tools.benchmark_sim",
            "--out",
            str(out),
            "--cache",
            str(CACHE),
            "--repeat",
            "2",
            "--warmup",
            "1",
            "--duration",
            "3",
            "--quality",
            "fast",
            "--width",
            "160",
            "--cameras",
            "left",
            "--photo-hz",
            "2",
        ],
        check=True,
        timeout=360,
    )
    report = json.loads((out / "summary.json").read_text())
    assert len(report["trials"]) == 2
    for run in report["trials"]:
        assert run["rtf"] > 0 and run["displacement_m"] > 0.1 and run["sim_s"] >= 2.999
        for stage in (
            "server",
            "rocker",
            "soil.contact",
            "terrain.refresh",
            "photo.primary",
            "photo.camera.stereo_left",
            "lidar.mask",
        ):
            assert run["stages"][stage]["wall_s"] > 0, stage
        for prefix in ("native.", "photo."):
            for name in ("os1", "stereo_left"):
                assert run["rates"][prefix + name]["count"] > 0, run["warnings"]


def ros() -> None:
    """Verify a recorded ROS 2 survey and drive the rover through DDS."""
    from lunar_sim.collect import Campaign, run

    # Exercise both the native Jazzy metadata parser and MCAP storage/transport.
    cfg = Campaign(
        count=1,
        min_distance_m=8,
        max_distance_m=8,
        area_m=(-20, -20, 20, 20),
        motion_hz=4,
        width=64,
        lidar_columns=256,
    )
    out = ROOT / "survey"
    run(cfg, out, CACHE)
    bag = str(out / "route_001" / "bag")
    subprocess.run(["ros2", "bag", "info", bag], check=True, timeout=30)
    subprocess.run(
        ["ros2", "bag", "play", bag, "--rate", "5", "--disable-keyboard-controls"],
        check=True,
        timeout=60,
    )

    d = ROOT / "ros"
    # Start with speed zero. Only a command that arrives through DDS and the
    # Jetty relay can move the base more than half a metre on the spawn pad.
    bridge = subprocess.Popen([sys.executable, "ros2/commands.py"])
    pub = None
    try:
        pub = subprocess.Popen(
            [
                "ros2",
                "topic",
                "pub",
                "--rate",
                "10",
                "/rover/wheel_speed",
                "std_msgs/msg/Float64",
                "{data: 1.1}",
            ],
            stdout=subprocess.DEVNULL,
        )
        subprocess.run(
            argv(d, "--soil", "bekker-wong", "--physics-only", "--until", "8"),
            check=True,
            timeout=300,
        )
        assert bridge.poll() is None and pub.poll() is None
        rows = list(csv.DictReader((d / "motion.csv").read_text().splitlines()))
        assert float(rows[-1]["x_m"]) - float(rows[0]["x_m"]) > 0.5, rows[-1]
        print("ROS command received", rows[-1])
    finally:
        for child in (pub, bridge):
            if child is not None:
                child.terminate()
                child.wait(timeout=10)


if __name__ == "__main__":
    jobs = {
        "dem": data,
        "drive": drive,
        "rocks": rocks,
        "sensors": sensors,
        "night": night,
        "benchmark": benchmark,
        "ros": ros,
    }
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("jobs", nargs="+", choices=jobs)
    for job in p.parse_args().jobs:
        jobs[job]()
