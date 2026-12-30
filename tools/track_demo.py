"""Verify one-sided SCM tracks in a live Gazebo camera and the photometric camera."""

import argparse
import json
import os
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
from collections import deque
from copy import deepcopy
from pathlib import Path

import numpy as np
from PIL import Image

from lunar_sim.render import RaySensors, display
from lunar_sim.rover import transform
from lunar_sim.terrain import Level, RollingWindow, Terrain
from lunar_sim.world import Config, Scene, tag

HEIGHT = 6.25
ROTATION = (0, np.pi / 2, np.pi / 2)
CAM = "stereo_left"


class Bowl:
    """Same controlled relief as soil/track_fixture.cc, no synthetic clutter."""

    product = site = "SCM test bowl"
    sources = ()
    datum = 0

    def __call__(self, x, y):
        return -0.30 * np.maximum(0, 1 - (x * x + (y - 0.89) ** 2) / 1.2**2) ** 2

    def horizon(self, az, radius):
        zeros = np.zeros_like(np.atleast_1d(az))
        return zeros, zeros + radius, zeros == 0


def example(out, width):
    cfg = Config(
        out=out,
        width=width,
        cameras=(CAM,),
        quality="fast",
        soil="scm",
        radius_km=1,
        lat=-76,
        hour=13,
        season=0,
    )
    scene = Scene(cfg, dem=Bowl())
    scene.terrain = Terrain(scene.dem, roughness=0, crater_density=0, rock_density=0)
    scene.window = RollingWindow(scene.terrain, (Level(4, 64, 2),))
    scene.enable_tracks()
    return scene


def inspection_world(scene):
    file = scene.build()
    root = ET.parse(file)
    world = root.find("world")
    # Replace the rover with a fixed copy of its left camera, keeping its optics.
    # This isolates the difference due to the actual wheel contact snapshots.
    world.remove(world.find("include"))
    model = ET.SubElement(world, "model", name="inspection")
    tag(model, "static", "true")
    tag(model, "pose", " ".join(map(str, (0, 0, HEIGHT, *ROTATION))))
    sensor = deepcopy(scene.rover.sensors[CAM])
    sensor.find("pose").text = "0 0 0 0 0 0"
    sensor.find("camera/image/width").text = str(scene.cfg.width)
    sensor.find("camera/image/height").text = str(round(scene.cfg.width * 9 / 16))
    ET.SubElement(model, "link", name="camera_link").append(sensor)
    ET.indent(root)
    root.write(file)
    return file


def photo(scene, label):
    pose = transform((0, 0, HEIGHT), ROTATION)
    head = pose @ np.linalg.inv(scene.rover.sensor_in_head(CAM))
    ray = RaySensors(scene)
    try:
        frames, distance = ray.camera(CAM, head)
        image = display(frames["hapke"])
        Image.fromarray(image).save(scene.cfg.out / f"hapke-{label}.png")
        return image, distance
    finally:
        ray.close()


def native(scene, world, apply):
    from lunar_sim.live import Bridge

    env = os.environ.copy()
    if "LUNAR_SERVER_ZENOH" in env:
        env["GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE"] = env["LUNAR_SERVER_ZENOH"]
    cmd = [env["LUNAR_GZ_SERVER"]] if "LUNAR_GZ_SERVER" in env else ["gz", "sim"]
    bridge = Bridge(scene, photometric=False, record=True)
    proc = subprocess.Popen(
        [*cmd, "-s", "--headless-rendering", "-r", str(world)], start_new_session=True, env=env
    )

    def capture(label):
        # Exclude frames queued before UserCommands completed.
        deadline = time.monotonic() + 60
        frames = deque(maxlen=5)
        while proc.poll() is None and time.monotonic() < deadline:
            msg = bridge.images.get(CAM)
            if msg is not None and (not frames or msg is not frames[-1]):
                frames.append(msg)
                if len(frames) == frames.maxlen:
                    pixels = np.frombuffer(msg.data, "u1").reshape(msg.height, msg.width, 3)
                    if pixels.std() > 4:
                        Image.fromarray(pixels).save(scene.cfg.out / f"ogre-{label}.png")
                        return pixels.mean(axis=2)
            time.sleep(0.02)
        raise RuntimeError(f"No valid Gazebo camera frames for {label}")

    try:
        before = capture("before")
        apply()
        bridge.refresh(0, 0)
        after = capture("after")
        assert bridge.surface_updates == 1
        return before, after
    finally:
        bridge.log.close()
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()


def regions(scene):
    w = scene.cfg.width
    h = round(w * 9 / 16)
    fov = float(scene.rover.sensors[CAM].findtext("camera/horizontal_fov"))
    scale = HEIGHT * 2 * np.tan(fov / 2) / w
    v, u = np.mgrid[:h, :w]
    x, y = (u + 0.5 - w / 2) * scale, (h / 2 - v - 0.5) * scale
    left, right = abs(y - 0.89) < 0.11, abs(y + 0.89) < 0.11
    return {
        "left_approach": left & (x > -3) & (x < -1.5),
        "left_gap": left & (abs(x) < 0.6),
        "left_exit": left & (x > 1.5) & (x < 3),
        "right_center": right & (abs(x) < 0.6),
    }


def run(out, fixture, width=640, gazebo=False):
    scene = example(out, width)
    world = inspection_world(scene)
    before, initial = photo(scene, "before")

    def apply():
        subprocess.run([fixture, scene.tracks.path], check=True)

    images = {}
    if gazebo:
        images["ogre"] = native(scene, world, apply)
    else:
        apply()
        scene.update(0, 0)
    after, final = photo(scene, "after")
    images["hapke"] = before, after
    masks = regions(scene)
    # Convert slant range to vertical height with each pixel's actual angle.
    depth = (final - initial) * HEIGHT / initial * 1000
    report = {"depression_mm": {k: float(np.median(depth[m])) for k, m in masks.items()}}
    for name, (a, b) in images.items():
        delta = abs(a.astype(float) - b)
        report[name + "_mean_pixel_change"] = {k: float(delta[m].mean()) for k, m in masks.items()}
    text = json.dumps(report, indent=2)
    print(text)
    (out / "tracks.json").write_text(text + "\n")
    for k in masks:
        if k == "left_gap":
            assert np.max(abs(depth[masks[k]])) < 0.01
        else:
            assert 11 < report["depression_mm"][k] < 13
    for name in images:
        change = report[name + "_mean_pixel_change"]
        assert change["left_gap"] < 1 and min(v for k, v in change.items() if k != "left_gap") > 2
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("output/ci/tracks"))
    parser.add_argument("--fixture", type=Path, default=Path("build/soil/track_fixture"))
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--native", action="store_true")
    args = parser.parse_args()
    run(args.out, args.fixture, args.width, args.native)
