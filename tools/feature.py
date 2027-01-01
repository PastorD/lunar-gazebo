"""Generate individual lunar features, a Gazebo test world and a matching Hapke view."""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from collections import deque
from collections.abc import Iterator
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
from PIL import Image

from lunar_sim.materials import write_materials
from lunar_sim.render import RaySensors, display
from lunar_sim.rover import Rover, transform
from lunar_sim.terrain import Crater, Level, Mesh, Terrain, Tile, lifetime_myr
from lunar_sim.world import Config, tag, terrain_model

# Values are in metres, degrees and fractions of the crater retention time.
CASES: dict[str, dict[str, Any]] = {
    "fresh": {"kind": "crater", "age": 0.0},
    "worn": {"kind": "crater", "age": 0.35},
    "old": {"kind": "crater", "age": 0.95},
    "low": {"kind": "rock", "seed": 1},
    "block": {"kind": "rock", "seed": 5, "ejecta": True},
    "coarse": {"kind": "rock", "seed": 5, "ejecta": True, "step": 0.25},
}


RockCandidate = tuple[float, float, float, int, int | None]


class Specimen(Terrain):
    """Keep normal meshing, textures, diffusion and ejecta, isolate one source."""

    def __init__(self, feature: Crater | RockCandidate, centre: float) -> None:
        super().__init__(
            lambda x, y: np.zeros(np.broadcast(x, y).shape), seed=42, roughness=0, clear_radius=0
        )
        self.feature = feature
        self.centre = centre

    def _nearby(self, *_args: float, **_kwargs: float) -> Iterator[Crater]:
        if isinstance(self.feature, Crater):
            yield self.feature

    def _background(self, i: int, j: int) -> tuple[RockCandidate, ...]:
        if not isinstance(self.feature, Crater) and i == j == int(self.centre // 8):
            return (self.feature,)
        return ()


def example(
    out: Path,
    kind: str,
    diameter: float | None = None,
    age: float = 0,
    ratio: float = 0.10,
    seed: int = 5,
    ejecta: bool = False,
    step: float = 0.025,
    sun: float = 8,
    width: int = 768,
    aa: int = 2,
) -> tuple[SimpleNamespace, Tile, dict[str, Any]]:
    """Create an isolated feature and describe the matching fixed camera and Sun."""
    crater = kind == "crater"
    d = (4.0 if crater else 0.8) if diameter is None else diameter
    low, high = (0.5, 12) if crater else (0.07, 2)
    if not (
        low <= d <= high
        and 0 <= age <= 1
        and 0.06 <= ratio <= 0.16
        and 1 <= sun <= 60
        and seed >= 0
        and step in (0.025, 0.0625, 0.125, 0.25)
    ):
        raise ValueError("Feature parameters outside the supported range")
    if not crater and d < max(0.07, 0.8 * step):
        raise ValueError("Rock would be culled at this pitch. Select a finer mesh.")
    cfg = Config(out=out.resolve(), width=width, aa=aa, disc_samples=5)
    cfg.out.mkdir(parents=True, exist_ok=True)
    # Sample the bowl at a constant number of points per diameter. The isolated
    # rock still uses the real terrain pitch for LOD selection and culling.
    size = max(4, math.ceil(20 * d) / 2)
    level = Level(4 * d, 400, 1) if crater else Level(size, round(size / step), 1)
    c = level.tile_size / 2
    if crater:
        feature = Crater(c, c, d, age * lifetime_myr(d), ratio, seed)
    else:
        feature = (c, c, d, seed, 0 if ejecta else None)
    ground = Specimen(feature, c)
    tile = Tile(ground, level, 0, 0, 0)
    rover = Rover()
    # A dedicated fixed camera can approach small rocks more closely than the mast.
    sensor = rover.sensors["stereo_left"]
    fov = sensor.find("camera/horizontal_fov")
    assert fov is not None
    fov.text = str(math.radians(50))
    pitch = math.radians(36 if crater else 27)
    dz = 0 if crater else 0.275 * d
    r = (1.86 if crater else 2.2) * d
    xyz = (c - r * math.cos(pitch), c, dz + r * math.sin(pitch))
    light = np.array(
        [
            -0.5 * math.cos(math.radians(sun)),
            math.sqrt(0.75) * math.cos(math.radians(sun)),
            math.sin(math.radians(sun)),
        ]
    )
    scene = SimpleNamespace(
        cfg=cfg,
        rover=rover,
        sun=SimpleNamespace(direction=light),
        window=SimpleNamespace(tiles={tile.name: tile}),
        spawn_z=0,
        far=Mesh(np.empty((0, 3)), np.empty((0, 3), dtype="i"), np.empty((0, 2))),
    )
    info: dict[str, Any] = {
        "kind": kind,
        "diameter_m": d,
        "seed": seed,
        "sun_elevation_deg": sun,
        "grid_m": level.step,
        "camera_xyz": xyz,
        "pitch_rad": pitch,
        "width": width,
        "camera_fov_deg": 50,
        "aa": aa,
        "disc_samples": cfg.disc_samples,
        "rock_faces": len(tile.rock_mesh().faces),
    }
    if isinstance(feature, Crater):
        info.update(
            fraction=age,
            age_myr=feature.age_myr,
            fresh_ratio=ratio,
            relief_m=float(np.ptp(feature.profile)),
            fragments=len(ground._rock_candidates(*tile.bounds, max(0.07, level.step * 0.8))),
        )
    else:
        info.update(ejecta=ejecta, exposed_m=float(tile.rock_mesh().vertices[:, 2].max()))
    (out / "feature.json").write_text(json.dumps(info, indent=2) + "\n")
    return scene, tile, info


def render(scene: SimpleNamespace, info: dict[str, Any]) -> None:
    """Save the Hapke image for the inspection camera."""
    rays = RaySensors(scene)
    try:
        # Match the optical centre and orientation of the static OGRE sensor.
        pose = transform(info["camera_xyz"], (0, info["pitch_rad"], 0))
        images, _ = rays.camera("stereo_left", world_pose=pose)
        pixels = display(images["hapke"])
        Image.fromarray(pixels).save(scene.cfg.out / "hapke.png")
    finally:
        rays.close()


def world(scene: SimpleNamespace, tile: Tile, info: dict[str, Any]) -> Path:
    """Export the patch and inspection camera as a self-contained Gazebo world."""
    out = scene.cfg.out
    write_materials(out, scene.cfg.seed)
    (out / "lunar.mtl").write_text("newmtl ground\nKd 1 1 1\nKs 0 0 0\n")
    root = ET.Element("sdf", version="1.12")
    w = ET.SubElement(root, "world", name="feature")
    tag(w, "gravity", "0 0 -1.62")
    for name, cls in (
        ("physics", "Physics"),
        ("scene-broadcaster", "SceneBroadcaster"),
        ("sensors", "Sensors"),
    ):
        plugin = ET.SubElement(
            w, "plugin", filename=f"gz-sim-{name}-system", name=f"gz::sim::systems::{cls}"
        )
        if name == "sensors":
            tag(plugin, "render_engine", "ogre2")
    lights = ET.SubElement(w, "scene")
    tag(lights, "ambient", "0 0 0 1")
    tag(lights, "background", "0 0 0 1")
    tag(lights, "shadows", "true")
    sun = ET.SubElement(w, "light", type="directional", name="sun")
    tag(sun, "direction", " ".join(map(str, -scene.sun.direction)))
    tag(sun, "cast_shadows", "true")
    tag(sun, "diffuse", "1 1 1 1")
    tag(sun, "specular", "1 1 1 1")
    tag(sun, "intensity", 5)
    w.append(
        terrain_model(
            "patch", [("regolith", tile.mesh()), ("rock", tile.rock_mesh())], out, "rigid"
        )
    )
    camera = ET.SubElement(w, "model", name="inspection")
    tag(camera, "static", "true")
    tag(camera, "pose", " ".join(map(str, (*info["camera_xyz"], 0, info["pitch_rad"], 0))))
    link = ET.SubElement(camera, "link", name="optics")
    sensor = ET.SubElement(link, "sensor", name="camera", type="camera")
    tag(sensor, "topic", "/feature/image")
    tag(sensor, "update_rate", 5)
    tag(sensor, "always_on", "true")
    camera = ET.SubElement(sensor, "camera")
    tag(camera, "horizontal_fov", math.radians(info["camera_fov_deg"]))
    img = ET.SubElement(camera, "image")
    tag(img, "width", scene.cfg.width)
    tag(img, "height", round(scene.cfg.width * 9 / 16))
    tag(img, "format", "R8G8B8")
    clip = ET.SubElement(camera, "clip")
    tag(clip, "near", 0.005)
    tag(clip, "far", 100)
    ET.indent(root)
    file = out / "feature.sdf"
    ET.ElementTree(root).write(file, encoding="utf-8", xml_declaration=True)
    return file


def capture(file: Path) -> None:
    """Wait for a textured, nonblank frame from the native Gazebo sensor."""
    from lunar_sim.live import Image as GazeboImage
    from lunar_sim.live import Node

    images: deque[GazeboImage] = deque(maxlen=3)
    node = Node()
    if not node.subscribe(GazeboImage, "/feature/image", images.append):
        raise RuntimeError("Cannot subscribe to /feature/image")
    proc = subprocess.Popen(
        ["gz", "sim", "-s", "-r", "--headless-rendering", str(file)], start_new_session=True
    )
    try:
        deadline = time.monotonic() + 70
        while proc.poll() is None and time.monotonic() < deadline:
            if len(images) >= 3:
                frame = images[-1]
                bitmap = Image.frombytes("RGB", (frame.width, frame.height), frame.data)
                if np.asarray(bitmap).std() > 4:
                    bitmap.save(file.parent / "ogre.png")
                    return
            time.sleep(0.1)
        raise RuntimeError(f"No valid Gazebo camera frames for {file}")
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()


def main() -> None:
    """Generate one feature or the preset gallery and selected camera outputs."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("crater", "rock", "gallery"))
    parser.add_argument("--out", type=Path, default=Path("output/feature"))
    parser.add_argument("--width", type=int, default=768)
    parser.add_argument("--aa", type=int, default=2)
    parser.add_argument("--diameter", type=float)
    parser.add_argument("--age", type=float, default=0, help="fraction of crater lifetime, 0 to 1")
    parser.add_argument("--ratio", type=float, default=0.10, help="fresh depth / diameter")
    parser.add_argument("--seed", type=int, default=5)
    parser.add_argument("--ejecta", action="store_true", help="apply the ejecta shape exponent")
    parser.add_argument(
        "--step", type=float, default=0.025, help="terrain pitch for selecting rock detail"
    )
    parser.add_argument("--sun", type=float, default=8, help="Sun elevation in degrees")
    parser.add_argument("--world", action="store_true", help="also export a static Gazebo world")
    parser.add_argument(
        "--native", action="store_true", help="export the world and capture the OGRE 2 camera"
    )
    parser.add_argument("--skip-hapke", action="store_true")
    parser.add_argument("--case", choices=CASES, help="select one preset from the gallery")
    args = parser.parse_args()
    if args.kind == "gallery":
        cases = {args.case: CASES[args.case]} if args.case else CASES
        if args.native and not args.case:
            # Isolate native transport subscriptions and EGL processes.
            for name in CASES:
                subprocess.run(
                    [
                        sys.executable,
                        "-m",
                        "tools.feature",
                        "gallery",
                        "--case",
                        name,
                        "--native",
                        "--out",
                        str(args.out),
                        "--width",
                        str(args.width),
                        "--aa",
                        str(args.aa),
                        *(["--skip-hapke"] if args.skip_hapke else []),
                    ],
                    env=dict(os.environ, GZ_PARTITION=f"feature-{os.getpid()}-{name}"),
                    check=True,
                )
            return
    else:
        if args.case:
            parser.error("--case requires gallery")
        cases = {
            "": {
                key: vars(args)[key]
                for key in ("kind", "diameter", "age", "ratio", "seed", "ejecta", "step", "sun")
            }
        }
    for name, settings in cases.items():
        scene, tile, info = example(args.out / name, **settings, width=args.width, aa=args.aa)
        print(name, info, flush=True)
        if not args.skip_hapke:
            render(scene, info)
        if args.world or args.native:
            file = world(scene, tile, info)
            if args.native:
                capture(file)


if __name__ == "__main__":
    main()
