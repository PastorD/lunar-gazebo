"""Generate, drive or ray trace a lunar site."""

from __future__ import annotations

import argparse
from math import isfinite
from pathlib import Path

from . import __version__
from .dem import SITES
from .photometry import MODELS
from .rover import CAMERAS
from .world import ROCK_SHADOWS, Config, Scene


def add_world_options(p: argparse.ArgumentParser) -> None:
    """Register the terrain, rover and lighting options shared by the subcommands."""
    p.add_argument(
        "--out", type=Path, default=Path("output"), help="specific directory for this run"
    )
    p.add_argument("--cache", type=Path, default=Config.cache, help="verified DEM cache")
    location = p.add_mutually_exclusive_group()
    location.add_argument("--site", choices=SITES, default="mouton", help="polar preset")
    location.add_argument(
        "--location", nargs=2, type=float, metavar=("LAT", "LON"), help="degrees, east positive"
    )
    p.add_argument(
        "--regional-only",
        action="store_true",
        help="use the regional 80 m grid only, skipping PGDA 104",
    )
    p.add_argument("--radius-km", type=float, default=80.0, help="regional terrain radius, 1–150")
    p.add_argument("--seed", type=int, default=42, help="procedural random seed")
    p.add_argument(
        "--quality",
        choices=["fast", "standard", "fine"],
        default="standard",
        help="mesh resolution",
    )
    p.add_argument(
        "--clear-radius",
        type=float,
        default=2.4,
        help="level spawn pad radius, m. Zero disables it",
    )
    p.add_argument("--hour", type=float, default=14.0, help="local solar hour over a lunar day")
    p.add_argument(
        "--season", type=float, default=270.0, help="solar longitude, 270 is southern summer"
    )
    p.add_argument("--yaw", type=float, default=0.0, help="initial yaw, degrees CCW from east")
    p.add_argument("--speed", type=float, default=0.0, help="commanded wheel peripheral speed, m/s")
    p.add_argument(
        "--soil", choices=["rigid", "bekker-wong", "scm"], default="rigid", help="contact model"
    )
    p.add_argument(
        "--backend",
        choices=("cpu", "gpu", "gl"),
        default="cpu",
        help="photometry via NumPy, hardware OpenGL compute, or OpenGL allowing software",
    )
    p.add_argument(
        "--pitch", type=float, default=0, help="initial head pitch in degrees, positive down (±35)"
    )
    p.add_argument(
        "--rock-shadows",
        choices=ROCK_SHADOWS,
        default=Config.rock_shadows,
        help="test each rock facet in photometric cameras, or also require sunlit ground below it",
    )
    p.add_argument("--model", choices=MODELS, default="hapke", help="ray-traced camera response")
    p.add_argument(
        "--disc-samples",
        type=int,
        default=1,
        help="shadow rays per hit, use 7 or more for penumbrae",
    )
    p.add_argument(
        "--aa", type=int, choices=[1, 2, 3], default=1, help="photometric subpixel grid per axis"
    )
    p.add_argument("--width", type=int, default=640, help="camera width in pixels (16:9)")
    p.add_argument(
        "--cameras", choices=["left", "stereo", "dash", "all"], default="stereo", help="camera set"
    )
    p.add_argument(
        "--camera-mount",
        choices=("chassis", "mast"),
        default=Config.camera_mount,
        help="built-in camera location (front deck or movable mast)",
    )
    p.add_argument("--headlights", action="store_true", help="enable two chassis spotlights")
    p.add_argument(
        "--headlight-intensity",
        type=float,
        default=Config.headlight_intensity,
        help="relative power per spotlight when enabled",
    )


def parser() -> argparse.ArgumentParser:
    """Build the command parser without starting Gazebo."""
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    p.add_argument("--version", action="version", version=f"lunar-gazebo {__version__}")
    p.add_argument("action", choices=["build", "run", "snapshot"])
    add_world_options(p)
    vehicle = p.add_mutually_exclusive_group()
    vehicle.add_argument("--robot", type=Path, help="simulation-ready URDF or Xacro")
    vehicle.add_argument("--world-only", action="store_true", help="omit the built-in rover")
    p.add_argument(
        "--follow", help="roll terrain around an externally spawned model in --world-only"
    )
    p.add_argument("--robot-config", type=Path, help="optional YAML for a custom robot")
    p.add_argument("--xacro-arg", action="append", default=[], metavar="KEY:=VALUE")
    p.add_argument("--spawn-height", type=float, help="URDF root height above terrain in metres")
    p.add_argument("--compare", action="store_true", help="output every model in a single snapshot")
    p.add_argument(
        "--physics-only", action="store_true", help="disable all optical and lidar sensors"
    )
    p.add_argument("--headless", action="store_true", help="server only with EGL")
    p.add_argument(
        "--photo-hz",
        type=float,
        default=1.0,
        help="live photometric update target in sim Hz, zero for OGRE only",
    )
    p.add_argument(
        "--until",
        type=float,
        default=0.0,
        help="stop after this many seconds of simulated time, zero for continuous",
    )
    p.add_argument(
        "--timeout", type=float, default=0.0, help="optional live wall time limit in seconds"
    )
    p.add_argument(
        "--record",
        action="store_true",
        help="save latest native and photometric samples (run only)",
    )
    return p


def world_config(a: argparse.Namespace, *, sensors: bool, live: bool) -> Config:
    """Resolve the requested site and sensor configuration."""
    lat, lon = a.location or SITES[a.site]
    return Config(
        out=a.out,
        cache=a.cache,
        lat=lat,
        lon=lon,
        hour=a.hour,
        season=a.season,
        radius_km=a.radius_km,
        seed=a.seed,
        quality=a.quality,
        soil=a.soil,
        model=a.model,
        rock_shadows=a.rock_shadows,
        backend=a.backend,
        pitch=a.pitch,
        speed=a.speed,
        width=a.width,
        aa=a.aa,
        disc_samples=a.disc_samples,
        yaw=a.yaw,
        clear_radius=a.clear_radius,
        cameras={
            "left": CAMERAS[:1],
            "stereo": CAMERAS[:2],
            "dash": CAMERAS[2:],
            "all": CAMERAS,
        }[a.cameras],
        camera_mount=a.camera_mount,
        headlights=a.headlights,
        headlight_intensity=a.headlight_intensity,
        sensors=sensors,
        fine=not a.regional_only,
        stream_rocks=live,
        robot=getattr(a, "robot", None),
        robot_config=getattr(a, "robot_config", None),
        world_only=getattr(a, "world_only", False),
        follow=getattr(a, "follow", None),
        spawn_height=getattr(a, "spawn_height", None),
        xacro_args=tuple(getattr(a, "xacro_arg", ())),
    )


def main() -> None:
    """Run the selected generation, simulation or rendering command."""
    p = parser()
    a = p.parse_args()
    if a.compare and a.action != "snapshot":
        p.error("--compare requires snapshot")
    if a.physics_only and (a.record or a.action == "snapshot"):
        p.error("sensors required for recording and snapshots")
    controls = (a.clear_radius, a.until, a.timeout, a.photo_hz)
    if a.disc_samples < 1 or not all(isfinite(x) and x >= 0 for x in controls):
        p.error("invalid sample count, spawn radius, rate or duration")
    if a.action == "snapshot" and (a.world_only or a.robot):
        p.error("snapshot uses the built-in rover. Use run --record for a custom camera")
    if a.follow and (not a.world_only or a.action != "run"):
        p.error("--follow requires run --world-only")
    if a.world_only and a.record:
        p.error("--record requires a robot")
    if not a.robot and (a.robot_config or a.xacro_arg or a.spawn_height is not None):
        p.error("--robot-config, --xacro-arg and --spawn-height require --robot")
    if (a.world_only or a.robot) and (a.pitch or a.speed):
        p.error("--pitch and --speed drive the built-in rover. Use your robot's own controller")
    try:
        cfg = world_config(a, sensors=not a.physics_only, live=a.action == "run")
        s = Scene(cfg)
    except (ValueError, FileNotFoundError) as exc:
        p.error(str(exc))
    if a.robot and a.record and not s.cameras:
        p.error("No supported cameras for --record. Record native sensor topics with ros2 bag")
    lat, lon = cfg.lat, cfg.lon
    print(
        f"Site ({lat}, {lon}), datum {s.dem.datum:.3f} m, Sun azimuth {s.sun.azimuth_deg:.2f}°, "
        f"elevation {s.sun.elevation_deg:.2f}°",
        flush=True,
    )
    if a.action == "snapshot":
        from .render import snapshot

        s.update(0, 0, False)
        s.metadata()
        valid = snapshot(s, MODELS if a.compare else None, a.disc_samples)
        print(f"{valid} valid OS1 beams, images and arrays in {cfg.out}")
        return
    if a.action == "run" and cfg.soil == "scm" and (cfg.sensors or not a.headless):
        s.enable_tracks()
    file = s.build()
    print(f"World written to {file}", flush=True)
    if a.action == "run":
        from .live import launch

        launch(
            s,
            file,
            headless=a.headless,
            rate=a.photo_hz,
            disc_samples=a.disc_samples,
            until=a.until,
            timeout=a.timeout,
            record=a.record,
        )


if __name__ == "__main__":
    main()
