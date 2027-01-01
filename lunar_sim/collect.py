"""Plan random lunar traverses and record simulated sensor topics with ros2 bag record."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import multiprocessing
import os
import shutil
import tempfile
import tomllib
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from . import __version__
from .dem import SITES
from .drive_state import generate_motion
from .photometry import MODELS
from .render import RaySensors, display
from .routes import Planner
from .terrain import Level, RollingWindow, Terrain
from .world import ROCK_SHADOWS, Config, Scene


@dataclass(frozen=True)
class Campaign:
    """Route constraints, terrain seeds and ROS sensor sampling rates."""

    site: str = "mouton"
    area_m: tuple[float, float, float, float] = (-120, -120, 120, 120)
    terrain_seed: int = 18
    crater_density: float = 0.6
    rock_density: float = 0.7
    hour: float = 14.0
    season_deg: float = 270.0
    count: int = 30
    min_distance_m: float = 100.0
    max_distance_m: float = 100.0
    waypoint_seed: int = 42
    max_attempts: int = 3000
    max_slope_deg: float = 25.0
    record: bool = True
    speed_mps: float = 1.0
    motion_hz: int = 20
    camera_hz: int = 1
    lidar_hz: int = 1
    width: int = 224
    lidar_columns: int = 1024
    photometry: str = "hapke"
    camera_mount: str = Config.camera_mount
    headlights: bool = False
    headlight_intensity: float = Config.headlight_intensity
    rock_shadows: str = Config.rock_shadows

    def __post_init__(self) -> None:
        if self.rock_shadows not in ROCK_SHADOWS:
            raise ValueError(f"Choose rock_shadows from {ROCK_SHADOWS}")
        if self.site not in SITES or self.photometry not in MODELS:
            raise ValueError(f"Choose a site in {tuple(SITES)} and a model in {MODELS}")
        sizes = [
            self.count,
            self.max_attempts,
            self.motion_hz,
            self.camera_hz,
            self.lidar_hz,
            self.width,
            self.lidar_columns,
        ]
        if not all(type(k) is int and k > 0 for k in sizes):
            raise ValueError("Counts, rates, width and lidar_columns must be positive integers")
        if type(self.record) is not bool or not (0 < self.speed_mps <= 1):
            raise ValueError("Use a boolean record flag and a speed in (0, 1] m/s")
        if self.motion_hz % self.camera_hz or self.motion_hz % self.lidar_hz:
            raise ValueError("Camera and lidar rates must divide motion_hz")
        if self.lidar_columns not in (256, 512, 1024, 2048):
            raise ValueError("Use 256, 512, 1024 or 2048 lidar columns")
        if not (0 < self.min_distance_m <= self.max_distance_m < math.inf):
            raise ValueError("Require finite 0 < min_distance_m <= max_distance_m")
        if self.count > self.max_attempts:
            raise ValueError("max_attempts must be at least count")
        if not all(type(k) is int and k >= 0 for k in (self.terrain_seed, self.waypoint_seed)):
            raise ValueError("Use nonnegative integer seeds")
        if not (0 <= self.hour <= 24 and 0 <= self.season_deg <= 360):
            raise ValueError("Invalid local solar hour or season in degrees")
        if not all(0 <= k < math.inf for k in [self.rock_density, self.crater_density]):
            raise ValueError("Density multipliers must be finite and nonnegative")


def _json(path: Path, values: object) -> None:
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(values, indent=2, allow_nan=False) + "\n")
    tmp.replace(path)


def _scene(cfg: Campaign, out: Path, cache: Path) -> Scene:
    lat, lon = SITES[cfg.site]
    scene = Scene(
        Config(
            out=out,
            cache=cache,
            lat=lat,
            lon=lon,
            width=cfg.width,
            hour=cfg.hour,
            season=cfg.season_deg,
            seed=cfg.terrain_seed,
            model=cfg.photometry,
            camera_mount=cfg.camera_mount,
            headlights=cfg.headlights,
            headlight_intensity=cfg.headlight_intensity,
            rock_shadows=cfg.rock_shadows,
            clear_radius=0,
            quality="fast",
        )
    )
    scene.terrain = Terrain(
        scene.dem,
        seed=cfg.terrain_seed,
        crater_density=cfg.crater_density,
        rock_density=cfg.rock_density,
        clear_radius=0,
    )
    assert scene.rover is not None
    scene.rover.profile["columns"] = cfg.lidar_columns
    return scene


def plan(cfg: Campaign, scene: Scene, out: Path) -> dict[str, Any]:
    """Save the sampled paths, waypoints and reproducibility manifest."""
    planner = Planner(scene.terrain, cfg.area_m, cfg.max_slope_deg)
    paths, stats = [], []
    for i, (path, item) in enumerate(
        planner.generate(
            cfg.count, cfg.min_distance_m, cfg.max_distance_m, cfg.waypoint_seed, cfg.max_attempts
        ),
        1,
    ):
        paths.append(path)
        stats.append(dict(id=i, **item))
        print(
            f"Planned {i}/{cfg.count} at attempt {planner.attempts}, "
            f"{item['horizontal_length_m']:.2f} m",
            flush=True,
        )
    np.savez_compressed(
        out / "paths.npz",
        rocks=planner.rocks,
        craters=planner.craters,
        **{f"{k}_{j}": v for j, p in enumerate(paths, 1) for k, v in p.items()},
    )
    with (out / "waypoints.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "id",
                "start_east_m",
                "start_north_m",
                "goal_east_m",
                "goal_north_m",
                "straight_m",
                "planned_m",
                "min_clearance_m",
                "max_slope_deg",
                "min_turn_radius_m",
                "straight_intrusions",
            ]
        )
        for a in stats:
            writer.writerow(
                [
                    a["id"],
                    *a["start"],
                    *a["end"],
                    a["straight_length_m"],
                    a["horizontal_length_m"],
                    a["min_clearance_m"],
                    a["max_slope_deg"],
                    a["min_turn_radius_m"],
                    a["straight_intrusions"],
                ]
            )
    manifest = {
        "config": asdict(cfg),
        "latitude": scene.cfg.lat,
        "longitude": scene.cfg.lon,
        "datum_m": scene.dem.datum,
        "dem_product": scene.dem.product,
        "dem_region": scene.dem.site,
        "dem_sha256": scene.dem.sources,
        "sun_elevation_deg": scene.sun.elevation_deg,
        "sun_azimuth_deg": scene.sun.azimuth_deg,
        "attempts": planner.attempts,
        "rejected": dict(planner.rejected),
        "paths_sha256": _digest(out / "paths.npz"),
        "routes": stats,
    }
    _json(out / "plan.json", manifest)
    return manifest


def _digest(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


class Survey:
    """Hold one ray scene per process. For large areas, roll it along each route."""

    def __init__(self, cfg: Campaign, out: Path, cache: Path, domain: int) -> None:
        self.domain = domain
        self.cfg, self.out = cfg, out
        self.scene = _scene(cfg, out, cache)
        west, south, east, north = cfg.area_m
        centre = np.array([west + east, south + north]) / 2
        # A 20 cm sensor mesh includes all 25 cm obstacles. Allow space beyond
        # every centreline and align the window to the underlying tile lattice.
        extent = (
            np.abs(np.array(cfg.area_m).reshape(2, 2) - np.floor(centre / 48 + 0.5) * 48)
        ).max()
        radius = math.ceil((extent + 12) / 48)
        self.fixed = radius <= 3
        level = Level(48, 240, radius) if self.fixed else Level(16, 80, 4)
        self.scene.window = RollingWindow(self.scene.terrain, (level,))
        self.ray = None
        if self.fixed:
            self.move(*centre)

    def move(self, x: float, y: float) -> None:
        """Refresh the ray scene when a route crosses a terrain window boundary."""
        if self.ray is None or (not self.fixed and self.scene.needs_update(x, y)):
            if self.ray is not None:
                self.ray.close()
            self.scene.update(x, y, export=False)
            self.ray = RaySensors(self.scene)

    def record(self, i: int) -> dict[str, Any]:
        """Record a single verified route and atomically publish its output directory."""
        from .recording import record

        cfg, scene = self.cfg, self.scene
        assert scene.rover is not None
        with np.load(self.out / "paths.npz") as data:
            route = {k: data[f"{k}_{i}"] for k in ("x", "y", "s", "heading", "curvature")}
        dest = self.out / f"route_{i:03d}"
        motion = generate_motion(route, scene.terrain, scene.rover, cfg.speed_mps, cfg.motion_hz)
        distance = 0.0
        prev = None
        best = -1.0
        preview = None
        preview_time = t = 0.0
        returns = 0
        with tempfile.TemporaryDirectory(dir=self.out, prefix=f".{dest.name}-") as tmp:
            job = Path(tmp)
            bag = job / "bag"
            with record(bag, scene.rover, cfg.width, self.domain) as samples:
                for n, state in enumerate(motion):
                    t, pose = state[:2]
                    samples.motion(*state)
                    xy = pose[:2, 3]
                    if prev is not None:
                        distance += float(np.linalg.norm(xy - prev))
                    prev = xy
                    image = n % (cfg.motion_hz // cfg.camera_hz) == 0
                    scan = n % (cfg.motion_hz // cfg.lidar_hz) == 0
                    if not (image or scan):
                        continue
                    self.move(*xy)
                    assert self.ray is not None
                    head = pose @ scene.rover.frames["head_pitch_link"]
                    if image:
                        channels, _ = self.ray.camera("stereo_left", head, base=pose)
                        gray = display(channels[cfg.photometry])
                        samples.camera(gray)
                        variation = gray.std()
                        if variation > best:
                            best, preview, preview_time = variation, gray, t
                    if scan:
                        ranges, xyz = self.ray.scan(head)
                        returns += int(np.isfinite(ranges).sum())
                        samples.lidar(xyz)
            topics = dict(samples.counts)
            if returns == 0 or preview is None:
                raise RuntimeError(f"Invalid bag {i}, {topics}, valid returns {returns}")
            (mcap,) = bag.glob("*.mcap")
            result = {
                "recorded_distance_m": distance,
                "duration_s": t,
                "topic_counts": topics,
                "valid_points": returns,
                "bytes": mcap.stat().st_size,
                "sha256": _digest(mcap),
                "preview_time_s": preview_time,
                "image_std": float(best),
            }
            Image.fromarray(preview).save(job / "camera.png")
            _json(job / "record.json", result)
            job.rename(dest)
        print(
            f"Recorded {dest.name}, {distance:.2f} m, {returns:,} lidar returns, "
            f"{result['bytes'] / 1e6:.1f} MB",
            flush=True,
        )
        return result


def _batch(
    cfg: Campaign, out: Path, cache: Path, domain: int, pending: list[int]
) -> dict[int, dict[str, Any]]:
    survey = Survey(cfg, out, cache, domain)
    try:
        return {i: survey.record(i) for i in pending}
    finally:
        if survey.ray is not None:
            survey.ray.close()


def _existing(folder: Path) -> dict[str, Any]:
    data = json.loads((folder / "record.json").read_text())
    (mcap,) = (folder / "bag").glob("*.mcap")
    if _digest(mcap) != data["sha256"] or not (mcap.parent / "metadata.yaml").is_file():
        raise ValueError(f"Damaged recording {folder}")
    return data


def run(
    cfg: Campaign,
    out: Path,
    cache: Path,
    workers: int = 1,
    resume: bool = False,
    plan_only: bool = False,
) -> dict[str, Any]:
    """Plan or resume a survey and summarize the completed recordings."""
    if workers < 1:
        raise ValueError("Use at least one worker")
    out.mkdir(parents=True, exist_ok=True)
    scene = _scene(cfg, out, cache)
    if resume:
        meta: dict[str, Any] = json.loads((out / "plan.json").read_text())
        # A missing shadow mode means per-facet visibility, even when resuming.
        meta["config"].setdefault("rock_shadows", "facet")
        if (
            meta["config"] != json.loads(json.dumps(asdict(cfg)))
            or meta["paths_sha256"] != _digest(out / "paths.npz")
            or meta["dem_sha256"] != scene.dem.sources
        ):
            raise ValueError("Resume requires unchanged configuration, DEMs and paths")
    else:
        if any(out.iterdir()):
            raise FileExistsError(f"{out} is not empty. Use --resume or a new output directory")
        meta = plan(cfg, scene, out)
    pending = []
    for item in meta["routes"]:
        folder = out / f"route_{item['id']:03d}"
        if folder.exists():
            item.update(_existing(folder))
        else:
            pending.append(item["id"])
    if cfg.record and not plan_only and pending:
        if not shutil.which("ros2"):
            raise RuntimeError(
                "Source ROS 2 with ros2bag and rosbag2_storage_mcap, or use --plan-only"
            )
        try:
            from . import recording  # noqa: F401
        except ImportError as exc:
            raise RuntimeError(
                f"ROS 2 recording requires a matching ROS Python environment: {exc}"
            ) from exc
        # A separate DDS domain per worker keeps /clock, /tf and all sensors isolated.
        count = min(workers, len(pending))
        domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
        if domain < 0 or domain + count > 233:
            raise ValueError("Choose ROS_DOMAIN_ID and workers within domains 0 through 232")
        if count == 1:
            batches = [_batch(cfg, out, cache, domain, pending)]
        else:
            # Embree and DDS both start threads. Forking can inherit locked state.
            with ProcessPoolExecutor(
                count, mp_context=multiprocessing.get_context("spawn")
            ) as pool:
                tasks = [
                    pool.submit(_batch, cfg, out, cache, domain + k, pending[k::count])
                    for k in range(count)
                ]
                batches = [task.result() for task in tasks]
        for batch in batches:
            for i, result in batch.items():
                meta["routes"][i - 1].update(result)
    routes = meta["routes"]
    meta["total_straight_m"] = sum(r["straight_length_m"] for r in routes)
    meta["total_planned_m"] = sum(r["horizontal_length_m"] for r in routes)
    meta["total_recorded_m"] = sum(r.get("recorded_distance_m", 0) for r in routes)
    meta["recordings"] = sum("topic_counts" in r for r in routes)
    _json(out / "summary.json", meta)
    from .survey_report import report

    report(out, scene, meta)
    return meta


def main() -> None:
    """Parse a campaign and run the trajectory collection command."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", action="version", version=f"lunar-gazebo {__version__}")
    parser.add_argument("--config", type=Path, help="Campaign TOML file")
    parser.add_argument("--out", type=Path, default=Path("output/trajectories"))
    parser.add_argument(
        "--cache", type=Path, default=Path(os.environ.get("LUNAR_DEM_CACHE", Config.cache))
    )
    parser.add_argument("--workers", type=int, default=1, help="Parallel recording processes")
    parser.add_argument("--plan-only", action="store_true", help="Skip MCAP export")
    parser.add_argument(
        "--resume", action="store_true", help="Reuse saved plan and verified recordings"
    )
    for option in ("count", "min_distance_m", "max_distance_m", "waypoint_seed"):
        parser.add_argument("--" + option.replace("_", "-"), type=type(getattr(Campaign, option)))
    parser.add_argument("--area-m", type=float, nargs=4, metavar=("WEST", "SOUTH", "EAST", "NORTH"))
    parser.add_argument("--site", choices=SITES)
    parser.add_argument("--camera-mount", choices=("chassis", "mast"))
    parser.add_argument("--headlights", action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument("--headlight-intensity", type=float)
    parser.add_argument("--rock-shadows", choices=ROCK_SHADOWS)
    args = parser.parse_args()
    settings = tomllib.loads(args.config.read_text()) if args.config else {}
    settings.update(
        {k: v for k, v in vars(args).items() if k in Campaign.__annotations__ and v is not None}
    )
    try:
        cfg = Campaign(**settings)
        result = run(cfg, args.out, args.cache, args.workers, args.resume, args.plan_only)
    except (ValueError, TypeError, RuntimeError, FileExistsError) as err:
        parser.error(str(err))
    print(
        f"{result['total_planned_m']:.2f} m planned, {result['recordings']} bags. "
        f"Report saved to {args.out / 'report.html'}"
    )


if __name__ == "__main__":
    main()
