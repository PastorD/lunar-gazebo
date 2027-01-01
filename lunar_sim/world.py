"""Generate Gazebo SDF and keep rolling meshes, camera geometry and contact data together."""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from collections.abc import Iterable
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path
from typing import Any, Protocol

import numpy as np
from scipy.spatial.transform import Rotation

from .dem import SITES, PolarDEM
from .lights import HEADLIGHT_INTENSITY, SUN_INTENSITY
from .materials import write_materials
from .mounts import cameras_for, mount_for
from .robot import load_robot
from .rover import CAMERAS, Rover
from .sun import solar_visibility, sun_position
from .terrain import (
    DEFAULT_LEVELS,
    FIXED_DIAMETER,
    Level,
    LooseRock,
    Mesh,
    Rock,
    RollingWindow,
    Terrain,
    merge_rocks,
    placed_mesh,
)
from .tracks import Tracks

ROCK_SHADOWS = ("facet", "ground")


@dataclass
class Config:
    """World generation, rendering and rover configuration."""

    out: Path = Path("output")
    cache: Path = Path.home() / ".cache/lunar-gazebo"
    lat: float = SITES["mouton"][0]
    lon: float = SITES["mouton"][1]
    hour: float = 14.0
    season: float = 270.0
    radius_km: float = 80.0
    seed: int = 42
    quality: str = "standard"
    soil: str = "rigid"
    model: str = "hapke"
    backend: str = "cpu"
    pitch: float = 0.0
    camera_mount: str = "chassis"
    headlights: bool = False
    headlight_intensity: float = HEADLIGHT_INTENSITY
    speed: float = 0.0
    width: int = 640
    aa: int = 1
    disc_samples: int = 1
    yaw: float = 0.0
    clear_radius: float = 2.4
    cameras: tuple[str, ...] = CAMERAS[:2]
    sensors: bool = True
    fine: bool = True
    stream_rocks: bool = False
    rock_shadows: str = "facet"
    robot: Path | None = None
    robot_config: Path | None = None
    xacro_args: tuple[str, ...] = ()
    spawn_height: float | None = None
    world_only: bool = False
    follow: str | None = None

    def __post_init__(self) -> None:
        if self.camera_mount not in ("chassis", "mast"):
            raise ValueError("Choose chassis or mast for camera_mount")
        if not isinstance(self.headlights, bool) or not 0 < self.headlight_intensity < np.inf:
            raise ValueError("Use boolean headlights and a finite positive headlight intensity")
        if (self.robot or self.world_only) and (self.headlights or self.camera_mount != "chassis"):
            raise ValueError("Declare cameras and lights in your own robot description")
        if self.world_only and (self.robot or self.soil != "rigid"):
            raise ValueError(
                "Use --robot for deformable wheel contact. --world-only uses rigid soil"
            )
        if self.spawn_height is not None and not np.isfinite(self.spawn_height):
            raise ValueError("--spawn-height must be finite")
        if not (1 <= self.radius_km <= 150 and 64 <= self.width <= 2048 and abs(self.speed) <= 1):
            raise ValueError("use a 1–150 km radius, 64–2048 pixels and ±1 m/s or less")
        if self.rock_shadows not in ROCK_SHADOWS:
            raise ValueError("Choose facet or ground for rock_shadows")
        if self.backend not in ("cpu", "gpu", "gl"):
            raise ValueError("invalid photometric backend")
        if abs(self.pitch) > 35:
            raise ValueError("head pitch must be within ±35 degrees")
        if self.aa not in (1, 2, 3):
            raise ValueError("choose a 1, 2 or 3 sample grid per pixel axis")
        if self.soil not in ("rigid", "bekker-wong", "scm"):
            raise ValueError("invalid contact method")
        self.out = self.out.resolve()
        self.cache = self.cache.resolve()


def backdrop(window: RollingWindow, radius: float, fast: bool = False) -> Mesh:
    """Connect the perimeter to polar DEM rings. Never invent heights beyond the raster."""
    assert window.bounds is not None
    x0, y0, x1, y1 = window.bounds
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    extent = (x1 - x0) / 2
    count = round(2 * extent / window.levels[-1].step)
    t = np.linspace(-1, 1, count, endpoint=False)
    e = np.ones_like(t)
    square = np.vstack((np.c_[t, -e], np.c_[e, t], np.c_[-t, e], np.c_[-e, -t]))
    length = np.linalg.norm(square, axis=1)
    # First ring is the exact square tile boundary. Blend into circular rings.
    r = np.geomspace(extent, radius, 90 if fast else 240)[:, None]
    blend = np.minimum(1, (r - extent) / (3 * extent))
    distance = r * (1 + (1 - blend) * (length - 1))
    x, y = (distance[..., None] * (square / length[:, None])).transpose(2, 0, 1)
    x += cx
    y += cy
    z = np.asarray(window.terrain.dem(x, y))
    z[0] = window.terrain.height(x[0], y[0])
    z[1] = 0.5 * (z[1] + window.terrain.height(x[1], y[1]))
    a = np.arange(x.size - len(square)).reshape(-1, len(square))
    b = np.roll(a, -1, axis=1)
    k = len(square)
    faces = np.vstack(
        (
            np.stack((a, a + k, b + k), axis=-1).reshape(-1, 3),
            np.stack((a, b + k, b), axis=-1).reshape(-1, 3),
        )
    )
    v = np.c_[x.ravel(), y.ravel(), z.ravel()]
    valid = np.isfinite(v[:, 2])
    if not valid.all():
        faces = np.cumsum(valid)[faces[valid[faces].all(axis=1)]] - 1
        v = v[valid]
    return Mesh(v, faces.astype("i"), v[:, :2] / 2)


def tag(parent: ET.Element, key: str, value: object) -> None:
    """Append a scalar SDF child element."""
    ET.SubElement(parent, key).text = str(value)


def _visual(
    link: ET.Element,
    name: str,
    kind: str,
    mesh: Mesh,
    out: Path,
    distant: bool = False,
    *,
    original: str | None = None,
    label: str | None = None,
) -> ET.Element:
    if not np.isfinite(mesh.vertices).all():
        raise ValueError("local window is outside LOLA coverage")
    label = label or kind
    path = out / f"{original or name}_{label}.obj"
    if not original:
        mesh.write_obj(path)
    uri = path.as_uri()
    visual = ET.SubElement(link, "visual", name=label)
    geom = ET.SubElement(visual, "geometry")
    tag(ET.SubElement(geom, "mesh"), "uri", uri)
    tag(visual, "cast_shadows", "false" if distant else "true")
    material = ET.SubElement(visual, "material")
    if distant:
        tag(material, "diffuse", ".41 .40 .39 1")
        tag(material, "specular", "0 0 0 1")
    else:
        # OGRE2 multiplies the sampled albedo by the material's diffuse tint.
        tag(material, "diffuse", (f"{mesh.albedo_scale:g} " * 3) + "1")
        tag(material, "ambient", "1 1 1 1")
        pbr = ET.SubElement(ET.SubElement(material, "pbr"), "metal")
        tag(pbr, "metalness", 0)
        for key, channel in [
            ("albedo_map", "albedo"),
            ("normal_map", "normal"),
            ("roughness_map", "roughness"),
        ]:
            tag(pbr, key, (out / f"{kind}_{channel}.png").as_uri())
    return geom


def _contact(link: ET.Element, name: str, mask: int) -> ET.Element:
    collision = ET.SubElement(link, "collision", name=name)
    surface = ET.SubElement(collision, "surface")
    tag(ET.SubElement(surface, "contact"), "collide_bitmask", mask)
    return collision


def terrain_model(
    name: str, surfaces: Iterable[tuple[str, Mesh]], out: Path, soil: str, distant: bool = False
) -> ET.Element:
    """Build a static SDF tile with contact masks for the selected soil model."""
    model = ET.Element("model", name=name)
    tag(model, "static", "true")
    link = ET.SubElement(model, "link", name="terrain")
    for kind, mesh in surfaces:
        if not len(mesh.faces):
            continue
        geom = _visual(link, name, kind, mesh, out, distant)
        if not distant:
            # Bit 1 is vehicle contact. Bit 2 keeps stones on solid ground
            # while the soft-soil system alone supports the wheels.
            support = soil != "rigid" and kind == "regolith"
            label = "rock_support" if support else kind + "_collision"
            _contact(link, label, 2 if support else 3).append(geom)
    return model


def _surface_model(
    name: str, meshes: Iterable[Mesh], original: str | None, out: Path
) -> ET.Element:
    """Replace only visuals. The wheel solver and rock support keep their reference."""
    model = ET.Element("model", name=name)
    tag(model, "static", "true")
    link = ET.SubElement(model, "link", name="surface")
    for i, mesh in enumerate(meshes):
        label = f"regolith_{i}" if i else "regolith"
        _visual(link, name, "regolith", mesh, out, original=original, label=label)
    return model


def loose_model(name: str, body: LooseRock, out: Path) -> ET.Element:
    """One free lunar-gravity rigid body, with its own local visual and inertia."""
    model = ET.Element("model", name=name)
    tag(model, "static", "false")
    xyz = body.pose[:3, 3]
    rpy = Rotation.from_matrix(body.pose[:3, :3]).as_euler("xyz")
    tag(model, "pose", " ".join(map(str, np.r_[xyz, rpy])))
    link = ET.SubElement(model, "link", name="stone")
    inertial = ET.SubElement(link, "inertial")
    tag(inertial, "mass", body.mass)
    inertia = ET.SubElement(inertial, "inertia")
    squares = body.size**2
    for axis, value in zip(("ixx", "iyy", "izz"), body.mass * (squares.sum() - squares) / 12):
        tag(inertia, axis, value)
    collision = _contact(link, "rock_collision", 3)
    box = ET.SubElement(ET.SubElement(collision, "geometry"), "box")
    tag(box, "size", " ".join(map(str, body.size)))
    ode = ET.SubElement(ET.SubElement(collision.findall("surface")[0], "friction"), "ode")
    for key in ("mu", "mu2"):
        tag(ode, key, 0.85)
    _visual(link, name, "rock", body.mesh, out)
    return model


class ElevationModel(Protocol):
    """Elevation data and horizon profiles required to construct a scene."""

    @property
    def product(self) -> str:
        """Return the elevation product name."""
        ...

    @property
    def site(self) -> str | None:
        """Return the selected region, if applicable."""
        ...

    @property
    def datum(self) -> float:
        """Return the reference elevation in metres."""
        ...

    @property
    def sources(self) -> object:
        """Return provenance data for the site manifest."""
        ...

    def __call__(self, x: np.ndarray, y: np.ndarray, /) -> np.ndarray | float:
        """Sample local elevations for broadcast-compatible coordinates."""
        ...

    def horizon(
        self, az: float | np.ndarray, radius: float, /
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Sample the ridge elevation, range and coverage at each azimuth."""
        ...


class Scene:
    """Terrain, robot and lighting state shared by Gazebo and the ray sensors."""

    def __init__(self, cfg: Config, *, dem: ElevationModel | None = None) -> None:
        self.cfg = cfg
        self.robot = None
        self.rover = None
        self.cameras = {}
        self.base_mount = None
        self.tracked_model = cfg.follow
        height = 0.0
        if cfg.robot:
            self.robot = load_robot(
                cfg.robot,
                soil=cfg.soil,
                config=cfg.robot_config,
                xacro_args=cfg.xacro_args,
                sensors=cfg.sensors,
            )
            self.tracked_model = self.robot.name
            if self.robot.base_link:
                self.base_mount = mount_for(self.robot, self.robot.base_link)
            self.cameras = cameras_for(self.robot)
            cfg.cameras = tuple(self.cameras)
            height = cfg.spawn_height
            if height is None:
                if self.robot.clearance is None:
                    raise ValueError(
                        "Set --spawn-height for a robot with mesh or missing collisions"
                    )
                height = self.robot.clearance + 0.01
        elif cfg.world_only:
            cfg.cameras = ()
            # With no tracking target there is no moving activation zone. Keep
            # loose stones dynamic throughout the fixed window for late spawns.
            if not cfg.follow:
                cfg.stream_rocks = False
        else:
            self.rover = Rover(camera_mount=cfg.camera_mount)
            self.tracked_model = "rover"
            height = 0.91
        self.sun = sun_position(cfg.lat, cfg.lon, cfg.hour, cfg.season)
        self.dem = dem if dem is not None else PolarDEM(cfg.lat, cfg.lon, cfg.cache, cfg.fine)
        self.terrain = Terrain(self.dem, seed=cfg.seed, clear_radius=cfg.clear_radius)
        levels = {
            "fast": (Level(8, 64, 2), Level(16, 32, 2), Level(32, 32, 2)),
            "standard": DEFAULT_LEVELS,
            "fine": (Level(4, 160, 2), Level(8, 160, 2), *DEFAULT_LEVELS[1:]),
        }
        # In fine mode the intermediate coverage is 8, 16, 32, 64 metres.
        self.window = RollingWindow(self.terrain, levels=levels[cfg.quality])
        self.models = {}
        self.tracks = None
        self.loose_rocks = {}
        self.parked = {}
        self._rock_center = None
        self._rock_memory = {}
        self._revision = 0
        self.far_name = None
        self.spawn_z = float(self.terrain.height(0.0, 0.0)) + height
        self.cfg.out.mkdir(exist_ok=True, parents=True)

    def enable_tracks(self, snapshot: bytes | None = None) -> None:
        """Call before the first update. Never inherit a previous session's tracks."""
        if self.cfg.soil != "scm" or self.window.tiles:
            raise ValueError("Enable tracks on a fresh SCM scene")
        path = self.cfg.out / "deformation.bin"
        if snapshot is None:
            path.unlink(missing_ok=True)
            self.tracks = Tracks(path)
        else:
            self.tracks = Tracks(None)
            self.tracks.load(snapshot)

    def needs_update(self, x: float, y: float) -> bool:
        """Check whether terrain, stones or wheel tracks need refreshing."""
        return self._rolling(x, y) or (self.tracks is not None and self.tracks.pending())

    def _rolling(self, x: float, y: float) -> bool:
        return self.window.needs_update(x, y) or (
            self.cfg.stream_rocks
            and (self._rock_center is None or np.hypot(*(self._rock_center - (x, y))) >= 2)
        )

    def sync_rock_poses(self, poses: dict[str, np.ndarray]) -> None:
        """Keep the last observed world poses, including when a tile retires."""
        for name, pose in poses.items():
            body = self.loose_rocks.get(name)
            if body is not None:
                body.pose = pose.copy()
                self._rock_memory[name] = (body.rock, body.pose)

    def observed_rock_poses(self, poses: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
        """Archive moved stones still visible after their physics was parked."""
        parked = {
            name: self._rock_memory[name][1]
            for _, names, _ in self.parked.values()
            for name in names
            if name in self._rock_memory
        }
        return parked | poses

    def _rock_tiles(self) -> dict[str, dict[str, tuple[Rock, np.ndarray | None]]]:
        # A wheel can push a stone across a tile boundary. Once observed, its
        # current centre owns it, even when its original tile is no longer loaded.
        groups: dict[str, dict[str, tuple[Rock, np.ndarray | None]]] = {
            tile.name: {
                f"loose_{r.seed}": (r, None)
                for r in tile.rocks
                if r.diameter < FIXED_DIAMETER and f"loose_{r.seed}" not in self._rock_memory
            }
            for tile in self.window.tiles.values()
        }
        assert self.window.bounds is not None
        left, bottom, right, top = self.window.bounds
        for name, (rock, pose) in self._rock_memory.items():
            x, y = pose[:2, 3]
            if not (left <= x < right and bottom <= y < top):
                continue
            for tile in self.window.tiles.values():
                x0, y0, x1, y1 = tile.bounds
                if x0 <= x < x1 and y0 <= y < y1:
                    if rock.diameter >= tile.level.step * 0.8:
                        groups[tile.name][name] = rock, pose
                    break
        return groups

    def _update_rocks(
        self, x: float, y: float, new: dict[str, ET.Element], removed: list[str], export: bool
    ) -> None:
        # Resolve ownership by seed across the entire new window *before*
        # issuing removals. A seam or LOD change must not reset a moving body.
        self._rock_center = np.array([x, y])
        self._revision += 1
        active, parked = {}, {}
        groups = self._rock_tiles()
        for tile in self.window.tiles.values():
            sleeping = {}
            for name, (rock, pose) in groups[tile.name].items():
                old = self.loose_rocks.get(name)
                xy = (rock.x, rock.y) if pose is None else pose[:2, 3]
                distance = np.hypot(*(self._rock_center - xy))
                if self.cfg.stream_rocks and distance > (8 if old else 6):
                    sleeping[name] = rock, pose
                    continue
                if old is not None:
                    active[name] = old
                    continue
                body = LooseRock.on_surface(rock, tile, self.window, pose)
                active[name] = body
                if export:
                    new[name] = loose_model(name, body, self.cfg.out)

            if not sleeping:
                continue
            # The live bridge activates stones ahead of the wheels. Rebatch
            # only changed tiles and use distinct names for atomic replacement.
            previous = self.parked.get(tile.name)
            if previous and previous[1] == sleeping.keys():
                parked[tile.name] = previous
                continue
            parts = []
            for rock, pose in sleeping.values():
                body = LooseRock.on_surface(rock, tile, self.window, pose)
                parts.append(placed_mesh(body.mesh, body.pose))
            key = f"parked_{tile.name}_{self._revision}"
            mesh = merge_rocks(parts)
            parked[tile.name] = (key, set(sleeping), mesh)
            if export:
                new[key] = terrain_model(key, [("rock", mesh)], self.cfg.out, self.cfg.soil)

        removed.extend(self.loose_rocks.keys() - active.keys())
        for tile, (key, _, _) in self.parked.items():
            if tile not in parked or parked[tile][0] != key:
                removed.append(key)
        self.loose_rocks, self.parked = active, parked

    def update(self, x: float, y: float, export: bool = True) -> tuple[list[ET.Element], list[str]]:
        """One generation step. Export returns XML elements ready for UserCommands."""
        if not self.needs_update(x, y):
            return [], []
        rolling = self._rolling(x, y)
        old = self.window.bounds
        added, removed = self.window.update(x, y)
        new = {}
        if export:
            for tile in added:
                new[tile.name] = terrain_model(
                    tile.name,
                    [("regolith", tile.mesh()), ("rock", tile.fixed_mesh)],
                    self.cfg.out,
                    self.cfg.soil,
                )
                if self.tracks:
                    link = new[tile.name].findall("link")[0]
                    link.remove(link.findall("visual[@name='regolith']")[0])
        if self.tracks:
            surfaces, expired = self.tracks.sync(self.window.tiles)
            removed.extend(expired)
            if export:
                for key, (meshes, original) in surfaces.items():
                    new[key] = _surface_model(key, meshes, original, self.cfg.out)
        if rolling:
            self._update_rocks(x, y, new, removed, export)
        if self.window.bounds != old or self.far_name is None:
            self.far = backdrop(self.window, self.cfg.radius_km * 1000, self.cfg.quality == "fast")
            if self.far_name:
                removed.append(self.far_name)
            assert self.window.bounds is not None
            self.far_name = "horizon_%d_%d" % self.window.bounds[:2]
            if export:
                new[self.far_name] = terrain_model(
                    self.far_name, [("regolith", self.far)], self.cfg.out, self.cfg.soil, True
                )
        if added and export and self.cfg.soil != "rigid":
            self.write_contact_grid(x, y)
        for name in removed:
            self.models.pop(name, None)
        self.models.update(new)
        return list(new.values()), removed

    def write_contact_grid(self, x: float, y: float) -> None:
        # Extend beyond the inner tile refresh boundary on all sides.
        """Atomically replace the local elevation grid used for wheel contact."""
        dx = {"fast": 0.08, "standard": 0.04, "fine": 0.025}[self.cfg.quality]
        r = 12 if self.cfg.quality == "fine" else 20
        axis = np.arange(-r, r + 0.5 * dx, dx)
        cx, cy = (round(q / dx) * dx for q in (x, y))
        z = self.terrain.height(axis[None, :] + cx, axis[:, None] + cy)
        if not np.isfinite(z).all():
            raise ValueError("soil contact grid outside the DEM")
        tmp = self.cfg.out / "soil.tmp"
        with tmp.open("wb") as f:
            f.write(f"{len(axis)} {len(axis)} {cx - r} {cy - r} {dx}\n".encode())
            np.asarray(z, dtype="<f4").tofile(f)
        tmp.replace(self.cfg.out / "soil.bin")

    @cached_property
    def solar_ridge(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """A single DEM ray also works in offline surveys without a world export."""
        return self.dem.horizon(self.sun.azimuth_deg, self.cfg.radius_km * 1000)

    @cached_property
    def visibility(self) -> float:
        """Return the fraction of the solar disc visible above the DEM horizon."""
        elev, _, _ = self.solar_ridge
        return float(solar_visibility(self.sun.elevation_deg, elev[0]))

    def metadata(self) -> dict[str, Any]:
        """Report site, solar geometry, terrain coverage and rover settings."""
        c = self.cfg
        radius = c.radius_km * 1000
        az = np.arange(0.0, 360.0, 0.5)
        h, d, complete = self.dem.horizon(az, radius)
        np.savetxt(
            c.out / "horizon.csv",
            np.c_[az, h, d, complete],
            delimiter=",",
            fmt="%.7g",
            header="azimuth_deg,elevation_deg,ridge_range_m,full_distance_covered",
            comments="",
        )
        elev, dist, covered = self.solar_ridge
        info = dict(
            config=vars(c),
            tracked_model=self.tracked_model,
            spawn_z_m=None if c.world_only else self.spawn_z,
            dem_product=self.dem.product,
            dem_sources=self.dem.sources,
            dem_interpolation="cubic_bspline",
            site=self.dem.site,
            datum_m=self.dem.datum,
            ridge_deg=elev[0],
            ridge_range_m=dist[0],
            sun_disc_fraction=self.visibility,
            sun_coverage=bool(covered[0]),
            horizon_coverage=float(complete.mean()),
            sun={**vars(self.sun), "direction": self.sun.direction.tolist()},
            tiles=len(self.window.tiles),
        )
        (c.out / "scene.json").write_text(json.dumps(info, default=str, indent=2) + "\n")
        return info

    def build(self, *, benchmark_rtf: float | None = None) -> Path:
        """Export the initial terrain, robot and lighting as a Gazebo world."""
        c = self.cfg
        write_materials(c.out, c.seed)
        (c.out / "lunar.mtl").write_text("newmtl ground\nKd 1 1 1\nKs 0 0 0\n")
        self.update(0, 0)
        self.metadata()
        root = ET.Element("sdf", version="1.12")
        world = ET.SubElement(root, "world", name="lunar")
        tag(world, "gravity", "0 0 -1.62")
        physics = ET.SubElement(world, "physics", name="lunar", type="ignored")
        tag(physics, "max_step_size", 0.001)
        tag(physics, "real_time_factor", 1.0 if benchmark_rtf is None else benchmark_rtf)
        if benchmark_rtf is not None:
            ET.SubElement(
                world, "plugin", filename="libLunarSoil.so", name="lunar::BenchmarkSystem"
            )
        scene = ET.SubElement(world, "scene")
        tag(scene, "ambient", "0 0 0 1")
        tag(scene, "background", "0 0 0 1")
        tag(scene, "shadows", "true")
        tag(scene, "grid", "false")
        systems = [
            ("physics", "Physics"),
            ("user-commands", "UserCommands"),
            ("scene-broadcaster", "SceneBroadcaster"),
        ]
        if c.sensors:
            systems.append(("sensors", "Sensors"))
            if c.world_only or (
                self.robot and self.robot.root.find("gazebo/sensor[@type='imu']") is not None
            ):
                systems.append(("imu", "Imu"))
        for fname, cls in systems:
            plugin = ET.SubElement(
                world, "plugin", filename=f"gz-sim-{fname}-system", name=f"gz::sim::systems::{cls}"
            )
            if cls == "Sensors":
                tag(plugin, "render_engine", "ogre2")
        sun = ET.SubElement(world, "light", type="directional", name="sun")
        tag(sun, "visualize", "false")  # Hide the light icon at the rover origin.
        tag(sun, "cast_shadows", "true")
        tag(sun, "direction", " ".join(map(str, -self.sun.direction)))
        tag(sun, "diffuse", "1 1 1 1")
        tag(sun, "specular", "1 1 1 1")
        tag(sun, "intensity", SUN_INTENSITY * self.visibility)
        world.extend(self.models.values())
        if not c.world_only:
            if self.robot:
                path = self.robot.write(c.out)
            else:
                assert self.rover is not None
                path = self.rover.write(
                    c.out,
                    c.soil,
                    c.speed,
                    c.cameras,
                    c.width,
                    c.sensors,
                    c.pitch,
                    lamp_power=c.headlight_intensity if c.headlights else 0,
                )
            robot = ET.SubElement(world, "include")
            tag(robot, "uri", path.as_uri())
            tag(robot, "name", self.tracked_model)
            tag(robot, "pose", f"0 0 {self.spawn_z} 0 0 {np.radians(c.yaw)}")
        ET.indent(root)
        file = c.out / "lunar.sdf"
        ET.ElementTree(root).write(file, encoding="utf-8", xml_declaration=True)
        return file
