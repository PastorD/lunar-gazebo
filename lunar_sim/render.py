"""Embree terrain sensors sharing the Gazebo meshes, sun, extrinsics and simulation poses."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from functools import lru_cache
from time import perf_counter
from types import SimpleNamespace
from typing import TYPE_CHECKING, Protocol, TypedDict

import numpy as np
from embreex.mesh_construction import TriangleMesh
from embreex.rtcore_scene import EmbreeScene
from numpy.typing import NDArray
from PIL import Image

from .lights import beam, world_lamps
from .materials import _srgb, texture_arrays
from .photometry import shade
from .rover import transform
from .sun import SOLAR_RADIUS_DEG
from .terrain import Mesh, merge_rocks, placed_mesh

if TYPE_CHECKING:
    from .gpu import GPUPhotometry
    from .timing import DriveWindow
    from .world import Scene


class ScanGrid(TypedDict):
    """Beam counts and elevation limits for a rectangular lidar scan."""

    columns: int
    channels: int
    vertical_min_deg: float
    vertical_max_deg: float


class _Shader(Protocol):
    def __call__(
        self,
        normals: np.ndarray,
        sun: np.ndarray,
        view: np.ndarray,
        model: str,
        /,
        *,
        relative_albedo: np.ndarray,
    ) -> np.ndarray:
        """Evaluate the selected reflectance model on a batch of illuminated hits."""
        ...


Lamp = tuple[np.ndarray, np.ndarray, float]
FloatImage = NDArray[np.float32]


def unit(v: np.ndarray) -> np.ndarray:
    """Normalize the final vector axis while leaving zero vectors unchanged."""
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1.0e-20)


def camera_rays(
    width: int, fov: float, offset: tuple[float, float] = (0.0, 0.0), *, height: int | None = None
) -> np.ndarray:
    """Return unit camera rays in the forward, left, up frame for one subpixel offset."""
    if height is None:
        height = round(width * 9 / 16)
    y, x = np.mgrid[:height, :width]
    f = width * 0.5 / np.tan(0.5 * fov)
    return unit(
        np.dstack(
            (
                np.full_like(x, f, dtype=float),
                width / 2 - x - 0.5 - offset[0],
                height / 2 - y - 0.5 - offset[1],
            )
        )
    )


def scan_rays(p: ScanGrid) -> np.ndarray:
    """Return a channel-by-column grid of unit directions in the lidar frame."""
    az = 2 * np.pi * np.arange(p["columns"]) / p["columns"]
    el = np.radians(np.linspace(p["vertical_min_deg"], p["vertical_max_deg"], p["channels"]))[
        :, None
    ]
    return np.stack(
        np.broadcast_arrays(np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)), axis=-1
    )


def display(values: np.ndarray, gain: float = 8.0) -> NDArray[np.uint8]:
    """Fixed exposure followed by a soft shoulder and sRGB encoding."""
    x = np.maximum(0, values) * gain
    return np.rint(255 * _srgb(x / (1 + x))).astype("uint8")


@lru_cache(maxsize=4)
def _maps(seed: int, kind: str) -> list[np.ndarray]:
    color, normals, _ = texture_arrays(kind, seed)
    data = np.dstack((color.mean(axis=2) / 0.146, normals)).astype("f")
    levels = [data]
    while len(data) > 1:
        n = len(data) // 2
        data = data.reshape(n, 2, n, 2, 4).mean(axis=(1, 3))
        levels.append(data)
    return levels


def _texture(seed: int, kind: str, uv: np.ndarray, meters_per_pixel: np.ndarray) -> np.ndarray:
    levels = _maps(seed, kind)
    # Approximate pixel footprint. Trilinear spatial filtering limits sparkle at low sun.
    scale = 256 if kind == "regolith" else 1024
    level = np.clip(np.log2(np.maximum(1, meters_per_pixel * scale)), 0, len(levels) - 1)
    result = np.zeros((len(level), 4))
    for k, tex in enumerate(levels):
        use = np.abs(k - level) < 1
        if not np.any(use):
            continue
        uv_tex = uv[use] * [len(tex), -len(tex)] - 0.5
        a, b = np.floor(uv_tex).astype("i").T
        u, v = (uv_tex - np.floor(uv_tex)).T[..., None]
        n = len(tex)
        c0 = (1 - u) * tex[b % n, a % n] + u * tex[b % n, (a + 1) % n]
        c1 = (1 - u) * tex[(b + 1) % n, a % n] + u * tex[(b + 1) % n, (a + 1) % n]
        result[use] += ((1 - v) * c0 + v * c1) * (1 - np.abs(k - level[use, None]))
    return result


def _query(
    scene: EmbreeScene, origins: np.ndarray, directions: np.ndarray
) -> dict[str, np.ndarray]:
    return scene.run(
        np.ascontiguousarray(origins, dtype="f"),
        np.ascontiguousarray(directions, dtype="f"),
        output=1,
    )


def _blocked(
    scene: EmbreeScene, origins: np.ndarray, source: np.ndarray, *, finite: bool = False
) -> np.ndarray:
    """Trace to a lamp position or along a solar direction."""
    if finite:
        # With unnormalized directions the emitter is at t=1 for every ray.
        # Stop just short of it so geometry behind the lamp casts no shadow.
        directions = source - origins
        limits = np.full(len(origins), np.nextafter(np.float32(1), np.float32(0)), dtype="f")
    else:
        directions = np.broadcast_to(source, origins.shape)
        limits = None
    return (
        scene.run(
            np.ascontiguousarray(origins, dtype="f"),
            np.ascontiguousarray(directions, dtype="f"),
            dists=limits,
            query="OCCLUDED",
        )
        >= 0
    )


def _shadow_origins(
    mesh: Mesh, tri: np.ndarray, weights: np.ndarray, face: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Start on the same float32 triangles that Embree actually intersected.

    Reconstruct locally instead of adding a long, rounded camera range to
    the lens position. Bound the offset by the projected coordinate precision.
    A fixed 0.2 mm lift can jump over a neighbouring chip on a small stone.
    """
    a, b, c = mesh.vertices[tri].astype("f").astype(float).transpose(1, 0, 2)
    ab, ac = b - a, c - a
    point = a + weights[:, 1:2] * ab + weights[:, 2:3] * ac
    scale = np.abs(point) + np.maximum(np.abs(ab), np.abs(ac))
    error = 4 * np.finfo("f").eps * np.sum(scale * np.abs(face), axis=1, keepdims=True)
    return point, point + face * np.maximum(1e-6, error)


class RaySensors:
    """Separate terrain and moving-stone acceleration structures per exposure."""

    def __init__(self, scene: Scene | SimpleNamespace, timing: DriveWindow | None = None) -> None:
        self.timing = timing
        self.gpu: GPUPhotometry | None = None
        self.scene = scene
        self.rover = scene.rover
        # A normal offset prevents self-intersection but also moves the
        # shadow boundary. Query terrain from the unshifted rock hit.
        self.ground = EmbreeScene()
        self.fixed = EmbreeScene()
        self.ground_ids: list[int] = []
        self.fixed_ids: list[int] = []
        self.geometry: list[tuple[str, Mesh, TriangleMesh]] = []
        self.sun = scene.sun.direction
        self.default_base = transform([0, 0, scene.spawn_z], [0, 0, np.radians(scene.cfg.yaw)])
        tracks = getattr(scene, "tracks", None)
        for tile in scene.window.tiles.values():
            for ground in tracks.meshes(tile) if tracks else (tile.mesh(),):
                self.add("regolith", ground)
            self.add("rock", tile.fixed_mesh if hasattr(scene, "loose_rocks") else tile.rock_mesh())
        for _, _, mesh in getattr(scene, "parked", {}).values():
            self.add("rock", mesh)
        # Work on an immutable snapshot of the active set. The bridge can be
        # unloading the next tile while this worker still traces an exposure.
        self.rocks: dict[str, tuple[Mesh, np.ndarray]] = {
            name: (body.mesh, body.pose.copy())
            for name, body in getattr(scene, "loose_rocks", {}).items()
        }
        self.moving: EmbreeScene | None = None
        self.update_rocks({})
        self.add("distant", scene.far)
        if not self.geometry:
            raise ValueError("call scene.update before constructing ray sensors")

    def update_rocks(self, poses: Mapping[str, np.ndarray]) -> None:
        """Refit the small moving set without rebuilding the lunar horizon."""
        dirty = self.moving is None
        for name, pose in poses.items():
            if name in self.rocks and not np.array_equal(self.rocks[name][1], pose):
                self.rocks[name] = self.rocks[name][0], pose.copy()
                dirty = True
        if not self.rocks or not dirty:
            return
        mesh = merge_rocks(placed_mesh(m, pose) for m, pose in self.rocks.values())
        self.moving = EmbreeScene()
        self.moving_mesh = mesh
        # Keep the Embree geometry handle alive for the lifetime of this scene.
        self.moving_primitive = TriangleMesh(
            self.moving,
            np.ascontiguousarray(mesh.vertices, dtype="f"),
            np.ascontiguousarray(mesh.faces, dtype="i"),
        )

    def _query(self, origins: np.ndarray, directions: np.ndarray) -> dict[str, np.ndarray]:
        # Geometry IDs are local to each acceleration structure. Merge the
        # closest hits in the same order used by the material lookup below.
        hit = _query(self.ground, origins, directions)
        hit["geomID"] = np.asarray(self.ground_ids + [-1], dtype="i")[hit["geomID"]]
        for scene, ids in ((self.fixed, self.fixed_ids), (self.moving, [len(self.geometry)])):
            if scene is None or not ids:
                continue
            rock = _query(scene, origins, directions)
            nearer = (rock["geomID"] >= 0) & ((hit["geomID"] < 0) | (rock["tfar"] < hit["tfar"]))
            if not nearer.any():
                continue
            for key, values in hit.items():
                values[nearer] = rock[key][nearer]
            hit["geomID"][nearer] = np.asarray(ids, dtype="i")[rock["geomID"][nearer]]
        return hit

    def close(self) -> None:
        """Release any compute context on the thread that rendered the images."""
        if self.gpu is not None:
            self.gpu.close()
            self.gpu = None

    def _shader(self) -> _Shader:
        backend = getattr(self.scene.cfg, "backend", "cpu")
        if backend == "cpu":
            return shade
        if self.gpu is None:
            from .gpu import GPUPhotometry

            self.gpu = GPUPhotometry(require_hardware=backend == "gpu")
            print(f"Photometry device {self.gpu.renderer}", flush=True)
            (self.scene.cfg.out / "renderer.txt").write_text(self.gpu.renderer + "\n")
        return self.gpu.shade

    def add(self, kind: str, mesh: Mesh) -> None:
        """Register a nonempty mesh and retain its geometry handle for tracing."""
        if len(mesh.faces):
            scene, ids = (
                (self.fixed, self.fixed_ids) if kind == "rock" else (self.ground, self.ground_ids)
            )
            primitive = TriangleMesh(
                scene,
                np.ascontiguousarray(mesh.vertices, dtype="f"),
                np.ascontiguousarray(mesh.faces, dtype="i"),
            )
            ids.append(len(self.geometry))
            self.geometry.append((kind, mesh, primitive))

    def pose(
        self, name: str, head: np.ndarray | None = None, *, base: np.ndarray | None = None
    ) -> np.ndarray:
        """Return the world transform of a rover sensor for the given chassis and mast poses."""
        if self.rover is None:
            raise ValueError("A built-in rover is required to resolve the sensor pose")
        if base is None:
            base = self.default_base
        if self.rover.sensor_parent(name) == "base_link":
            return base @ self.rover.sensor_offset(name)
        if head is None:
            head = (
                base
                @ self.rover.frames["head_pitch_link"]
                @ transform([0, 0, 0], [0, np.radians(self.scene.cfg.pitch), 0])
            )
        return head @ self.rover.sensor_in_head(name)

    def scan(self, head: np.ndarray | None = None) -> tuple[FloatImage, FloatImage]:
        """Return masked lidar ranges and sensor-frame XYZ points in metres."""
        if self.rover is None:
            raise ValueError("A built-in rover is required for the OS1 scan")
        cfg = self.rover.profile
        mask = self.rover.aperture()
        rays = scan_rays(cfg)
        pose = self.pose("os1_rev8", head)
        directions = rays[mask] @ pose[:3, :3].T
        origins = np.broadcast_to(pose[:3, 3], directions.shape)
        # Lidar only needs the nearest distance. Pass the current upper bound to
        # each Embree layer instead of materializing normals and triangle IDs.
        origins = np.ascontiguousarray(origins, dtype="f")
        directions = np.ascontiguousarray(directions, dtype="f")
        r = self.ground.run(origins, directions, dists=None, query="DISTANCE")
        for layer in (self.fixed if self.fixed_ids else None, self.moving):
            if layer is not None:
                r = layer.run(origins, directions, dists=r, query="DISTANCE")
        r[(r < cfg["min_range_m"]) | (r > cfg["max_range_m"])] = np.nan
        ranges = np.full(mask.shape, np.nan, "f")
        ranges[mask] = r
        return ranges, (ranges[..., None] * rays).astype("f")

    def _footprints(
        self, indices: np.ndarray, points: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
        """Project rock hits vertically onto bare terrain for ground-shadow mode.

        Neither the downward probe nor its light ray may hit the rock itself.
        The terrain includes the current ruts and the distant horizon.
        """
        if not self.ground_ids:
            return None
        down = np.broadcast_to([0.0, 0.0, -1.0], points.shape)
        hits = _query(self.ground, points, down)
        valid = hits["geomID"] >= 0
        if not valid.any():
            return None
        ids = hits["geomID"][valid]
        normals = unit(hits["Ng"][valid])
        starts = np.empty((len(ids), 3))
        for idx in np.unique(ids):
            use = ids == idx
            _, mesh, _ = self.geometry[self.ground_ids[idx]]
            tri = mesh.faces[hits["primID"][valid][use]]
            u, v = hits["u"][valid][use], hits["v"][valid][use]
            _, starts[use] = _shadow_origins(mesh, tri, np.c_[1 - u - v, u, v], normals[use])
        return indices[valid], starts, normals

    def _visible(
        self,
        front: np.ndarray,
        terrain_starts: np.ndarray,
        offsets: np.ndarray,
        source: np.ndarray,
        *,
        finite: bool = False,
    ) -> np.ndarray:
        """Return the indices with a clear path to this light source."""
        lit = np.flatnonzero(front)
        if lit.size:
            lit = lit[~_blocked(self.ground, terrain_starts[lit], source, finite=finite)]
        if self.fixed_ids and lit.size:
            lit = lit[~_blocked(self.fixed, offsets[lit], source, finite=finite)]
        if self.moving is not None and lit.size:
            lit = lit[~_blocked(self.moving, offsets[lit], source, finite=finite)]
        return lit

    def _samples(
        self,
        origin: np.ndarray,
        rays: np.ndarray,
        width: int,
        models: Sequence[str],
        disc_samples: int,
        lamps: Sequence[Lamp] = (),
    ) -> tuple[np.ndarray, np.ndarray, dict[str, np.ndarray]]:
        evaluate = self._shader()
        start = perf_counter() if self.timing else 0.0
        hit = self._query(np.broadcast_to(origin, rays.shape), rays)
        if self.timing:
            start = self.timing.lap("photo.primary", start)
        good = hit["geomID"] >= 0
        distance = np.where(good, hit["tfar"], np.nan)
        face = unit(hit["Ng"][good])
        normals = face.astype(float)
        albedo = np.ones(len(face))
        offsets = np.empty_like(normals)
        terrain_starts = np.empty_like(normals)
        points = np.empty_like(normals) if lamps else None
        rocks = np.zeros(len(face), dtype=bool)
        ids = hit["geomID"][good]
        prim, bary_u, bary_v = (hit[key][good] for key in ("primID", "u", "v"))
        footprint = distance[good] * 1.4 / width
        # Group by mesh. Compute barycentric UVs in the source triangle, including seam splits.
        for idx in np.unique(ids):
            if idx == len(self.geometry):
                kind, m = "rock", self.moving_mesh
            else:
                kind, m, _ = self.geometry[idx]
            use = np.flatnonzero(ids == idx)
            tri = m.faces[prim[use]]
            u, v = bary_u[use], bary_v[use]
            weights = np.c_[1 - u - v, u, v]
            point, lifted = _shadow_origins(m, tri, weights, face[use])
            if points is not None:
                points[use] = point
            offsets[use] = lifted
            terrain_starts[use] = point if kind == "rock" else lifted
            if kind == "rock":
                rocks[use] = True
            n = unit(np.einsum("ij,ijk->ik", weights, m.normals[tri]))
            if kind == "distant":
                normals[use] = n
                continue
            uv = np.einsum("ij,ijk->ik", weights, m.uv[tri])
            maps = _texture(self.scene.cfg.seed, kind, uv, footprint[use])
            albedo[use] = maps[:, 0] * m.albedo_scale
            if kind == "regolith":
                tangent = np.broadcast_to([1.0, 0.0, 0.0], n.shape)
                sign = 1.0
            else:
                p0, p1, p2 = m.vertices[tri].transpose(1, 0, 2)
                q0, q1, q2 = m.uv[tri].transpose(1, 0, 2)
                d1, d2 = q1 - q0, q2 - q0
                sign = np.where(d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0] < 0, -1.0, 1.0)[:, None]
                tangent = sign * ((p1 - p0) * d2[:, 1:2] - (p2 - p0) * d1[:, 1:2])
            side = unit(np.cross(n, tangent))
            tangent = np.cross(side, n)
            normals[use] = unit(
                maps[:, 1:2] * tangent + sign * maps[:, 2:3] * side + maps[:, 3:4] * n
            )
        if self.timing:
            start = self.timing.lap("photo.materials", start)
        # One center ray or a uniform-area, deterministic golden-angle solar disk.
        # Terrain shadows are resolved independently at every surface intersection.
        radiance = {m: np.zeros(len(face)) for m in models}
        # Beyond the finite DEM edge there is no geometry to stop a ray.
        # A peak can still see the Sun below horizontal if its horizon dips.
        radius = np.radians(SOLAR_RADIUS_DEG)
        night = self.sun[2] <= -np.sin(radius) and not getattr(self.scene, "visibility", 0)
        samples = 0 if night else disc_samples
        footprints = None
        if samples and getattr(self.scene.cfg, "rock_shadows", "facet") == "ground" and rocks.any():
            footprints = self._footprints(np.flatnonzero(rocks), terrain_starts[rocks])
        b = unit(np.cross(self.sun, [0.0, 0.0, 1.0]))
        for i in range(samples):
            r = 0.0 if disc_samples == 1 else radius * np.sqrt((i + 0.5) / disc_samples)
            a = i * 2.399963229728653
            light = unit(self.sun + r * (b * np.cos(a) + np.cross(b, self.sun) * np.sin(a)))
            front = (face @ light) > 0
            if footprints is not None:
                indices, ground, up = footprints
                # A sample must clear both the terrain horizon at the rock's
                # footprint and the full scene at the actual visible facet.
                exposed = (up @ light) > 0
                if exposed.any():
                    exposed[exposed] = ~_blocked(self.ground, ground[exposed], light)
                front[indices] &= exposed
            lit = self._visible(front, terrain_starts, offsets, light)
            if self.timing:
                start = self.timing.lap("photo.shadows", start)
            if lit.size:
                view = -rays[good][lit]
                for model in models:
                    radiance[model][lit] += (
                        evaluate(normals[lit], light, view, model, relative_albedo=albedo[lit])
                        / disc_samples
                    )
                if self.timing:
                    start = self.timing.lap("photo.shading", start)
        # Lamps add incident irradiance in units of direct solar irradiance.
        # Each hit has its own phase and incidence angles even for a single lamp.
        for position, axis, intensity in lamps:
            assert points is not None
            delta = position - points
            lengths = np.linalg.norm(delta, axis=1)
            light = delta / np.maximum(lengths[:, None], 1e-20)
            power = beam(lengths, -(light @ axis), intensity)
            front = (power > 0) & (np.einsum("ij,ij->i", face, light) > 0)
            lit = self._visible(front, terrain_starts, offsets, position, finite=True)
            if self.timing:
                start = self.timing.lap("photo.shadows", start)
            if lit.size:
                view = -rays[good][lit]
                for model in models:
                    radiance[model][lit] += power[lit] * evaluate(
                        normals[lit], light[lit], view, model, relative_albedo=albedo[lit]
                    )
                if self.timing:
                    start = self.timing.lap("photo.shading", start)
        return good, distance, radiance

    def camera(
        self,
        name: str,
        head: np.ndarray | None = None,
        *,
        base: np.ndarray | None = None,
        world_pose: np.ndarray | None = None,
        models: Sequence[str] | None = None,
        disc_samples: int | None = None,
    ) -> tuple[dict[str, FloatImage], FloatImage]:
        """Render linear radiance factors by model and the centre-ray slant range in metres."""
        if disc_samples is None:
            disc_samples = self.scene.cfg.disc_samples
        if disc_samples < 1:
            raise ValueError("provide at least one disk sample")
        cfg = self.scene.cfg
        models = models or (cfg.model,)
        lamps: tuple[Lamp, ...] = ()
        if self.rover is None:
            camera = self.scene.cameras[name]
            if world_pose is None:
                raise ValueError(f"Supply world_pose for custom camera {name}")
            pose = world_pose
            width, height, fov = camera.width, camera.height, camera.fov
        else:
            pose = self.pose(name, head, base=base) if world_pose is None else world_pose
            if cfg.headlights:
                lamps = world_lamps(
                    self.default_base if base is None else base, cfg.headlight_intensity
                )
            fov = float(self.rover.sensors[name].findtext("camera/horizontal_fov", ""))
            width, height = cfg.width, None
        grid = camera_rays(width, fov, height=height)
        primary = grid.reshape(-1, 3) @ pose[:3, :3].T
        frames = {m: np.zeros(len(primary), "f") for m in models}
        ranges = np.full(len(primary), np.nan, "f")
        aa = cfg.aa
        # Depth always measures the centre ray. Average linear I/F before encoding.
        if aa % 2 == 0:
            hit = self._query(np.broadcast_to(pose[:3, 3], primary.shape), primary)
            valid = hit["geomID"] >= 0
            ranges[valid] = hit["tfar"][valid]
        for row, col in np.ndindex(aa, aa):
            offset = ((col + 0.5) / aa - 0.5, (row + 0.5) / aa - 0.5)
            center = offset == (0.0, 0.0)
            rays = (
                primary
                if center
                else camera_rays(width, fov, offset, height=height).reshape(-1, 3) @ pose[:3, :3].T
            )
            for a in range(0, len(rays), 131072):
                sl = slice(a, a + 131072)
                valid, d, values = self._samples(
                    pose[:3, 3], rays[sl], width, models, disc_samples, lamps
                )
                if center:
                    ranges[sl] = d
                for m in models:
                    frames[m][sl][valid] += values[m] / (aa * aa)
        shape = grid.shape[:2]
        return {k: v.reshape(shape) for k, v in frames.items()}, ranges.reshape(shape)


def snapshot(
    scene: Scene, models: Sequence[str] | None = None, disc_samples: int | None = None
) -> int:
    """Save rover lidar and camera snapshots and return the number of valid beams."""
    sensors = RaySensors(scene)
    try:
        return _snapshot(scene, sensors, models, disc_samples)
    finally:
        sensors.close()


def _snapshot(
    scene: Scene, sensors: RaySensors, models: Sequence[str] | None, disc_samples: int | None
) -> int:
    out = scene.cfg.out
    ranges, xyz = sensors.scan()
    np.savez_compressed(
        out / "os1.npz",
        ranges_m=ranges,
        xyz_sensor_m=xyz,
        world_from_lidar=sensors.pose("os1_rev8"),
    )
    for name in scene.cfg.cameras:
        frames, dist = sensors.camera(name, models=models, disc_samples=disc_samples)
        np.savez_compressed(
            out / f"{name}.npz",
            range_m=dist,
            world_from_camera=sensors.pose(name),
            world_from_optical=sensors.pose(name)
            @ transform([0, 0, 0], [-np.pi / 2, 0, -np.pi / 2]),
            # Model names cannot collide with NumPy's allow_pickle keyword.
            # Passing it explicitly adds a spurious array on NumPy 1.x.
            **frames,  # ty: ignore[invalid-argument-type]
        )
        for key, image in frames.items():
            Image.fromarray(display(image)).save(out / f"{name}_{key}.png")
    return int(np.isfinite(ranges).sum())
