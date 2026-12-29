"""Embree terrain sensors sharing the Gazebo meshes, sun, extrinsics and simulation poses."""

from functools import lru_cache

import numpy as np
from embreex.mesh_construction import TriangleMesh
from embreex.rtcore_scene import EmbreeScene
from PIL import Image

from .materials import _srgb, texture_arrays
from .photometry import shade
from .promise import transform


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1.0e-20)


def camera_rays(width, fov):
    height = round(width * 9 / 16)
    y, x = np.mgrid[:height, :width]
    f = width * 0.5 / np.tan(0.5 * fov)
    return unit(
        np.dstack((np.full_like(x, f, dtype=float), width / 2 - x - 0.5, height / 2 - y - 0.5))
    )


def scan_rays(p):
    az = 2 * np.pi * np.arange(p["columns"]) / p["columns"]
    el = np.radians(np.linspace(p["vertical_min_deg"], p["vertical_max_deg"], p["channels"]))[
        :, None
    ]
    return np.stack(
        np.broadcast_arrays(np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)), axis=-1
    )


def display(values, gain=8.0):
    """Fixed exposure followed by a soft shoulder and sRGB encoding."""
    x = np.maximum(0, values) * gain
    return np.rint(255 * _srgb(x / (1 + x))).astype("uint8")


@lru_cache(maxsize=4)
def _maps(seed, kind):
    color, normals, _ = texture_arrays(kind, seed)
    data = np.dstack((color.mean(axis=2) / 0.146, normals)).astype("f")
    levels = [data]
    while len(data) > 1:
        n = len(data) // 2
        data = data.reshape(n, 2, n, 2, 4).mean(axis=(1, 3))
        levels.append(data)
    return levels


def _texture(seed, kind, uv, meters_per_pixel):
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


def _query(scene, origins, directions):
    return scene.run(
        np.ascontiguousarray(origins, dtype="f"),
        np.ascontiguousarray(directions, dtype="f"),
        output=1,
    )


class RaySensors:
    """Static scene acceleration rebuilt when the Gazebo window changes."""

    def __init__(self, scene):
        self.scene = scene
        self.rover = scene.rover
        self.world = EmbreeScene()
        self.geometry = []
        self.sun = scene.sun.direction
        self.default_base = transform([0, 0, scene.spawn_z], [0, 0, np.radians(scene.cfg.yaw)])
        for tile in scene.window.tiles.values():
            self.add("regolith", tile.mesh())
            self.add("rock", tile.rock_mesh())
        self.add("distant", scene.far)
        if not self.geometry:
            raise ValueError("call scene.update before constructing ray sensors")

    def add(self, kind, mesh):
        if len(mesh.faces):
            primitive = TriangleMesh(
                self.world,
                np.ascontiguousarray(mesh.vertices, dtype="f"),
                np.ascontiguousarray(mesh.faces, dtype="i"),
            )
            self.geometry.append((kind, mesh, primitive))

    def pose(self, name, head=None):
        if head is None:
            head = self.default_base @ self.rover.frames["head_pitch_link"]
        return head @ self.rover.sensor_in_head(name)

    def scan(self, head=None):
        cfg = self.rover.profile
        mask = self.rover.aperture()
        rays = scan_rays(cfg)
        pose = self.pose("os1_rev8", head)
        directions = rays[mask] @ pose[:3, :3].T
        origins = np.broadcast_to(pose[:3, 3], directions.shape)
        hits = _query(self.world, origins, directions)
        r = hits["tfar"]
        r[(r < cfg["min_range_m"]) | (r > cfg["max_range_m"])] = np.nan
        ranges = np.full(mask.shape, np.nan, "f")
        ranges[mask] = r
        return ranges, (ranges[..., None] * rays).astype("f")

    def _samples(self, origin, rays, width, disc_samples):
        hit = _query(self.world, np.broadcast_to(origin, rays.shape), rays)
        good = hit["geomID"] >= 0
        distance = np.where(good, hit["tfar"], np.nan)
        points = origin + distance[good, None] * rays[good]
        face = unit(hit["Ng"][good])
        normals = face.astype(float)
        albedo = np.ones(len(points))
        ids = hit["geomID"][good]
        # Group by mesh. Compute barycentric UVs in the source triangle, including seam splits.
        for idx in np.unique(ids):
            kind, m, _ = self.geometry[idx]
            use = ids == idx
            tri = m.faces[hit["primID"][good][use]]
            u, v = hit["u"][good][use], hit["v"][good][use]
            weights = np.c_[1 - u - v, u, v]
            n = unit(np.einsum("ij,ijk->ik", weights, m.normals[tri]))
            if kind == "distant":
                normals[use] = n
                continue
            uv = np.einsum("ij,ijk->ik", weights, m.uv[tri])
            footprint = distance[good][use] * 1.4 / width
            maps = _texture(self.scene.cfg.seed, kind, uv, footprint)
            albedo[use] = maps[:, 0]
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
        # One center ray or a uniform-area, deterministic golden-angle solar disk.
        # Terrain shadows are resolved independently at every surface intersection.
        visible = np.zeros(len(points))
        offsets = points + face * np.maximum(2.0e-4, 2.0e-6 * distance[good, None])
        b = unit(np.cross(self.sun, [0.0, 0.0, 1.0]))
        for i in range(disc_samples):
            r = 0.0 if disc_samples == 1 else np.radians(0.2666) * np.sqrt((i + 0.5) / disc_samples)
            a = i * 2.399963229728653
            light = unit(self.sun + r * (b * np.cos(a) + np.cross(b, self.sun) * np.sin(a)))
            front = (face @ light) > 0
            if np.any(front):
                starts = offsets[front]
                shadow = _query(self.world, starts, np.broadcast_to(light, starts.shape))
                visible[front] += (shadow["geomID"] < 0) / disc_samples
        return good, distance, normals, albedo, visible

    def camera(self, name, head=None, *, models=None, disc_samples=1):
        if disc_samples < 1:
            raise ValueError("provide at least one disk sample")
        cfg = self.scene.cfg
        models = models or (cfg.model,)
        pose = self.pose(name, head)
        fov = float(self.rover.sensors[name].findtext("camera/horizontal_fov"))
        grid = camera_rays(cfg.width, fov)
        rays = grid.reshape(-1, 3) @ pose[:3, :3].T
        frames = {m: np.zeros(len(rays), "f") for m in models}
        ranges = np.full(len(rays), np.nan, "f")
        for a in range(0, len(rays), 131072):
            sl = slice(a, a + 131072)
            valid, d, n, albedo, vis = self._samples(pose[:3, 3], rays[sl], cfg.width, disc_samples)
            ranges[sl] = d
            for m in models:
                frames[m][sl][valid] = shade(
                    n, self.sun, -rays[sl][valid], m, relative_albedo=albedo, visibility=vis
                )
        shape = grid.shape[:2]
        return {k: v.reshape(shape) for k, v in frames.items()}, ranges.reshape(shape)


def snapshot(scene, models=None, disc_samples=1):
    sensors = RaySensors(scene)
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
            out / f"{name}.npz", range_m=dist, world_from_camera=sensors.pose(name), **frames
        )
        for key, image in frames.items():
            Image.fromarray(display(image)).save(out / f"{name}_{key}.png")
    return int(np.isfinite(ranges).sum())
