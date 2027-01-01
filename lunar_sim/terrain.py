"""Reproducible, spatially indexed lunar relief and Gazebo mesh tiles.

Coordinates are local east, north, up in metres. See docs/terrain.md for
sources, model validity and the distinction between synthetic and DEM data.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from functools import cached_property, lru_cache
from pathlib import Path
from typing import Callable

import numpy as np
from numpy.typing import ArrayLike

from . import obj_writer

Bounds = tuple[float, float, float, float]
Seam = tuple[int, int, int, int]
Candidate = tuple[float, float, float, int, int | None]
RockPart = tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]


def _generator(*keys: int) -> np.random.Generator:
    """Signed global cell indices, independent of visit order and hash salt."""
    return np.random.default_rng([int(k) % 2**64 for k in keys])


def _sizes(
    rng: np.random.Generator, lo: float, hi: float | np.ndarray, exponent: float, n: int
) -> np.ndarray:
    # Inverse of the truncated cumulative power law N(>d) = C d^-exponent.
    return (lo**-exponent + (hi**-exponent - lo**-exponent) * rng.random(n)) ** (-1 / exponent)


def lifetime_myr(diameter: float) -> float:
    """Log interpolation of Fassett et al. (2022), Table 1, Trask case."""
    diameter_m = [1, 1.41, 2, 2.83, 4, 5.66, 8, 10, 11.31, 16, 20, 22.63, 32, 40]
    lifetime = [
        3.1,
        6.5,
        14.5,
        31.6,
        46.9,
        69.6,
        103.3,
        133.3,
        157.9,
        224.7,
        275.9,
        311.4,
        453.0,
        588.2,
    ]
    # Submetre ages are model extrapolations, not measured dates.
    if diameter < 1:
        return 3.1 * diameter**2.1
    return float(np.exp(np.interp(np.log(diameter), np.log(diameter_m), np.log(lifetime))))


_RADII = np.linspace(0, 2.5, 101)


@lru_cache(maxsize=32)
def _diffuse(depth: float) -> np.ndarray:
    """Dimensionless radial profiles from fresh until the 0.04 d/D cutoff."""
    r = _RADII
    z = depth * (-0.8 * np.maximum(1 - r * r, 0.0) + 0.2 * np.exp(-(((r - 1) / 0.22) ** 2)))
    z[-1] = 0.0
    frames = [z]
    # Explicit radial heat equation, k*dt/dr² = 0.22. The pole uses the
    # limiting Laplacian 2*z''(0) with a reflected inner ghost point.
    inv2i = 0.5 / np.arange(1, len(r) - 1)
    while np.ptp(z) > 0.04:
        dz = np.diff(z)
        nxt = z.copy()
        nxt[0] += 0.22 * 4 * dz[0]
        nxt[1:-1] += 0.22 * (np.diff(dz) + (dz[1:] + dz[:-1]) * inv2i)
        frames.append(nxt)
        z = nxt
    return np.array(frames)


@dataclass(frozen=True)
class Crater:
    """A crater with a reproducible initial shape and degradation age."""

    x: float
    y: float
    diameter: float
    age_myr: float
    fresh_depth_ratio: float
    seed: int

    @cached_property
    def fraction(self) -> float:
        """Return age as a fraction of the crater lifetime, capped at one."""
        return min(1.0, self.age_myr / lifetime_myr(self.diameter))

    @cached_property
    def profile(self) -> np.ndarray:
        """Scale the diffused radial profile to the crater diameter in metres."""
        steps = _diffuse(round(self.fresh_depth_ratio, 2))
        return self.diameter * steps[round(self.fraction * (len(steps) - 1))]

    def elevation(self, distance: ArrayLike) -> np.ndarray | float:
        """Interpolate the height change at each distance from the centre."""
        return np.interp(2 * np.asarray(distance) / self.diameter, _RADII, self.profile, right=0.0)


@dataclass(frozen=True)
class Rock:
    """One clast with a stable seed and optional parent crater."""

    x: float
    y: float
    z: float  # underlying ground, before burial
    diameter: float
    seed: int
    source: int | None = None  # crater seed, or None for background


def _cells(box: Bounds, size: float = 8) -> Iterator[tuple[int, int]]:
    x0, y0, x1, y1 = box
    for i in range(math.floor(x0 / size), math.floor(x1 / size) + 1):
        for j in range(math.floor(y0 / size), math.floor(y1 / size) + 1):
            yield i, j


def _roughness(x: np.ndarray, y: np.ndarray, seed: int) -> np.ndarray:
    """Smooth global value noise with wavelengths from decimetres to metres."""

    def value(i: np.ndarray, j: np.ndarray) -> np.ndarray:
        """Compute reproducible noise at integer lattice points."""
        # Integer arithmetic wraps modulo 2^32, also at negative cell indices.
        v = (
            i.astype(np.uint32) * np.uint32(73856093)
            ^ j.astype(np.uint32) * np.uint32(19349663)
            ^ np.uint32(seed % 2**32)
        )
        v = (v ^ (v >> 16)) * np.uint32(0x7FEB352D)
        v = (v ^ (v >> 15)) * np.uint32(0x846CA68B)
        return (v ^ (v >> 16)) / 2**31 - 1.0

    result = np.zeros_like(x, dtype=float)
    for scale, amplitude in ((2.7, 0.031), (0.83, 0.013), (0.31, 0.006), (0.13, 0.003)):
        # Rotate the lattice so grid-aligned wheels don't follow lattice rows.
        u, v = (0.8 * x + 0.6 * y) / scale, (0.8 * y - 0.6 * x) / scale
        i, j = np.floor(u), np.floor(v)
        a, b = u - i, v - j
        a, b = a * a * (3 - 2 * a), b * b * (3 - 2 * b)
        result += amplitude * (
            (1 - b) * ((1 - a) * value(i, j) + a * value(i + 1, j))
            + b * ((1 - a) * value(i, j + 1) + a * value(i + 1, j + 1))
        )
    return result


class Terrain:
    """A fixed realization. DEM must accept broadcast arrays in local metres."""

    def __init__(
        self,
        dem: Callable[[np.ndarray, np.ndarray], np.ndarray | float],
        seed: int = 42,
        clear_radius: float = 0.0,
        min_crater: float = 0.50,
        max_crater: float = 12.0,
        crater_density: float = 1.0,
        rock_density: float = 1.0,
        roughness: float = 1.0,
    ) -> None:
        if not (0 < min_crater < max_crater <= 40):
            raise ValueError("require 0 < min_crater < max_crater <= 40 metres")
        if min(clear_radius, crater_density, rock_density, roughness) < 0:
            raise ValueError("terrain scale factors and clear_radius must be nonnegative")
        self.dem, self.seed, self.clear_radius = dem, int(seed), clear_radius
        self.min_crater, self.max_crater = min_crater, max_crater
        self.crater_density, self.rock_density = crater_density, rock_density
        self.roughness = roughness
        self.pad_z = (
            float(np.asarray(dem(np.zeros(1), np.zeros(1))).item()) if clear_radius else 0.0
        )

    def _craters(self, i: int, j: int) -> tuple[Crater, ...]:
        return self._crater_cell(
            self.seed, self.crater_density, self.min_crater, self.max_crater, i, j
        )

    # Key procedural caches by their inputs. Caching a bound terrain instance
    # keeps its entire DEM alive after the scene has been discarded.
    @staticmethod
    @lru_cache(maxsize=512)
    def _crater_cell(
        seed: int, density: float, lo: float, hi: float, i: int, j: int
    ) -> tuple[Crater, ...]:
        rng = _generator(seed, 1, i, j)
        n = rng.poisson(64 * density * 0.079433 * (lo**-2 - hi**-2))
        craters = []
        for d in _sizes(rng, lo, hi, 2, n):
            x, y = 8 * (rng.random(2) + (i, j))
            age = rng.random() * lifetime_myr(d)
            depth = np.clip(rng.normal(0.10 if d <= 10 else 0.11, 0.02), 0.06, 0.16)
            craters.append(
                Crater(
                    float(x),
                    float(y),
                    float(d),
                    float(age),
                    round(float(depth), 2),
                    int(rng.integers(2**62)),
                )
            )
        return tuple(craters)

    def craters(self, x0: float, y0: float, x1: float, y1: float) -> list[Crater]:
        """Centres in the half-open rectangle. Includes buried pad features."""
        return [
            c
            for cell in _cells((x0, y0, x1, y1))
            for c in self._craters(*cell)
            if x0 <= c.x < x1 and y0 <= c.y < y1
        ]

    def _nearby(self, x0: float, y0: float, x1: float, y1: float, reach: float) -> Iterator[Crater]:
        margin = self.max_crater * reach
        for cell in _cells((x0 - margin, y0 - margin, x1 + margin, y1 + margin)):
            for c in self._craters(*cell):
                r = c.diameter * reach
                if x0 - r <= c.x <= x1 + r and y0 - r <= c.y <= y1 + r:
                    yield c

    def height(self, x: ArrayLike, y: ArrayLike) -> np.ndarray:
        """Sample unmeshed regolith, excluding boulders and dynamic wheel ruts."""
        x, y = np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
        if not x.size:
            return np.empty_like(x)
        shape = x.shape
        z = np.broadcast_to(np.asarray(self.dem(x, y), dtype=float), shape).flatten()
        if not np.all(np.isfinite(z)):
            raise ValueError("DEM has nonfinite terrain samples, check coverage and no-data cells")
        x, y = x.ravel(), y.ravel()
        if self.roughness:
            z += self.roughness * _roughness(x, y, self.seed)
        if self.crater_density:
            # Search only the narrow x slice that can receive crater relief.
            order = np.argsort(x, kind="stable")
            sx = x[order]
            for c in self._nearby(sx[0], y.min(), sx[-1], y.max(), 1.25):
                span = 1.25 * c.diameter
                left, right = np.searchsorted(sx, [c.x - span, c.x + span])
                idx = order[left:right]
                idx = idx[np.abs(y[idx] - c.y) < span]
                if idx.size:
                    z[idx] += c.elevation(np.hypot(x[idx] - c.x, y[idx] - c.y))
        if self.clear_radius:
            t = np.clip(np.hypot(x, y) / self.clear_radius - 1, 0, 1)
            z = self.pad_z + (z - self.pad_z) * t * t * (3 - 2 * t)
        return z.reshape(shape)

    def _background(self, i: int, j: int) -> tuple[Candidate, ...]:
        return self._background_cell(self.seed, self.rock_density, i, j)

    @staticmethod
    @lru_cache(maxsize=512)
    def _background_cell(seed: int, density: float, i: int, j: int) -> tuple[Candidate, ...]:
        rng = _generator(seed, 2, i, j)
        lo, hi, exponent = 0.07, 2.0, 2.51
        n = int(rng.poisson(64 * density * 0.058 / 100 * (lo**-exponent - hi**-exponent)))
        xy: np.ndarray = 8 * (rng.random((n, 2)) + (i, j))
        return tuple(
            (float(x), float(y), float(d), int(k), None)
            for (x, y), d, k in zip(
                xy,
                _sizes(rng, lo, hi, exponent, n),
                rng.integers(2**62, size=n),
            )
        )

    @staticmethod
    @lru_cache(maxsize=2048)
    def _ejecta(seed: int, density: float, c: Crater) -> tuple[Candidate, ...]:
        # Extrapolation to small fragments. See docs/terrain.md.
        if c.diameter < 1.0:
            return ()
        rng = _generator(seed, 3, c.seed)
        n = rng.poisson(density * 0.9 * c.diameter**2 * (1 - c.fraction) ** 3)
        if not n:
            return ()
        # Per area density ~r^-3, after including the polar area Jacobian.
        r = 1 / (1 - 0.75 * rng.random(n))
        theta = 2 * np.pi * rng.random(n)
        limit = np.minimum(2.0, 0.17 * c.diameter * r**-0.6)
        sizes = _sizes(rng, 0.07, np.maximum(0.07, limit), 3.2, n)
        x = c.x + 0.5 * c.diameter * r * np.cos(theta)
        y = c.y + 0.5 * c.diameter * r * np.sin(theta)
        return tuple(
            (float(a), float(b), float(d), int(key), c.seed)
            for a, b, d, key in zip(x, y, sizes, rng.integers(2**62, size=n))
            if d > 0.07
        )

    def _rock_candidates(
        self, x0: float, y0: float, x1: float, y1: float, min_size: float
    ) -> list[Candidate]:
        # A larger rock can suppress a smaller one across a tile boundary.
        # All rock diameters <= 2 m. Include a halo to avoid order dependence.
        if not self.rock_density:
            return []
        box = x0 - 2, y0 - 2, x1 + 2, y1 + 2
        pieces = [r for cell in _cells(box) for r in self._background(*cell)]
        for crater in self._nearby(*box, reach=2):
            pieces.extend(self._ejecta(self.seed, self.rock_density, crater))
        bins = {}
        selected = []
        for rock in sorted(pieces, key=lambda a: (-a[2], a[3])):
            x, y, d, _, _ = rock
            if d < min_size or (
                self.clear_radius and math.hypot(x, y) < self.clear_radius + d * 0.6
            ):
                continue
            i, j = math.floor(x / 2), math.floor(y / 2)
            if x0 <= x < x1 and y0 <= y < y1:
                if not any(
                    (a - x) ** 2 + (b - y) ** 2 < 0.25 * (d + other) ** 2
                    for ii in range(i - 1, i + 2)
                    for jj in range(j - 1, j + 2)
                    for a, b, other in bins.get((ii, jj), ())
                ):
                    selected.append(rock)
            # Matérn type II thinning considers all higher-priority candidates.
            bins.setdefault((i, j), []).append((x, y, d))
        return selected

    def rocks(
        self, x0: float, y0: float, x1: float, y1: float, min_size: float = 0.07
    ) -> list[Rock]:
        """Place rocks on unmeshed terrain within the half-open rectangle."""
        candidates = self._rock_candidates(x0, y0, x1, y1, min_size)
        z = self.height([r[0] for r in candidates], [r[1] for r in candidates])
        return [
            Rock(x, y, float(h), d, k, source) for (x, y, d, k, source), h in zip(candidates, z)
        ]


@dataclass
class Mesh:
    """Indexed triangles, texture coordinates and optional shading constraints."""

    vertices: np.ndarray
    faces: np.ndarray
    uv: np.ndarray
    edge_normals: tuple[np.ndarray, np.ndarray] | None = None
    normal_groups: np.ndarray | None = None
    albedo_scale: float = 1.0

    @cached_property
    def normals(self) -> np.ndarray:
        """Compute vertex normals while respecting material seams and tile edges."""
        a, b, c = self.vertices[self.faces].transpose(1, 0, 2)
        areas = np.cross(b - a, c - a)
        n = len(self.vertices)
        # Vertices split for UV wrapping still share a geometric normal.
        ix = self.faces.ravel()
        if self.normal_groups is not None:
            ix = self.normal_groups[ix]
        normals = np.column_stack(
            [np.bincount(ix, weights=np.repeat(q, 3), minlength=n) for q in areas.T]
        )
        if self.normal_groups is not None:
            normals = normals[self.normal_groups]
        if self.edge_normals is not None:
            indices, slopes = self.edge_normals
            normals[indices] = slopes
        return normals / np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-14)

    def write_obj(self, path: Path) -> Path:
        """Write indexed OBJ geometry with explicit unit normals and UVs."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        if obj_writer.write_native(path, self):
            return path
        with path.open("w", encoding="ascii") as f:
            if (path.parent / "lunar.mtl").exists():
                f.write("mtllib lunar.mtl\nusemtl ground\n")
            f.write("o lunar_surface\n")
            f.writelines("v %.9f %.9f %.9f\n" % tuple(v) for v in self.vertices)
            f.writelines("vt %.8f %.8f\n" % tuple(v) for v in self.uv)
            f.writelines("vn %.7f %.7f %.7f\n" % tuple(v) for v in self.normals)
            # Vertex, UV and normal tables are in the same order.
            tags = [f"{i}/{i}/{i}" for i in range(1, len(self.vertices) + 1)]
            f.writelines(f"f {tags[a]} {tags[b]} {tags[c]}\n" for a, b, c in self.faces)
        return path


@lru_cache(maxsize=5)
def _sphere(depth: int) -> tuple[np.ndarray, np.ndarray]:
    """Icosphere with shared edge midpoints and outward oriented faces."""
    if depth == 0:
        g = (1 + math.sqrt(5)) / 2
        verts = np.array(
            [
                (-1, g, 0),
                (1, g, 0),
                (-1, -g, 0),
                (1, -g, 0),
                (0, -1, g),
                (0, 1, g),
                (0, -1, -g),
                (0, 1, -g),
                (g, 0, -1),
                (g, 0, 1),
                (-g, 0, -1),
                (-g, 0, 1),
            ]
        )
        faces = [
            (0, 11, 5),
            (0, 5, 1),
            (0, 1, 7),
            (0, 7, 10),
            (0, 10, 11),
            (1, 5, 9),
            (5, 11, 4),
            (11, 10, 2),
            (10, 7, 6),
            (7, 1, 8),
            (3, 9, 4),
            (3, 4, 2),
            (3, 2, 6),
            (3, 6, 8),
            (3, 8, 9),
            (4, 9, 5),
            (2, 4, 11),
            (6, 2, 10),
            (8, 6, 7),
            (9, 8, 1),
        ]
    else:
        v, f = _sphere(depth - 1)
        vertices = list(v)
        midpoints = {}
        faces = []

        def mid(i: int, j: int) -> int:
            """Reuse one midpoint index for both faces sharing an edge."""
            key = min(i, j), max(i, j)
            if key not in midpoints:
                midpoints[key] = len(vertices)
                vertices.append(v[i] + v[j])
            return midpoints[key]

        for a, b, c in f:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            faces.extend(((a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)))
        verts = np.array(vertices)
    return verts / np.linalg.norm(verts, axis=1, keepdims=True), np.array(faces, dtype=np.int32)


def _rock_depth(diameter: float, step: float) -> int:
    """Icosphere depth tied to the terrain pitch and clast size in metres."""
    if step <= 0.025:
        return 4 if diameter >= 0.22 else 3
    if step <= 0.0625:
        return 4 if diameter >= 0.60 else 3 if diameter >= 0.22 else 2
    return 3 if step <= 0.125 and diameter >= 0.60 else 2


@lru_cache(maxsize=3)
def _rock_uv(depth: int) -> RockPart:
    """Cache wrapped cylindrical coordinates, duplicating only UV seam vertices."""
    v, f = _sphere(depth)
    uv = np.column_stack(
        [np.arctan2(v[:, 1], v[:, 0]) / (2 * np.pi) + 0.5, np.arcsin(v[:, 2]) / np.pi + 0.5]
    )
    # At a pole, longitude is undefined. Each incident triangle interpolates
    # from the mean longitude of its two non-pole corners, after unwrapping.
    pole = np.abs(v[f, 2]) > 1 - 1e-12
    lon = np.where(pole, np.nan, uv[f, 0])
    wrap = np.nanmax(lon, axis=1) - np.nanmin(lon, axis=1) > 0.5
    split = wrap[:, None] & (lon < 0.5)
    extra, remapped = np.unique(f[split], return_inverse=True)
    faces = f.copy()
    faces[split] = len(v) + remapped.ravel()
    ids = np.concatenate((np.arange(len(v)), extra, f[pole]))
    uv = uv[ids]
    uv[len(v) : len(v) + len(extra), 0] += 1
    # All pole vertices get face-specific UVs. Discard unreferenced originals.
    polar_faces = np.nonzero(pole)[0]
    start = len(v) + len(extra)
    uv[start:, 0] = np.nansum((lon + split)[polar_faces], axis=1) / 2
    faces[pole] = start + np.arange(len(polar_faces))
    keep = np.ones(len(ids), dtype=bool)
    keep[f[pole]] = False
    remap = np.cumsum(keep, dtype=np.int32) - 1
    ids = ids[keep]
    _, first, groups = np.unique(ids, return_index=True, return_inverse=True)
    return ids, remap[faces], uv[keep] * (2.0, 1.0), first[groups.ravel()]


def _boulder(rock: Rock, step: float = 0.0625) -> RockPart:
    """A fractured clast with nested geometry across LOD transitions."""
    rng = _generator(rock.seed)
    depth = _rock_depth(rock.diameter, step)
    # Normalize against the highest detail representation. The same seeds,
    # planes, chip field and vertex locations survive a resolution change.
    v, _ = _sphere(_rock_depth(rock.diameter, 0.025))
    power = rng.uniform(2.4, 5.0) + (1.7 if rock.source is not None else 0.0)
    radial = np.sum(np.abs(v) ** power, axis=1) ** (-1 / power)
    cuts = rng.normal(size=(8, 3))
    cuts /= np.linalg.norm(cuts, axis=1, keepdims=True)
    radial = np.minimum(
        radial, np.min(rng.uniform(0.66, 1.0, size=8) / np.maximum(v @ cuts.T, 0.001), axis=1)
    )
    # A continuous radial field avoids the spiky facets caused by independent
    # per-vertex jitter. Narrow irregular bands chip the large cleavage faces.
    axes = rng.normal(size=(6, 3))
    axes *= np.array([4, 6, 9, 13, 18, 24])[:, None] / np.linalg.norm(axes, axis=1, keepdims=True)
    wave = np.sin(v @ axes.T + rng.uniform(0, 2 * math.pi, 6))
    relief = wave[:, :3] @ [0.043, 0.028, 0.016]
    chips = np.maximum(0.0, 1 - 2.5 * np.abs(wave[:, 3:])) @ [0.034, 0.023, 0.013]
    u = v * (radial * (1 + relief - chips))[:, None]
    u[:, 1] *= rng.uniform(0.63, 0.97)
    phi = rng.uniform(0, 2 * math.pi)
    cs, sn = math.cos(phi), math.sin(phi)
    u[:, :2] = u[:, :2] @ np.array([[cs, -sn], [sn, cs]])
    u[:, :2] *= rock.diameter / (2 * np.max(np.linalg.norm(u[:, :2], axis=1)))
    exposed = rock.diameter * np.clip(rng.normal(0.46, 0.18), 0.19, 0.89)
    u[:, 2] *= (exposed + 0.22 * rock.diameter) / np.ptp(u[:, 2])
    u[:, 2] += exposed - u[:, 2].max()
    indices, faces, uv, groups = _rock_uv(depth)
    return u[indices] + (rock.x, rock.y, rock.z), faces, uv + rng.uniform(size=2), groups


@dataclass(frozen=True)
class Level:
    """Resolution and extent of one square terrain ring."""

    tile_size: float
    cells_per_side: int
    radius_in_tiles: int

    @property
    def step(self) -> float:
        """Return the vertex spacing in metres."""
        return self.tile_size / self.cells_per_side

    def __post_init__(self) -> None:
        if (
            not self.tile_size > 0
            or self.cells_per_side < 2
            or self.radius_in_tiles < 1
            or not isinstance(self.cells_per_side, int)
            or not isinstance(self.radius_in_tiles, int)
        ):
            raise ValueError(
                "positive tile size, integer cells >= 2 and integer radius >= 1 required"
            )


DEFAULT_LEVELS = (Level(8, 128, 2), Level(16, 64, 2), Level(32, 64, 2))


@lru_cache(maxsize=64)
def _grid(n: int, seams: tuple[Seam, ...]) -> tuple[np.ndarray, np.ndarray, dict[int, np.ndarray]]:
    """Cell coordinates and triangle indices, including finer edge segments."""
    idx = np.arange((n + 1) ** 2).reshape(n + 1, n + 1)
    a = idx[:-1, :-1].ravel()
    f = np.stack((a, a + 1, a + n + 2, a, a + n + 2, a + n + 1), axis=1)
    xy = np.column_stack((idx.ravel() % (n + 1), idx.ravel() // (n + 1))).astype(float)
    if not seams:
        return xy, f.reshape(-1, 3).astype(np.int32), {}
    # Sides 0..3 follow the perimeter counter-clockwise from the bottom.
    stitched = {}
    for side, start, end, ratio in seams:
        for i in range(start, end):
            cell = (i, n * i + n - 1, n * (n - 1) + i, n * i)[side]
            stitched.setdefault(cell, {})[side] = ratio
    points = []
    fans = []
    remapped = {}
    for cell, sides in sorted(stitched.items()):
        corners = f[cell, [0, 1, 2, 5]]
        center = len(xy) + len(points)
        points.append(xy[corners[0]] + 0.5)
        boundary = []
        for side, p in enumerate(corners):
            boundary.append(p)
            ratio = sides.get(side, 1)
            for k in range(1, ratio):
                boundary.append(len(xy) + len(points))
                points.append(xy[p] + (xy[corners[(side + 1) % 4]] - xy[p]) * (k / ratio))
        triangles = [(center, p, q) for p, q in zip(boundary, boundary[1:] + boundary[:1])]
        remapped[cell] = np.asarray(triangles)
        fans.extend(triangles)
    regular = np.delete(f, list(stitched), axis=0).reshape(-1, 3)
    return np.vstack((xy, points)), np.vstack((regular, fans)).astype(np.int32), remapped


@dataclass(frozen=True)
class Tile:
    """A grid cell in a terrain ring with explicit transition seams."""

    terrain: Terrain
    level: Level
    index: int
    i: int
    j: int
    seams: tuple[Seam, ...] = ()

    @property
    def name(self) -> str:
        """Return the Gazebo model name including the active seam arrangement."""
        variant = "".join("_%d_%d_%d_%d" % s for s in self.seams)
        return f"lunar_{self.index}_{self.i}_{self.j}{variant}"

    @property
    def bounds(self) -> Bounds:
        """Return west, south, east and north edges in local metres."""
        s = self.level.tile_size
        return self.i * s, self.j * s, (self.i + 1) * s, (self.j + 1) * s

    @cached_property
    def _mesh(self) -> Mesh:
        xy, faces, _ = _grid(self.level.cells_per_side, self.seams)
        coords = xy * self.level.step + self.bounds[:2]
        # On shared boundaries both meshes use the same physical normal
        # baseline, even if the adjacent triangles have different spacings.
        n = self.level.cells_per_side
        edge = np.flatnonzero(np.any((xy == 0) | (xy == n), axis=1))
        h = 0.0625
        deltas = np.array([[-h, 0.0], [h, 0.0], [0.0, -h], [0.0, h]])
        samples = (coords[edge, None] + deltas).reshape(-1, 2)
        heights = self.terrain.height(*np.vstack((coords, samples)).T)
        left, right, bottom, top = heights[len(coords) :].reshape(-1, 4).T
        normals = np.column_stack((left - right, bottom - top, np.full(len(edge), 2 * h)))
        vertices = np.column_stack((coords, heights[: len(coords)]))
        return Mesh(vertices, faces, coords / 2.0, (edge, normals))

    def mesh(self) -> Mesh:
        """Return the cached regolith mesh for this tile."""
        return self._mesh

    def _ground(self, x: float, y: float) -> float:
        """Contact with rendered triangles, including coarse/fine transition fans."""
        x0, y0 = self.bounds[:2]
        n = self.level.cells_per_side
        a, b = (x - x0) / self.level.step, (y - y0) / self.level.step
        i, j = min(int(a), n - 1), min(int(b), n - 1)
        z = self._mesh.vertices[:, 2]
        xy, _, fans = _grid(n, self.seams)
        if i + n * j in fans:
            for p, q, r in fans[i + n * j]:
                w, v = np.linalg.solve(
                    np.stack((xy[q] - xy[p], xy[r] - xy[p]), axis=1), [a, b] - xy[p]
                )
                if min(w, v, 1 - w - v) >= -1e-10:
                    return z[p] * (1 - w - v) + z[q] * w + z[r] * v
        p = j * (n + 1) + i
        u, v = a - i, b - j
        return (
            z[p] * (1 - max(u, v))
            + z[p + 1] * max(0.0, u - v)
            + z[p + n + 1] * max(0.0, v - u)
            + z[p + n + 2] * min(u, v)
        )

    @cached_property
    def rocks(self) -> tuple[Rock, ...]:
        """Place visible clasts on the tessellated ground."""
        cutoff = max(0.07, self.level.step * 0.8)
        return tuple(
            Rock(x, y, self._ground(x, y), d, k, source)
            for x, y, d, k, source in self.terrain._rock_candidates(*self.bounds, cutoff)
        )

    @cached_property
    def _rock_mesh(self) -> Mesh:
        return merge_rocks(_boulder(r, self.level.step) for r in self.rocks)

    def rock_mesh(self) -> Mesh:
        """Embedded clasts for standalone feature rendering without rigid bodies."""
        return self._rock_mesh

    @cached_property
    def fixed_mesh(self) -> Mesh:
        """Batch rocks large enough to remain fixed in the physics world."""
        return merge_rocks(
            _boulder(r, self.level.step) for r in self.rocks if r.diameter >= FIXED_DIAMETER
        )


FIXED_DIAMETER = 0.25
ROCK_DENSITY = 2750.0  # kg/m³


def merge_rocks(parts: Iterable[RockPart]) -> Mesh:
    """Batch clasts without welding UVs or normals between different stones."""
    vertices, faces, uv, groups = [], [], [], []
    offset = 0
    for v, f, u, g in parts:
        groups.append(g + offset)
        vertices.append(v)
        faces.append(f + offset)
        uv.append(u)
        offset += len(v)
    if not vertices:
        return Mesh(np.empty((0, 3)), np.empty((0, 3), dtype=np.int32), np.empty((0, 2)))
    return Mesh(
        np.vstack(vertices),
        np.vstack(faces),
        np.vstack(uv),
        normal_groups=np.concatenate(groups),
    )


def placed_mesh(mesh: Mesh, pose: np.ndarray) -> RockPart:
    """Transform a local rock mesh for batching with its neighbours."""
    vertices = mesh.vertices @ pose[:3, :3].T + pose[:3, 3]
    assert mesh.normal_groups is not None
    return vertices, mesh.faces, mesh.uv, mesh.normal_groups


@dataclass
class LooseRock:
    """Geometry, pose and inertia inputs for a movable stone."""

    rock: Rock
    mesh: Mesh
    pose: np.ndarray
    mass: float
    size: np.ndarray

    @classmethod
    def on_surface(
        cls, rock: Rock, tile: Tile, window: RollingWindow, previous_pose: np.ndarray | None = None
    ) -> LooseRock:
        # Remove the embedding offset. Keep body geometry independent of tile
        # resolution, including across changes of ownership at a seam.
        """Fit a stone to nearby tiles or restore its last simulated pose."""
        v, f, uv, groups = _boulder(rock, min(0.0625, window.levels[0].step))
        center = 0.5 * (v.min(axis=0) + v.max(axis=0))
        v -= center
        # Fit a flat-bottomed solid to the chipped clast. A simple primitive
        # avoids triangle/triangle contact on moving bodies in DART.
        size = np.ptp(v, axis=0) * [0.85, 0.85, 1.0]
        a, b, c = v[f].transpose(1, 0, 2)
        volume = abs(np.einsum("ij,ij->", a, np.cross(b, c))) / 6
        mesh = Mesh(v, f, uv, normal_groups=groups)
        if previous_pose is not None:
            return cls(rock, mesh, previous_pose.copy(), ROCK_DENSITY * volume, size)
        pose = np.eye(4)
        pose[:2, 3] = center[:2]
        x0, y0, x1, y1 = tile.bounds

        def clearance(point: np.ndarray) -> float:
            """Find the vertical translation that seats this point on the terrain."""
            dx, dy, dz = point
            x, y = center[0] + dx, center[1] + dy
            if x0 <= x < x1 and y0 <= y < y1:
                return tile._ground(x, y) - dz
            for other in window.tiles.values():
                left, b, r, t = other.bounds
                if left <= x < r and b <= y < t:
                    return other._ground(x, y) - dz
            return rock.z - dz

        # On inclined facets the highest corner of the footprint controls the
        # spawn height. Check both the collider and the lower visual vertices.
        feet = [size * (i, j, -0.5) for i in (-0.5, 0, 0.5) for j in (-0.5, 0, 0.5)]
        pose[2, 3] = max(max(map(clearance, feet)), max(map(clearance, v[v[:, 2] <= 0]))) + 0.0005
        return cls(rock, mesh, pose, ROCK_DENSITY * volume, size)


def _side_seams(tile: Tile, neighbors: Iterable[Tile]) -> Iterator[Seam]:
    """Report the sections of this tile that border denser grids."""
    x0, y0, x1, y1 = tile.bounds
    step = tile.level.step
    for other in neighbors:
        if other.level.step >= step:
            continue
        a, b, c, d = other.bounds
        for side, touches, start, end, origin in (
            (0, y0 == d, max(x0, a), min(x1, c), x0),
            (1, x1 == a, max(y0, b), min(y1, d), y0),
            (2, y1 == b, max(x0, a), min(x1, c), x0),
            (3, x0 == c, max(y0, b), min(y1, d), y0),
        ):
            if touches and end > start:
                yield (
                    side,
                    round((start - origin) / step),
                    round((end - origin) / step),
                    round(step / other.level.step),
                )


class RollingWindow:
    """Nested square LOD rings. Only tiles changed since update() are returned."""

    def __init__(self, terrain: Terrain, levels: Iterable[Level] = DEFAULT_LEVELS) -> None:
        self.terrain = terrain
        self.levels = tuple(levels)
        if not self.levels:
            raise ValueError("at least one terrain level is required")
        self.snaps = [level.tile_size for level in self.levels[1:]] + [self.levels[-1].tile_size]
        for k, (a, b) in enumerate(zip(self.levels, self.levels[1:])):
            ratio = b.tile_size / a.tile_size
            if (
                not float(ratio).is_integer()
                or ratio < 2
                or a.radius_in_tiles % int(ratio)
                or not float(b.step / a.step).is_integer()
                or not float(self.levels[0].tile_size / b.step).is_integer()
            ):
                raise ValueError("LOD tiles, ring radii, spacings and seam endpoints must align")
            margin = b.tile_size * b.radius_in_tiles - a.tile_size * a.radius_in_tiles
            if margin < b.tile_size * math.floor(0.5 * self.snaps[k + 1] / self.snaps[k]):
                raise ValueError("each outer level must fully enclose the previous level")
        self.tiles = {}
        self.bounds = None
        self._centers = None

    def centers(self, x: float, y: float) -> tuple[tuple[float, float], ...]:
        """Snap each terrain ring to its alignment grid."""
        return tuple((math.floor(x / s + 0.5) * s, math.floor(y / s + 0.5) * s) for s in self.snaps)

    def needs_update(self, x: float, y: float) -> bool:
        """Check if any level has moved to a new snapped centre."""
        return self.centers(x, y) != self._centers

    def update(self, x: float, y: float) -> tuple[list[Tile], list[str]]:
        """Reuse unchanged tiles and return added tiles and retired model names."""
        centers = self.centers(x, y)
        if centers == self._centers:
            return [], []
        tiles = []
        inner = None
        for k, (level, (cx, cy)) in enumerate(zip(self.levels, centers)):
            s, r = level.tile_size, level.radius_in_tiles
            i0, j0 = round(cx / s), round(cy / s)
            for i in range(i0 - r, i0 + r):
                for j in range(j0 - r, j0 + r):
                    if inner and inner[0] <= i * s < inner[2] and inner[1] <= j * s < inner[3]:
                        continue
                    tiles.append(Tile(self.terrain, level, k, i, j))
            inner = cx - r * s, cy - r * s, cx + r * s, cy + r * s
        next_tiles = {}
        for t in tiles:
            seams = tuple(sorted(_side_seams(t, tiles)))
            tile = Tile(self.terrain, t.level, t.index, t.i, t.j, seams)
            next_tiles[tile.name] = self.tiles.get(tile.name, tile)
        added = [t for name, t in next_tiles.items() if name not in self.tiles]
        removed = [name for name in self.tiles if name not in next_tiles]
        self.tiles = next_tiles
        self.bounds = inner
        self._centers = centers
        return added, removed
