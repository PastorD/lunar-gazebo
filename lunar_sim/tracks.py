"""Mirror permanent SCM cell depths into immutable render meshes."""

import os
import struct
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from scipy.ndimage import map_coordinates

# SciPy exports this Cython class via a star import without a stub.
from scipy.spatial import cKDTree  # ty: ignore[missing-module-member]

from .ruts import deform
from .terrain import Bounds, Mesh, Tile

Cells = NDArray[np.void]

_HEADER = struct.Struct("<8sdd")
_CELL = np.dtype([("x", "<i4"), ("y", "<i4"), ("depth", "<f4")])


class Depth:
    """Small zero-padded local grid. Grid nodes are at ix * pitch, iy * pitch."""

    def __init__(self, rows: Cells, pitch: float) -> None:
        self.pitch = pitch
        ij = np.column_stack((rows["x"], rows["y"])).astype(np.int64)
        self.tree = cKDTree(ij * pitch)
        self.origin = ij.min(axis=0) - 1
        local = ij - self.origin
        self.grid = np.zeros(local.max(axis=0) + 2, dtype="f")
        self.grid[tuple(local.T)] = rows["depth"]

    def __call__(self, x: np.ndarray, y: np.ndarray) -> NDArray[np.float32]:
        """Interpolate the depth grid at world coordinates in metres."""
        uv = np.stack((x, y)) / self.pitch - self.origin[:, None]
        return map_coordinates(self.grid, uv, order=1, mode="constant")

    def has_near(self, x: np.ndarray, y: np.ndarray, radius: np.ndarray) -> NDArray[np.bool_]:
        """Test whether each search disk contains a deformed cell."""
        return self.tree.query(np.column_stack((x, y)))[0] <= radius


def _part(mesh: Mesh, faces: np.ndarray, scale: float = 1.0) -> Mesh:
    indices, inverse = np.unique(faces.ravel(), return_inverse=True)
    part = Mesh(
        mesh.vertices[indices],
        inverse.reshape(-1, 3).astype("i"),
        mesh.uv[indices],
        albedo_scale=scale,
    )
    # Preserve shading across page and material boundaries.
    part.normals = mesh.normals[indices]
    return part


def _surface(base: Mesh, rows: Cells, pitch: float) -> tuple[Mesh, ...]:
    if not len(rows):
        return (base,)
    mesh, depth = deform(base, Depth(rows, pitch), pitch)
    # Modest, illustrative disturbance contrast for flat light. Use the same
    # per-face material in OGRE and Embree. Geometry is always full metric depth.
    bands = np.digitize(depth[mesh.faces].mean(axis=1), [0.002, 0.008])
    return tuple(
        _part(mesh, mesh.faces[bands == i], scale)
        for i, scale in enumerate((1.0, 0.85, 0.70))
        if np.any(bands == i)
    )


@dataclass
class Page:
    """Cached visual meshes for a tile or a smaller region touched by wheels."""

    base: Mesh
    bounds: Bounds
    name: str = ""
    rows: Cells | None = None
    meshes: tuple[Mesh, ...] = ()


def _pages(tile: Tile) -> list[Page]:
    # Split near tiles only on first contact. The native renderer caches
    # mesh URIs, so replacing a whole 8 m tile for each wheel is expensive.
    mesh = tile.mesh()
    n = max(1, round(tile.level.tile_size / 2)) if tile.index == 0 else 1
    if n == 1 or tile.level.cells_per_side % n:
        return [Page(mesh, tile.bounds)]
    size = tile.level.tile_size / n
    xy = mesh.vertices[mesh.faces, :2].mean(axis=1)
    i, j = np.floor((xy - tile.bounds[:2]) / size).astype(int).T
    pages = []
    for a, b in np.ndindex(n, n):
        base = _part(mesh, mesh.faces[(i == a) & (j == b)])
        x, y = tile.bounds[:2] + np.array([a, b]) * size
        pages.append(Page(base, (x, y, x + size, y + size)))
    return pages


def _stamp(stat: os.stat_result) -> tuple[int, int, int]:
    return stat.st_ino, stat.st_mtime_ns, stat.st_size


class Tracks:
    """A complete solver snapshot survives tile eviction and changes of LOD."""

    def __init__(self, path: Path | None) -> None:
        self.path = path
        self.stamp: tuple[int, int, int] | None = None
        self.raw = b""
        self.time = 0.0
        self.pitch = 0.02
        self.rows: Cells = np.empty(0, _CELL)
        self.tree = None
        self.pages: dict[str, list[Page]] = {}
        self.revision = 0

    def pending(self) -> bool:
        """Check for a newer on-disk snapshot without reading its contents."""
        try:
            return self.path is not None and _stamp(self.path.stat()) != self.stamp
        except FileNotFoundError:
            return False

    def load(self, raw: bytes) -> None:
        """Validate the solver snapshot and index the loaded cells by position."""
        if len(raw) < _HEADER.size:
            raise ValueError("Truncated SCM deformation header")
        magic, pitch, stamp = _HEADER.unpack_from(raw)
        rows = np.frombuffer(raw, _CELL, offset=_HEADER.size)
        if (
            magic != b"LSCM0001"
            or not 0.001 <= pitch <= 1
            or not np.isfinite(stamp)
            or not np.all(np.isfinite(rows["depth"]) & (rows["depth"] > 0))
        ):
            raise ValueError("Invalid SCM deformation snapshot")
        if pitch != self.pitch:
            for pages in self.pages.values():
                for page in pages:
                    page.rows = None
        # A rehash in C++ can reorder otherwise unchanged cells. Sort once so
        # each tile can compare a compact, stable subset by index.
        self.raw, self.pitch, self.time = raw, pitch, stamp
        self.rows = rows[np.lexsort((rows["y"], rows["x"]))]
        xy = np.column_stack((self.rows["x"], self.rows["y"]))
        self.tree = cKDTree(xy * pitch) if len(rows) else None

    def _near(self, bounds: Bounds, margin: float) -> Cells:
        if self.tree is None:
            return self.rows
        x0, y0, x1, y1 = bounds
        ids = self.tree.query_ball_point(
            ((x0 + x1) / 2, (y0 + y1) / 2), (x1 - x0) / 2 + margin, p=np.inf, return_sorted=True
        )
        return self.rows[ids]

    def sync(
        self, tiles: Mapping[str, Tile]
    ) -> tuple[dict[str, tuple[tuple[Mesh, ...], str | None]], list[str]]:
        """Return visual-only replacements and retired names for one paused update."""
        if self.path is not None and self.pending():
            # The solver renames atomically. Stat the handle we actually read.
            with self.path.open("rb") as f:
                self.load(f.read())
                self.stamp = _stamp(os.fstat(f.fileno()))
        added, removed = {}, []
        for name in self.pages.keys() - tiles.keys():
            removed.extend(p.name for p in self.pages.pop(name))
        self.revision += 1
        for name, tile in tiles.items():
            margin = tile.level.step + 2.5 * self.pitch
            if name not in self.pages:
                self.pages[name] = [Page(tile.mesh(), tile.bounds)]
            pages = self.pages[name]
            if (
                len(pages) == 1
                and tile.index == 0
                and tile.level.tile_size > 2
                and len(self._near(tile.bounds, margin))
            ):
                if pages[0].name:
                    removed.append(pages[0].name)
                pages = self.pages[name] = _pages(tile)
            for i, page in enumerate(pages):
                rows = self._near(page.bounds, margin)
                if page.rows is not None and np.array_equal(rows, page.rows):
                    continue
                if page.name:
                    removed.append(page.name)
                page.name = f"surface_{name}_{i}_{self.revision}"
                page.rows = rows
                page.meshes = _surface(page.base, rows, self.pitch)
                # Reuse the original support OBJ on an untouched whole tile.
                original = name if page.meshes[0] is tile.mesh() else None
                added[page.name] = (page.meshes, original)
        return added, removed

    def meshes(self, tile: Tile) -> Iterator[Mesh]:
        """Iterate over the latest visual meshes for a synchronized terrain tile."""
        return (mesh for page in self.pages[tile.name] for mesh in page.meshes)
