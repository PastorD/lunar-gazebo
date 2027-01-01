"""Local, conforming refinement of the regolith surface for SCM tracks."""

from typing import Protocol

import numpy as np
from numpy.typing import NDArray

from .terrain import Mesh

# The low three bits select split edges AB, BC, CA. Indices 0..2 are the
# original corners, 3..5 their corresponding edge midpoints. A triangle
# with only one or two selected edges transitions back to the original LOD.
_CHILDREN = (
    (),
    ((0, 3, 2), (3, 1, 2)),
    ((1, 4, 0), (4, 2, 0)),
    ((0, 3, 4), (3, 1, 4), (0, 4, 2)),
    ((2, 5, 1), (5, 0, 1)),
    ((2, 5, 3), (5, 0, 3), (2, 3, 1)),
    ((1, 4, 5), (4, 2, 5), (1, 5, 0)),
    ((0, 3, 5), (3, 1, 4), (5, 4, 2), (3, 4, 5)),
)


class DepthField(Protocol):
    """Vectorized access to permanent soil deformation around wheel tracks."""

    def __call__(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Sample positive-down depth at world coordinates in metres."""
        ...

    def has_near(self, x: np.ndarray, y: np.ndarray, radius: np.ndarray) -> NDArray[np.bool_]:
        """Return a mask of probes whose search disks meet loaded cells."""
        ...


def _refine(mesh: Mesh, depth: DepthField, cell: float) -> tuple[np.ndarray, np.ndarray]:
    # Interpolate the *original* triangles and shading normals. Resampling
    # the procedural terrain here would change undisturbed ground as we go.
    points = np.column_stack((mesh.vertices, mesh.normals))
    faces = mesh.faces
    finished = []
    while True:
        # A split must depend only on the edge and world-space depth field,
        # even on a boundary shared by two independently updated tiles.
        end = faces[:, [1, 2, 0]]
        x, y = points[:, :2].T
        # Test spacing per axis, so fine triangles including their diagonals
        # can skip edge deduplication and spatial queries altogether.
        long = (abs(x[faces] - x[end]) > cell) | (abs(y[faces] - y[end]) > cell)
        if not long.any():
            break
        n = len(points)
        u, v = faces[long], end[long]
        keys = np.minimum(u, v).astype(np.int64) * n + np.maximum(u, v)
        edges, inverse = np.unique(keys, return_inverse=True)
        a, b = np.divmod(edges, n)
        # Cover the half-edge, bilinear depth support and normal stencil.
        radius = 0.5 * np.hypot(x[a] - x[b], y[a] - y[b]) + 2.5 * cell
        cut = depth.has_near((x[a] + x[b]) / 2, (y[a] + y[b]) / 2, radius)
        if not np.any(cut):
            break
        middle = (points[a[cut]] + points[b[cut]]) * 0.5
        points = np.vstack((points, middle))
        ids = np.full(len(edges), -1, dtype=faces.dtype)
        ids[cut] = np.arange(n, len(points))
        midpoints = np.full_like(faces, -1)
        midpoints[long] = ids[inverse]
        mask = (midpoints >= 0) @ [1, 2, 4]
        finished.append(faces[mask == 0])
        indices = np.column_stack((faces, midpoints))
        faces = np.vstack(
            [
                indices[mask == kind][:, children].reshape(-1, 3)
                for kind, children in enumerate(_CHILDREN[1:], 1)
            ]
        )
    return points, np.vstack([*finished, faces])


def deform(mesh: Mesh, depth: DepthField, cell: float) -> tuple[Mesh, np.ndarray]:
    """Return a new regolith mesh and positive-down depth at every vertex.

    `depth(x, y)` samples the SCM field in metres. Its vectorized
    `has_near(x, y, radius)` tests for loaded cells near each edge midpoint.
    The immutable base mesh remains the reference for every update.
    """
    if not np.isfinite(cell) or cell <= 0:
        raise ValueError("SCM cell size must be finite and positive")
    points, faces = _refine(mesh, depth, cell)
    xyz, normals = points[:, :3], points[:, 3:]
    x, y, z = xyz.T
    depression = depth(x, y)
    z -= depression
    # For z = base - depth the unnormalized normal is (-grad(base) +
    # grad(depth), 1). Sample across page boundaries in world coordinates.
    h = cell * 0.5
    normals[:, 0] += normals[:, 2] * (depth(x + h, y) - depth(x - h, y)) / cell
    normals[:, 1] += normals[:, 2] * (depth(x, y + h) - depth(x, y - h)) / cell
    result = Mesh(xyz, faces, xyz[:, :2] / 2)
    result.normals = normals / np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-14)
    return result, depression
