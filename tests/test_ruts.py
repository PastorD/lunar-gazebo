"""Adaptive surface refinement and shading at wheel tracks and tile edges."""

from collections.abc import Callable

import numpy as np
import pytest

from lunar_sim.ruts import deform
from lunar_sim.terrain import Level, Mesh, Terrain, Tile


def plane(x: float | np.ndarray, y: float | np.ndarray) -> float | np.ndarray:
    """Evaluate a tilted reference plane before applying wheel loads."""
    return 0.25 * x - 0.125 * y + 2


class Print:
    """Separable tent with compact support, like a bilinear SCM sample."""

    def __init__(self, x: float, y: float, half_width: float = 0.02) -> None:
        self.x, self.y, self.width = x, y, half_width

    def __call__(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Sample the depth under the tent footprint."""
        dx = np.maximum(0, 1 - abs(x - self.x) / self.width)
        dy = np.maximum(0, 1 - abs(y - self.y) / self.width)
        return 0.01 * dx * dy

    def has_near(self, x: np.ndarray, y: np.ndarray, radius: np.ndarray) -> np.ndarray:
        """Test whether the search radius reaches the footprint support."""
        return np.hypot(x - self.x, y - self.y) <= radius + np.sqrt(2) * self.width


def patch(
    n: int,
    i: int = 0,
    seams: tuple[tuple[int, int, int, int], ...] = (),
    height: Callable[[np.ndarray, np.ndarray], float | np.ndarray] = plane,
) -> Tile:
    """Construct a single terrain tile with optional seams and relief."""
    ground = Terrain(height, crater_density=0, roughness=0, rock_density=0)
    return Tile(ground, Level(2, n, 1), 0, i, 0, seams)


def check_topology(mesh: Mesh) -> None:
    """Check winding, area, UV coordinates and edge sharing after refinement."""
    # Every interior edge appears twice. A hanging vertex produces three
    # singly-used edges even if there is no visible crack from overhead.
    a, b, c = mesh.vertices[mesh.faces].transpose(1, 0, 2)
    areas = np.cross(b - a, c - a)[:, 2] / 2
    assert np.all(areas > 0)
    assert areas.sum() == pytest.approx(4.0)
    edges = np.stack((mesh.faces, mesh.faces[:, [1, 2, 0]]), axis=-1).reshape(-1, 2)
    pairs, count = np.unique(np.sort(edges), axis=0, return_counts=True)
    p, q = mesh.vertices[pairs, :2].transpose(1, 0, 2)
    exterior = np.any((p == q) & (np.remainder(p, 2) == 0), axis=1)
    np.testing.assert_array_equal(count, np.where(exterior, 1, 2))
    np.testing.assert_array_equal(mesh.uv, mesh.vertices[:, :2] / 2)


@pytest.mark.parametrize("cells", [2, 32])
def test_sparse_rut_between_grid_vertices(cells: int) -> None:
    """Refine a small loaded patch without modifying the original tile."""
    source = patch(cells).mesh()
    before = source.vertices.copy(), source.faces.copy(), source.normals.copy()
    depth = Print(0.34, 0.12)
    assert not np.any(depth(*source.vertices[:, :2].T))
    mesh, sink = deform(source, depth, 0.02)
    check_topology(mesh)
    assert sink.max() > 0.004
    assert len(mesh.faces) < len(source.faces) + 600  # refinement stays local
    x, y, z = mesh.vertices.T
    np.testing.assert_array_equal(sink, depth(x, y))
    np.testing.assert_allclose(z + sink, plane(x, y), atol=1e-14)
    for data, original in zip((source.vertices, source.faces, source.normals), before):
        np.testing.assert_array_equal(data, original)
    empty, sink = deform(source, Print(-4, -4), 0.02)
    assert not sink.any()
    np.testing.assert_array_equal(empty.vertices, source.vertices)
    np.testing.assert_array_equal(empty.faces, source.faces)
    np.testing.assert_allclose(empty.normals, source.normals)


def test_normal_follows_loaded_wall_on_sloped_regolith() -> None:
    """Add the footprint gradient to the original surface normal."""
    mesh, sink = deform(patch(8).mesh(), Print(0.5, 0.5, 0.125), 0.02)
    x, y, _ = mesh.vertices.T
    np.testing.assert_allclose(np.linalg.norm(mesh.normals, axis=1), 1)
    for sign in (-1, 1):
        idx = np.flatnonzero((x == 0.5 + sign * 0.0625) & (y == 0.5)).item()
        assert sink[idx] == pytest.approx(0.005)
        normal = np.array([-0.25 - sign * 0.01 / 0.125, 0.125, 1.0])
        np.testing.assert_allclose(mesh.normals[idx], normal / np.linalg.norm(normal))


def test_independent_lod_updates_share_rut_edges_and_normals() -> None:
    """Match heights and normals across independently refined tile levels."""

    def nonlinear(x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Add a smooth ripple to expose interpolation errors at tile seams."""
        return plane(x, y) + 0.07 * np.cos(3 * x + 7 * y)

    depth = Print(0.04, 0.84, 0.12)
    coarse = patch(4, -1, ((1, 0, 4, 8),), nonlinear)
    fine = patch(32, height=nonlinear)
    edges = []
    for tile in (coarse, fine):
        mesh, sink = deform(tile.mesh(), depth, 0.02)
        check_topology(mesh)
        x, y, z = mesh.vertices.T
        # Preserve the actual triangles, including coarse/fine transition fans.
        original = [tile._ground(u, v) for u, v in zip(x, y)]
        np.testing.assert_allclose(z + sink, original, atol=1e-14)
        edge = np.flatnonzero(x == 0)
        assert sink[edge].max() > 0.005
        edges.append(np.column_stack((mesh.vertices, mesh.normals))[edge[np.argsort(y[edge])]])
    np.testing.assert_allclose(*edges, atol=1e-14)
