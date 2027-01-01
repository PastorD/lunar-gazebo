"""Procedural terrain statistics, tile continuity and rock mesh geometry."""

import gc
import math
import weakref
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

from lunar_sim.terrain import Crater, Level, RollingWindow, Terrain, lifetime_myr


def plane(x: float | np.ndarray, y: float | np.ndarray) -> float | np.ndarray:
    """Return a linear elevation field with unequal east and north slopes."""
    return 0.031 * x - 0.062 * y + 2


def test_cached_features_release_the_dem() -> None:
    """Release the source DEM after terrain feature generation."""

    def dem(x: float | np.ndarray, y: float | np.ndarray) -> float | np.ndarray:
        """Expose a weakly referenced callable for the cache lifetime test."""
        return plane(x, y)

    reference = weakref.ref(dem)
    terrain = Terrain(dem)
    terrain.rocks(-4, -4, 4, 4)
    del terrain, dem
    gc.collect()
    assert reference() is None


def test_dem_and_optional_pad() -> None:
    """Preserve the source elevation except on the requested clear pad."""
    t = Terrain(plane, crater_density=0.0, roughness=0, rock_density=0.0)
    x, y = np.arange(10), np.arange(4)[:, None]
    np.testing.assert_array_equal(t.height(x, y), plane(x, y))
    assert t.rocks(-4, -4, 4, 4) == []
    t = Terrain(plane, clear_radius=2.4)
    np.testing.assert_array_equal(t.height([-2.4, 0.0, 1.0], [0.0, 0.0, -1.0]), [2.0, 2.0, 2.0])
    assert all(math.hypot(r.x, r.y) > 2.4 + r.diameter / 2 for r in t.rocks(-6, -6, 6, 6))
    with pytest.raises(ValueError, match="nonfinite"):
        Terrain(lambda x, y: np.nan).height(0.0, 0.0)


def test_sampling_is_independent_of_bounds_and_input_order() -> None:
    """Check reproducible heights and nonoverlapping rocks across split queries."""
    t = Terrain(plane, seed=13)
    x, y = np.random.default_rng(42).uniform(-15, 15, (2, 20))
    expected = t.height(x, y)
    np.testing.assert_allclose([t.height(i, j) for i, j in zip(x, y)], expected, atol=1e-14)
    np.testing.assert_allclose(t.height(x[::-1], y[::-1])[::-1], expected, atol=1e-14)
    assert not np.allclose(Terrain(plane, seed=14).height(x, y), expected)
    a = t.rocks(-16, -5, 16, 5)
    b = t.rocks(-16, -5, 0, 5) + t.rocks(0, -5, 16, 5)
    assert len(a) > 10
    assert set(a) == set(b)
    for i, r in enumerate(a):
        for other in a[i + 1 :]:
            assert math.hypot(r.x - other.x, r.y - other.y) >= (r.diameter + other.diameter) / 2


def test_diffusion_and_diameter_dependence() -> None:
    """Verify lifetime scaling and relief decay as craters age."""
    assert lifetime_myr(10) == pytest.approx(133.3)
    assert lifetime_myr(1) < lifetime_myr(2) < lifetime_myr(10)
    young, middle, old = [
        Crater(0.0, 0.0, 4.0, t * lifetime_myr(4), 0.10, 4) for t in (0.0, 0.5, 1.0)
    ]
    assert young.elevation(2) - young.elevation(0) == pytest.approx(0.4)
    assert np.ptp(young.profile) > np.ptp(middle.profile) > np.ptp(old.profile)
    assert np.ptp(old.profile) / 4 == pytest.approx(0.04, abs=0.0001)
    assert old.elevation(0.0) > young.elevation(0.0)
    assert old.elevation(2.0) < young.elevation(2.0)
    assert old.elevation(5.0) == 0.0


def test_truncated_counts_and_crater_dependent_ejecta() -> None:
    """Check crater counts and ejecta placement against the size distributions."""
    t = Terrain(plane)
    cs = t.craters(-50, -50, 50, 50)
    for d in (0.5, 1.0, 2.0):
        mu = 10000 * 0.079433 * (d**-2 - t.max_crater**-2)
        assert abs(sum(c.diameter >= d for c in cs) - mu) < 4 * math.sqrt(mu)
    by_seed = {c.seed: c for c in cs}
    ejecta = [r for r in t.rocks(-22, -22, 22, 22) if r.source is not None]
    assert len(ejecta) > 10
    for rock in ejecta:
        assert rock.source is not None
        c = by_seed[rock.source]
        q = math.hypot(c.x - rock.x, c.y - rock.y) * 2 / c.diameter
        assert 1 <= q <= 4
        assert 0.07 <= rock.diameter <= min(2.0, 0.17 * c.diameter * q**-0.6)


def _check_topology(w: RollingWindow) -> None:
    # Every geometric edge is shared by two faces except at the outer boundary.
    edges = Counter()
    normals = {}
    area = 0.0
    for tile in w.tiles.values():
        m = tile.mesh()
        assert np.all(m.normals[:, 2] > 0)
        for xyz, normal in zip(m.vertices, m.normals):
            key = tuple(xyz)
            if key in normals:
                assert np.allclose(normals[key], normal)
            normals[key] = normal
        np.testing.assert_allclose(m.uv, m.vertices[:, :2] / 2)
        a, b, c = m.vertices[m.faces].transpose(1, 0, 2)
        projected = np.cross(b - a, c - a)[:, 2]
        assert np.all(projected > 0)
        area += 0.5 * projected.sum()
        for u, v in ((a, b), (b, c), (c, a)):
            edges.update(tuple(sorted((tuple(p), tuple(q)))) for p, q in zip(u, v))
    assert w.bounds is not None
    x0, y0, x1, y1 = w.bounds
    assert area == pytest.approx((x1 - x0) * (y1 - y0))
    for (p, q), count in edges.items():
        exterior = (p[0] == q[0] and p[0] in (x0, x1)) or (p[1] == q[1] and p[1] in (y0, y1))
        assert count == (1 if exterior else 2)


def test_nested_window_stitching_at_partial_and_full_edges() -> None:
    """Keep tile seams closed as the window rolls between resolutions."""
    w = RollingWindow(Terrain(plane), levels=(Level(2, 16, 2), Level(4, 8, 2), Level(8, 8, 2)))
    first, removed = w.update(0, 0)
    assert len(first) == 40 and not removed
    assert w.bounds == (-16, -16, 16, 16)
    assert w.update(1, 1) == ([], [])
    _check_topology(w)
    initial = set(w.tiles)
    a, r = w.update(2.5, -2.5)
    assert 0 < len(a) < len(first)
    assert {t.name for t in a} == set(w.tiles) - initial
    assert set(r) == initial - set(w.tiles)
    _check_topology(w)
    w.update(100, 8)
    _check_topology(w)
    w.update(0, 0)
    for t in first:
        np.testing.assert_array_equal(t.mesh().vertices, w.tiles[t.name].mesh().vertices)
    with pytest.raises(ValueError):
        RollingWindow(Terrain(plane), levels=(Level(4, 8, 2), Level(9, 8, 2)))


def test_obj_and_rock_contact(tmp_path: Path) -> None:
    """Check rock support heights and OBJ vertex, UV and normal counts."""
    w = RollingWindow(Terrain(plane, roughness=0.0, crater_density=0.0), levels=(Level(8, 96, 1),))
    tile = w.update(0.0, 0.0)[0][0]
    assert tile._ground(-2.01, -3.3) == pytest.approx(plane(-2.01, -3.3))
    rocks = tile.rock_mesh()
    assert len(rocks.faces) > 0
    assert np.allclose(np.linalg.norm(rocks.normals, axis=-1), 1)
    assert np.isfinite(rocks.uv).all()
    obj = rocks.write_obj(tmp_path / "out" / "rocks.obj")
    lines = obj.read_text().splitlines()
    for prefix in ("v ", "vn ", "vt "):
        assert sum(line.startswith(prefix) for line in lines) == len(rocks.vertices)
    assert sum(line.startswith("f ") for line in lines) == len(rocks.faces)


def test_transition_to_the_outer_dem_at_a_rolled_position() -> None:
    """Match every outer tile vertex to the distant terrain mesh."""
    from lunar_sim.world import backdrop

    w = RollingWindow(Terrain(plane), levels=(Level(2, 20, 2), Level(4, 8, 2), Level(8, 8, 2)))
    w.update(11.0, -7.0)
    assert w.bounds is not None
    x0, y0, x1, y1 = w.bounds
    edges = {}
    for tile in w.tiles.values():
        m = tile.mesh()
        x, y, _ = m.vertices.T
        for p, q, z in m.vertices[(x == x0) | (x == x1) | (y == y0) | (y == y1)]:
            edges[round(p, 9), round(q, 9)] = z
    far = backdrop(w, 2000, fast=True)
    for p, q, z in far.vertices[: len(edges)]:
        assert edges.pop((round(p, 9), round(q, 9))) == pytest.approx(z, abs=1e-10)
    assert not edges


def test_rock_resolution_follows_pitch_and_diameter() -> None:
    """Retain coarse vertices and rock dimensions as triangle counts grow."""
    from lunar_sim.terrain import Rock, _boulder

    for d, counts in [
        (0.07, [320, 320, 320, 1280]),
        (0.22, [320, 320, 1280, 5120]),
        (0.60, [320, 1280, 5120, 5120]),
    ]:
        rock = Rock(0, 0, 0, d, 781)
        previous = set()
        for step, expected in zip([0.5, 0.125, 0.0625, 0.025], counts):
            v, f, uv, groups = _boulder(rock, step)
            assert len(f) == expected
            # Every coarse vertex is retained at the next finer resolution.
            points = set(map(tuple, np.round(v, 12)))
            assert previous.issubset(points)
            previous = points
            assert np.max(np.linalg.norm(v[:, :2], axis=1)) <= d / 2 + 1e-12
            assert v[:, 2].min() < 0 < v[:, 2].max()
        assert v[:, 2].min() == pytest.approx(-0.22 * d)
        assert np.max(np.linalg.norm(v[:, :2], axis=1)) == pytest.approx(d / 2)
        for actual, other in zip((v, f, uv, groups), _boulder(rock, 0.025)):
            np.testing.assert_array_equal(actual, other)


def test_rock_topology_uv_and_welded_normals() -> None:
    """Verify UV seams, shared normals and closed spherical topology."""
    from lunar_sim.terrain import Mesh, Rock, _boulder

    for d in [0.09, 0.45]:
        rock = Rock(1, -3, 10, d, 77, source=8)
        v, f, uv, groups = _boulder(rock, 0.025)
        mesh = Mesh(v, f, uv, normal_groups=groups)
        assert len(np.unique(f)) == len(v)
        np.testing.assert_array_equal(v[groups], v)
        np.testing.assert_allclose(mesh.normals[groups], mesh.normals)
        np.testing.assert_allclose(np.linalg.norm(mesh.normals, axis=1), 1)
        # No UV face folds across a seam or collapses at the poles.
        assert np.max(np.ptp(uv[f, 0], axis=1)) < 0.5
        a, b, c = uv[f].transpose(1, 0, 2)
        uv_area = (b - a)[:, 0] * (c - a)[:, 1] - (b - a)[:, 1] * (c - a)[:, 0]
        assert np.min(np.abs(uv_area)) > 1e-9
        # After rejoining split UVs, every directed edge has one reverse.
        indices = groups[f]
        edges = np.stack((indices, np.roll(indices, -1, axis=1)), axis=-1).reshape(-1, 2)
        directed = set(map(tuple, edges))
        assert len(directed) == len(edges)
        assert all((b, a) in directed for a, b in directed)
        assert len(np.unique(groups)) - len(edges) // 2 + len(f) == 2


def test_reloading_rock_tiles_restores_the_same_mesh() -> None:
    """Reproduce identical mesh buffers after a tile is evicted and reloaded."""
    w = RollingWindow(Terrain(plane, clear_radius=2.4), levels=(Level(8, 128, 1),))
    tile = w.update(0, 0)[0][0]
    before = tile.rock_mesh()
    assert len(before.faces) > 0
    w.update(30, 0)
    assert tile.name not in w.tiles
    w.update(0, 0)
    after = w.tiles[tile.name].rock_mesh()
    for key in ("vertices", "faces", "normals", "uv"):
        np.testing.assert_array_equal(getattr(before, key), getattr(after, key))
