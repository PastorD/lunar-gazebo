"""Independent checks for the random waypoint trajectory planner."""

import json

import numpy as np
import pytest

from lunar_sim.routes import Planner, Route, RouteStats
from lunar_sim.terrain import Crater, Terrain


def plain(slope: float = 0.0) -> Terrain:
    """Make a featureless surface with a constant eastward slope."""
    return Terrain(lambda x, y: x * slope, crater_density=0, rock_density=0, roughness=0)


def test_seeded_chords_fit_and_repeat() -> None:
    """Reproduce routes and statistics from a fixed seed inside tight bounds."""
    planner = Planner(plain(0.1), (-60, -65, 60, 65))

    def batch() -> list[tuple[Route, RouteStats]]:
        """Generate three comparable paths from the same seed."""
        return list(planner.generate(3, 100, 100, seed=10, max_attempts=30))

    first, again = batch(), batch()
    assert len(first) == len(again) == 3
    assert planner.attempts == len(first) + sum(planner.rejected.values())
    assert len({tuple(stats["start"]) for _, stats in first}) == 3
    for (r, stats), (copy, other) in zip(first, again):
        assert stats == other
        json.dumps(stats, allow_nan=False)
        for k in r:
            np.testing.assert_array_equal(r[k], copy[k])
        xy = np.column_stack((r["x"], r["y"]))
        assert np.linalg.norm(xy[-1] - xy[0]) == pytest.approx(100.0)
        assert np.all(np.abs(xy) + 1.94 < [60, 65])
        assert stats["max_slope_deg"] == pytest.approx(np.rad2deg(np.arctan(0.1)))
        np.testing.assert_allclose(r["z"], 0.1 * r["x"])
        assert stats["min_turn_radius_m"] is None
        assert stats["min_clearance_m"] is None
        assert stats["straight_intrusions"] == 0


def test_obstacle_avoidance_checks_whole_segments() -> None:
    """Check clearance along each segment and bound steering curvature."""

    class Field(Terrain):
        """Place rock and crater pairs just above and below the hazard thresholds."""

        def _background(self, i: int, j: int) -> tuple[tuple[float, float, float, int, None], ...]:
            if (i, j) == (-1, 0):
                return ((-1, 7, 0.25, 4, None), (-1, 5, 0.249, 5, None))
            return ()

        def _craters(self, i: int, j: int) -> tuple[Crater, ...]:
            if (i, j) == (0, -1):
                return (Crater(1, -7, 2.5, 0, 0.1, 99), Crater(0, -1, 2.4, 0, 0.1, 100))
            return ()

    p = Planner(Field(lambda x, y: 0.0, roughness=0), (-22, -30, 22, 30))
    np.testing.assert_array_equal(p.rocks, [[-1, 7, 0.25]])
    np.testing.assert_array_equal(p.craters, [[1, -7, 2.5]])
    start, end = np.array([-4.0, 24.0]), np.array([4.0, -24.0])
    planned = p._plan(start, end)
    assert not isinstance(planned, str)
    r, stats = planned
    assert stats["min_turn_radius_m"] is not None
    assert stats["min_clearance_m"] is not None
    assert stats["straight_intrusions"] == 2
    assert stats["min_turn_radius_m"] >= 6 - 1e-9
    assert stats["horizontal_length_m"] > np.linalg.norm(end - start)
    assert stats["min_clearance_m"] >= 0.15
    xy = np.column_stack((r["x"], r["y"]))
    np.testing.assert_array_equal(xy[[0, -1]], [start, end])
    d = np.diff(xy, axis=0)
    assert np.max(np.linalg.norm(d, axis=1)) <= 0.025
    assert np.all(np.diff(r["s"]) > 0)
    tangent = np.column_stack((np.cos(r["heading"]), np.sin(r["heading"])))
    np.testing.assert_allclose(d / np.diff(r["s"])[:, None], tangent[:-1], atol=0.0022)

    for x, y, diameter in p.hazards:
        rel = [x, y] - xy[:-1]
        frac = np.clip(np.sum(rel * d, axis=1) / np.sum(d * d, axis=1), 0, 1)
        distance = np.linalg.norm(rel - frac[:, None] * d, axis=1)
        assert np.min(distance) - 1.94 - diameter / 2 >= stats["min_clearance_m"] - 1e-10


def test_attempt_limit_and_invalid_constraints() -> None:
    """Stop at the attempt budget and reject impossible planning inputs."""
    p = Planner(plain(0.5), (-20, -20, 20, 20), max_slope_deg=10)
    with pytest.raises(RuntimeError, match="0/1 routes after 4 attempts"):
        list(p.generate(1, 2, 6, 12, 4))
    assert p.rejected == {"no_path": 4}
    for lo, hi in [(0, 1), (10, 5), (1, np.inf), (100, 100)]:
        with pytest.raises(ValueError):
            list(p.generate(1, lo, hi, 12, 4))
    with pytest.raises(ValueError):
        Planner(plain(), (5, 5, 0, 0))
    with pytest.raises(ValueError):
        Planner(plain(), (0, 0, 8, 8), max_slope_deg=95)


def test_range_and_short_routes() -> None:
    """Sample distinct short route lengths within the requested interval."""
    p = Planner(plain(), (-20, -20, 20, 20))
    routes = list(p.generate(4, 1, 2, 15, 4))
    lengths = [m["straight_length_m"] for _, m in routes]
    assert len(set(lengths)) == 4
    assert 1 <= min(lengths) < max(lengths) <= 2
