"""Check the optional planner kernel against the reference NumPy search."""

from pathlib import Path

import numpy as np
import pytest

from lunar_sim import routes


def test_route_search_without_build(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep the original tie break for a symmetric, non-traversable strip."""
    monkeypatch.setattr(routes, "_path", lambda name: tmp_path / name)
    routes._native_step.cache_clear()
    try:
        assert routes._choose_step(50.0) is None
        cost = np.zeros((12 * 16 + 1, 417))
        cost[12 * 8, 200:217] = np.inf
        controls = routes._search(cost, 16, -26.0)
        # Exact control positions from the pre-acceleration solver.
        edge = np.arange(-0.25, 1.25, 0.25)
        np.testing.assert_array_equal(controls, np.r_[edge, np.full(7, 1.25), edge[::-1]])
    finally:
        routes._native_step.cache_clear()


@pytest.mark.parametrize("kind", ["open", "rough", "detour", "blocked"])
def test_search_matches_numpy(kind: str) -> None:
    """Compare exact controls and no-path decisions, including noncontiguous input."""
    if routes._native_step() is None:
        pytest.skip("Build the LunarRoute CMake target for native parity")
    spans = 33
    cost = np.zeros((12 * spans + 1, 834))[:, ::2]
    if kind == "rough":
        cost[:] = np.random.default_rng(42).random(cost.shape)
    elif kind == "detour":
        cost[6 * spans, 200:217] = np.inf
    elif kind == "blocked":
        cost[6 * spans] = np.inf
    original = cost.copy()
    step = routes._choose_step(100.0)
    assert step is not None
    actual = routes._search(cost, spans, -26.0, step=step)
    expected = routes._search(cost, spans, -26.0)
    np.testing.assert_array_equal(cost, original)
    assert (actual is None) == (kind == "blocked")
    np.testing.assert_array_equal(actual, expected)


def test_search_input_dimensions() -> None:
    """Reject truncated cost rows before passing memory to a native routine."""
    with pytest.raises(ValueError, match="intervals"):
        routes._search(np.zeros((12, 417)), 1, -26.0)
    if routes._native_step() is not None:
        with pytest.raises(ValueError, match="outside cost grid"):
            routes._search(np.zeros((397, 12)), 33, -26.0, step=routes._choose_step(100.0))


@pytest.mark.parametrize("distance", [100.1, 150.0])
def test_long_chords_stay_on_numpy(distance: float, monkeypatch: pytest.MonkeyPatch) -> None:
    """Check the true chord length even when 100 and 100.1 m share the same span count."""
    terrain = routes.Terrain(lambda x, y: 0.02 * x, crater_density=0, rock_density=0, roughness=0)
    planner = routes.Planner(terrain, (-100, -35, 100, 35))
    start = np.array([-distance / 2, 0.0])
    monkeypatch.setattr(routes, "_native_step", lambda: pytest.fail("unexpected native step"))
    result = planner._plan(start, -start)
    assert not isinstance(result, str)
    assert result[1]["straight_length_m"] == pytest.approx(distance)
