"""Offline articulated motion and ideal inertial measurements in rover coordinates."""

from collections.abc import Callable

import numpy as np
import pytest

from lunar_sim.drive_state import generate_motion
from lunar_sim.rover import Rover
from lunar_sim.terrain import Terrain


def line() -> dict[str, np.ndarray]:
    """Return a ten-metre straight route with uniform station spacing."""
    s = np.linspace(0, 10, 401)
    return {"s": s, "x": s, "y": s * 0, "heading": s * 0, "curvature": s * 0}


def states(
    route: dict[str, np.ndarray],
    ground: Callable[[np.ndarray, np.ndarray], float | np.ndarray] = lambda x, y: 0.0,
) -> list[
    tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, dict[str, float], dict[str, float]]
]:
    """Sample rover motion at 20 Hz on a prescribed height field."""
    t = Terrain(ground, crater_density=0, roughness=0)
    return list(generate_motion(route, t, Rover(), speed=1, hz=20))


def test_level_run_and_rest() -> None:
    """Check the speed ramps, wheel travel and gravity at each stop."""
    samples = states(line())
    np.testing.assert_allclose(np.diff([t[0] for t in samples]), 1 / 20)
    xyz = np.array([s[1][:3, 3] for s in samples])
    np.testing.assert_allclose(xyz[[0, -1], 0], [0, 10])
    np.testing.assert_allclose(xyz[:, 2], 0.90)
    assert np.all(np.diff(xyz[:, 0]) >= 0)
    assert np.max(np.diff(xyz[:, 0])) <= 1 / 20 + 1e-12
    for _, _, vel, gyro, force, positions, rates in [samples[0], samples[-1]]:
        np.testing.assert_allclose(
            [vel, gyro, force], [[0, 0, 0], [0, 0, 0], [0, 0, 1.62]], atol=1e-9
        )
        np.testing.assert_allclose(list(rates.values()), 0)
    np.testing.assert_allclose(samples[15][4][0], 0.375, atol=1e-3)
    np.testing.assert_allclose(samples[-16][4][0], -0.375, atol=1e-3)
    rover = Rover()
    assert set(positions) == {
        j.get("name") for j in rover.description.findall("joint") if j.get("type") != "fixed"
    }
    for wheel in rover.wheels:
        assert positions[wheel + "_joint"] == pytest.approx(10 / 0.26)


def test_body_and_imu_follow_plane() -> None:
    """Align the body normal and inertial measurements with a tilted plane."""
    samples = states(line(), lambda x, y: 0.15 * x - 0.1 * y)
    _, pose, vel, omega, force, joints, _ = samples[len(samples) // 2]
    normal = np.array([-0.15, 0.1, 1.0])
    normal /= np.linalg.norm(normal)
    np.testing.assert_allclose(pose[:3, 2], normal, atol=1e-5)
    assert pose[:3, 3] @ normal == pytest.approx(0.9, abs=1e-5)
    np.testing.assert_allclose(pose[:3, :3] @ force, [0, 0, 1.62], atol=1e-6)
    np.testing.assert_allclose(pose[:3, :3] @ vel, [1, 0, 0.15], atol=1e-6)
    np.testing.assert_allclose(omega, 0, atol=1e-7)
    assert abs(joints["rocker_left_joint"]) < 1e-5


def test_turn_through_pi() -> None:
    """Keep yaw rate continuous across the wrap and steer into the curve."""
    route = line()
    theta = route["s"] / 10 + np.pi - 0.5
    route.update(
        x=10 * np.sin(theta),
        y=-10 * np.cos(theta),
        heading=np.angle(np.exp(1j * theta)),
        curvature=np.full_like(theta, 0.1),
    )
    samples = states(route)
    assert np.max(np.abs([s[3] for s in samples])) < 0.101
    _, _, _, gyro, force, joints, rates = samples[len(samples) // 2]
    np.testing.assert_allclose(gyro, [0, 0, 0.1], atol=1e-7)
    np.testing.assert_allclose(force, [0, 0.1, 1.62], atol=1e-4)
    assert joints["front_left_steer_joint"] > joints["front_right_steer_joint"] > 0
    assert joints["front_left_steer_joint"] == pytest.approx(-joints["rear_left_steer_joint"])
    assert rates["middle_right_wheel_joint"] > rates["middle_left_wheel_joint"] > 0


def test_one_sided_bump() -> None:
    """Check opposite rocker motion when the left wheels climb a bump."""
    samples = states(line(), lambda x, y: 0.12 * np.exp(-(((x - 5) / 0.45) ** 2)) * (y > 0))
    left = np.array([s[5]["rocker_left_joint"] for s in samples])
    right = np.array([s[5]["rocker_right_joint"] for s in samples])
    np.testing.assert_allclose(left, -right)
    assert np.max(np.abs(left)) > 0.025
    assert np.max(np.abs([s[5]["bogie_left_joint"] for s in samples])) > 0.08


def test_short_drive_has_no_instantaneous_cruise_jump() -> None:
    """Limit acceleration on routes too short for the requested cruise speed."""
    run = {k: v[:41] for k, v in line().items()}
    motion = states(run)
    assert motion[-1][1][0, 3] == pytest.approx(1.0)
    assert max(np.abs([v[4][0] for v in motion])) <= 0.5
    assert min(v[2][0] for v in motion) >= 0
