"""Kinematic rover and ideal inertial state on an ENU route, for ROS 2 recording."""

from __future__ import annotations

from collections.abc import Iterator
from math import ceil

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from .rover import Rover
from .terrain import Terrain


def _time_grid(length: float, speed: float, hz: int) -> tuple[np.ndarray, np.ndarray]:
    """Cubic velocity ramps at either end, with continuous zero acceleration at rest."""
    if not np.all(np.isfinite([length, speed, hz])) or min(length, speed, hz) <= 0:
        raise ValueError("route length, speed and motion rate must be finite and positive")
    # Aim for at most 0.5 m/s² peak tangential acceleration. On short drives
    # reduce the cruise speed. Round the duration up to end on a sample.
    ramp = min(3 * speed, np.sqrt(3 * length))
    steps = max(4, ceil((max(length / speed, ramp) + ramp) * hz))
    t = np.arange(steps + 1) / hz
    v = length / (t[-1] - ramp)
    time = np.minimum(t, t[-1] - t)
    u = np.minimum(time / ramp, 1)
    s = v * np.where(time < ramp, ramp * u**3 * (1 - 0.5 * u), time - ramp / 2)
    return t, np.where(t <= t[-1] / 2, s, length - s)


def _rotate_y(points: np.ndarray, angles: np.ndarray) -> np.ndarray:
    c, s = np.cos(angles), np.sin(angles)
    x, y, z = np.moveaxis(points, -1, 0)
    return np.stack((c * x + s * z, np.broadcast_to(y, c.shape), c * z - s * x), axis=-1)


class _Suspension:
    """Forward kinematics and neutral height Jacobian of the six-wheel rocker-bogie."""

    def __init__(self, rover: Rover) -> None:
        self.wheels = list(rover.wheels)
        self.radius = np.array([float(w["radius"]) for w in rover.wheels.values()])
        self.neutral = np.array([rover.frames[w][:3, 3] for w in self.wheels])
        sides = [w.split("_")[1] for w in self.wheels]
        self.left = np.array([side == "left" for side in sides])
        self.sign = np.where(self.left, 1, -1)
        self.roots = np.array([rover.frames["rocker_" + s][:3, 3] for s in sides])
        pivots = np.array([rover.frames["bogie_" + s][:3, 3] for s in sides])
        # Front axles are attached directly to the rocker.
        front = [w.startswith("front_") for w in self.wheels]
        pivots[front] = self.neutral[front]
        self.bogie_arm = self.neutral - pivots
        self.rocker_arm = pivots - self.roots
        x, y = self.neutral.T[:2]
        dz = -self.bogie_arm[:, 0]
        # State = heave, roll, pitch, differential rocker, left & right bogies.
        jac = np.column_stack(
            (
                np.ones(6),
                y,
                -x,
                (self.roots[:, 0] - x) * self.sign,
                dz * self.left,
                dz * ~self.left,
            )
        )
        self.inverse = np.linalg.inv(jac)

    def geometry(self, yaw: np.ndarray, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Compute body orientations and rotated wheel offsets along the route."""
        rot = Rotation.from_euler("xyz", np.column_stack([q[:, 1:3], yaw])).as_matrix()
        bogie = np.where(self.left, q[:, 4:5], q[:, 5:6])
        arm = self.rocker_arm + _rotate_y(self.bogie_arm, bogie)
        hubs = self.roots + _rotate_y(arm, q[:, 3:4] * self.sign)
        return rot, hubs @ rot.transpose(0, 2, 1)

    def fit(
        self, route: dict[str, np.ndarray], stations: np.ndarray, terrain: Terrain
    ) -> np.ndarray:
        # Fit in space, independent of the requested sensor rate. Low-pass
        # along each tire path to approximate a finite contact patch.
        """Solve suspension deflection at each station using terrain under all six tires."""
        s = route["s"]
        grid = np.linspace(0, s[-1], max(5, 1 + ceil(s[-1] / 0.05)))
        sigma = min(0.13 / grid[1], 0.25 * (len(grid) - 1))
        x, y = (np.interp(grid, s, route[k]) for k in ("x", "y"))
        yaw = np.interp(grid, s, np.unwrap(route["heading"]))
        q = np.zeros((len(grid), 6))
        for _ in range(3):
            rot, hubs = self.geometry(yaw, q)
            # Sample beneath the tire along body down, correcting the
            # horizontal support locations as the articulated geometry tilts.
            feet = hubs - rot[:, None, :, 2] * self.radius[:, None]
            heights = terrain.height(x[:, None] + feet[:, :, 0], y[:, None] + feet[:, :, 1])
            pad = ceil(4 * sigma)
            padded = np.pad(heights, ((pad, pad), (0, 0)), "reflect", reflect_type="odd")
            smooth = gaussian_filter1d(padded, sigma, axis=0)[pad:-pad]
            residual = smooth - (feet[:, :, 2] + q[:, :1])
            q += residual @ self.inverse.T
            np.clip(q[:, 3:], -0.78, 0.78, out=q[:, 3:])
        state = CubicSpline(grid, q)(stations)
        np.clip(state[:, 3:], -0.78, 0.78, out=state[:, 3:])
        return state


def generate_motion(
    route: dict[str, np.ndarray], terrain: Terrain, rover: Rover, speed: float, hz: int
) -> Iterator[
    tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, dict[str, float], dict[str, float]]
]:
    """Yield time, ENU-from-base pose, base velocity, gyro, specific force, joints and rates.

    Speed is horizontal m/s and hz is the common pose, joint and inertial rate.
    The rover follows the planned centreline without slip dynamics. The IMU is
    ideal and colocated with base_link. All angular quantities use radians.
    """
    s = route["s"]
    t, stations = _time_grid(s[-1], speed, hz)
    model = _Suspension(rover)
    q = model.fit(route, stations, terrain)
    yaw = np.interp(stations, s, np.unwrap(route["heading"]))
    kappa = np.interp(stations, s, route["curvature"])
    rot, hubs = model.geometry(yaw, q)
    pose = np.broadcast_to(np.eye(4), (len(t), 4, 4)).copy()
    pose[:, :3, :3] = rot
    xyz = pose[:, :3, 3]
    xyz[:, 0] = CubicSpline(s, route["x"])(stations)
    xyz[:, 1] = CubicSpline(s, route["y"])(stations)
    xyz[:, 2] = q[:, 0]
    hubs += xyz[:, None, :]

    joints = {
        "rocker_left_joint": q[:, 3],
        "rocker_right_joint": -q[:, 3],
        "bogie_left_joint": q[:, 4],
        "bogie_right_joint": q[:, 5],
        "mast_yaw_joint": np.zeros_like(t),
        "head_pitch_joint": np.zeros_like(t),
    }
    for i, wheel in enumerate(model.wheels):
        x, y = model.neutral[i, :2]
        if not wheel.startswith("middle_"):
            name = wheel.removesuffix("_wheel") + "_steer_joint"
            joints[name] = np.arctan2(x * kappa, 1 - y * kappa)
        travel = np.linalg.norm(np.diff(hubs[:, i], axis=0), axis=1)
        joints[wheel + "_joint"] = np.r_[0, np.cumsum(travel) / model.radius[i]]

    # Differentiate in inertial coordinates before projecting into base_link.
    world_vel = np.gradient(xyz, axis=0) * hz
    world_vel[[0, -1]] = 0
    force = np.gradient(world_vel, axis=0) * hz
    force[[0, -1]] = 0
    force[:, 2] += 1.62
    velocity = np.einsum("nji,nj->ni", rot, world_vel)
    specific = np.einsum("nji,nj->ni", rot, force)
    step = Rotation.from_matrix(rot[:-1].transpose(0, 2, 1) @ rot[1:]).as_rotvec()
    gyro = np.zeros_like(xyz)
    gyro[1:-1] = (step[:-1] + step[1:]) * (hz / 2)
    angles = np.column_stack(list(joints.values()))
    rates = np.gradient(angles, axis=0) * hz
    rates[[0, -1]] = 0
    for i, time in enumerate(t):
        yield (
            float(time),
            pose[i],
            velocity[i],
            gyro[i],
            specific[i],
            dict(zip(joints, angles[i].tolist())),
            dict(zip(joints, rates[i].tolist())),
        )
