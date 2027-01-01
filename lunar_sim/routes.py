"""Smooth waypoint pairs using the traverse planner in a local chord-aligned frame."""

from __future__ import annotations

import ctypes as ct
import math
import warnings
from collections import Counter
from collections.abc import Callable, Iterator
from functools import lru_cache
from typing import TypedDict

import numpy as np
from numpy.typing import ArrayLike, NDArray
from scipy.interpolate import BSpline
from scipy.ndimage import gaussian_filter, map_coordinates

# SciPy exports this Cython class via a star import without a stub.
from scipy.spatial import cKDTree  # ty: ignore[missing-module-member]

from .obj_writer import _path
from .terrain import FIXED_DIAMETER, Terrain

FloatArray = NDArray[np.float64]
IndexArray = NDArray[np.int32]
Route = dict[str, FloatArray]


class RouteStats(TypedDict):
    """Waypoint coordinates, lengths and safety checks for one accepted route."""

    start: list[float]
    end: list[float]
    straight_length_m: float
    horizontal_length_m: float
    min_turn_radius_m: float | None
    max_slope_deg: float
    min_clearance_m: float | None
    planned_intrusions: int
    straight_intrusions: int


ROVER = 1.94  # bounding disk radius, metres
CRATER_D = 2.5
MIN_CLEARANCE = 0.15
PAD = 0.30
MAX_GAP = 0.025
MIN_RADIUS = 6.0
STEP = 3.0
DY = 0.25
Y = np.arange(-21, 21 + DY, DY)
M = np.arange(-14, 15)  # lateral change in cells per knot
DM = np.arange(-6, 7)  # second difference in cells


@lru_cache(maxsize=1)
def _native_step() -> Callable[..., int] | None:
    """Load the optional route reducer once, falling back for Python-only installs."""
    path = _path("LunarRoute")
    if not path.is_file():
        return None
    try:
        step = ct.CDLL(str(path)).lunar_route_step_v1
    except (OSError, AttributeError) as error:
        warnings.warn(f"Falling back to NumPy route search: {error}", RuntimeWarning, stacklevel=2)
        return None
    flags = ("C_CONTIGUOUS", "ALIGNED")
    grid = np.ctypeslib.ndpointer(np.float64, ndim=2, flags=flags)
    step.argtypes = [
        ct.c_size_t,
        ct.c_size_t,
        ct.c_size_t,
        ct.c_size_t,
        np.ctypeslib.ndpointer(np.int32, ndim=3, flags=flags),
        np.ctypeslib.ndpointer(np.float64, ndim=3, flags=flags),
        np.ctypeslib.ndpointer(np.int32, ndim=4, flags=flags),
        grid,
        grid,
        grid,
        np.ctypeslib.ndpointer(np.int32, ndim=2, flags=flags),
    ]
    step.restype = ct.c_int
    return step


def _choose_step(distance: float) -> Callable[..., int] | None:
    """Keep long chords on NumPy because their full planner timings varied."""
    # Allow for roundoff when the requested 100 m chord is rotated into ENU.
    if distance > 100.0 and not math.isclose(distance, 100.0, rel_tol=0.0, abs_tol=1e-10):
        return None
    return _native_step()


@lru_cache(maxsize=1)
def _stencil(y0: float) -> tuple[IndexArray, FloatArray, FloatArray, IndexArray]:
    """Reuse the same predecessor, penalty and spline tables across all routes."""
    j, k, change = np.ix_(np.arange(len(Y)), np.arange(len(M)), np.arange(len(DM)))
    m, a = M[k], DM[change]
    prev_k = k + a
    incoming = m + a
    prev_j = j - incoming
    valid = (prev_j >= 0) & (prev_j < len(Y)) & (prev_k >= 0) & (prev_k < len(M))
    prev = np.ravel_multi_index((prev_j, prev_k), (len(Y), len(M)), mode="clip").astype("i")
    penalty = np.where(valid, 0.02 * m**2 + 0.165 * a**2, np.inf)
    # A zero second difference puts the interpolated endpoint exactly
    # on its control, with the endpoint tangent still free to turn.
    endpoint = np.where((Y[j] == 0) & (a == 0), penalty, np.inf)

    # Approximate the adjacent half-spans with a linear continuation of the
    # known three controls. The exact spline is checked after backtracking.
    samples = []
    for it in range(-6, 7):
        t = it / 12
        factor = (1 + t) ** 3 / 6 if t <= 0 else (1 + 3 * t + 3 * t**2 - t**3) / 6
        dy = t * incoming - a * factor
        q = np.rint(((Y[j] - y0) / DY + dy) * 2).astype("i")
        samples.append(q)
    return prev, penalty, endpoint, np.stack(samples)


def _search(
    cost: FloatArray, n: int, y0: float, *, step: Callable[..., int] | None = None
) -> FloatArray | None:
    """Minimise cost over lateral position, outgoing increment and change in increment."""
    if cost.ndim != 2 or len(cost) != 12 * n + 1 or n < 1:
        raise ValueError("Expected 12 cost intervals per spline span")
    prev, penalty, endpoint, samples = _stencil(y0)
    # Pad the first and last half-spans with zero costs. Each row shared
    # by two adjacent spans contributes half its cost to each.
    padded = np.pad(np.ascontiguousarray(cost, dtype=float), ((6, 6), (0, 0)))
    padded[::12] *= 0.5
    history = np.empty((n + 1, len(Y), len(M)), dtype="i")
    total = np.zeros((len(Y), len(M)))
    for i, layer in enumerate(history):
        bias = endpoint if i in (0, n) else penalty
        rows = padded[i * 12 : i * 12 + 13]
        if step is None:
            values = total.ravel()[prev] + bias
            for row, q in zip(rows, samples):
                values += row[q]
            total = values.min(axis=-1)
            layer[:] = values.argmin(axis=-1)
        else:
            nxt = np.empty_like(total)
            if step(
                total.size,
                len(DM),
                len(samples),
                rows.shape[1],
                prev,
                bias,
                samples,
                rows,
                total,
                nxt,
                layer,
            ):
                raise ValueError("Route sample outside cost grid")
            total = nxt
        if not np.any(np.isfinite(total)):
            return None
    j, k = np.unravel_index(np.argmin(total), total.shape)
    p = [Y[j] + DY * M[k]]
    for layer in reversed(history):
        p.append(Y[j])
        k = k + DM[layer[j, k]]
        j -= M[k]
    p.append(Y[j])
    return np.array(p[::-1])


def _sample(controls: FloatArray, start: FloatArray, end: FloatArray, frame: FloatArray) -> Route:
    n = len(controls) - 3
    d = np.linalg.norm(end - start)
    # Knot spacing h >= 3 m keeps |y''| <= 6 * 0.25 / h² <= 1/6.
    # A shorter chord has one span, hence is straight by the endpoint constraints.
    spline = BSpline(d * np.arange(-3, n + 4) / n, controls, 3)
    x = np.linspace(0, d, math.ceil(d / 0.005) + 1)
    length = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(spline(x))))]
    s = np.linspace(0, length[-1], math.ceil(length[-1] / (MAX_GAP * 0.999)) + 1)
    x = np.interp(s, length, x)
    slope = spline(x, 1)
    xy = start + np.column_stack((x, spline(x))) @ frame
    xy[[0, -1]] = start, end
    return {
        "x": xy[:, 0],
        "y": xy[:, 1],
        "s": s,
        "heading": math.atan2(frame[0, 1], frame[0, 0]) + np.arctan(slope),
        "curvature": spline(x, 2) / (1 + slope**2) ** 1.5,
    }


class Planner:
    """Reusable terrain and hazard index for a rectangle in local ENU metres."""

    def __init__(self, terrain: Terrain, bounds: ArrayLike, max_slope_deg: float = 25) -> None:
        self.terrain = terrain
        self.bounds = np.asarray(bounds, float)
        if self.bounds.shape != (4,) or not np.isfinite(self.bounds).all():
            raise ValueError("bounds must contain four finite ENU coordinates")
        self.lo, self.hi = self.bounds.reshape((2, 2))
        if np.any(self.hi - self.lo <= 2 * (ROVER + PAD)):
            raise ValueError("area too narrow for rover and safety margin")
        if not 0 < max_slope_deg < 90:
            raise ValueError("max_slope_deg must be between 0 and 90")
        self.max_slope_deg = max_slope_deg
        self.attempts = 0
        self.rejected: Counter[str] = Counter()

        # Include hazards whose centres are just outside the requested box.
        halo = max(terrain.max_crater / 2, 1.0) + ROVER + PAD
        box = (*(self.lo - halo), *(self.hi + halo))
        rocks = terrain.rocks(*box, min_size=FIXED_DIAMETER)
        craters = (c for c in terrain.craters(*box) if c.diameter >= CRATER_D)
        self.rocks, self.craters = [
            np.array([(r.x, r.y, r.diameter) for r in objects], dtype=float).reshape(-1, 3)
            for objects in (rocks, craters)
        ]
        self.hazards = np.vstack((self.rocks, self.craters))

        # Sample in strips to bound DEM memory, then smooth the complete grid
        # with a 0.325 m Gaussian in both directions to avoid strip seams.
        self.origin = self.lo - 2
        x, y = [np.arange(a, b + 2 + DY, DY) for a, b in zip(self.origin, self.hi)]
        z = np.empty((len(x), len(y)))
        for i in range(0, len(x), 128):
            z[i : i + 128] = terrain.height(x[i : i + 128, None], y[None, :])
        self.slope = np.hypot(*np.gradient(gaussian_filter(z, 1.3), DY))

    def _grade(self, xy: FloatArray) -> FloatArray:
        return map_coordinates(
            self.slope, np.moveaxis((xy - self.origin) / DY, -1, 0), order=1, mode="nearest"
        )

    def _cost(
        self, start: FloatArray, frame: FloatArray, d: float, n: int
    ) -> tuple[FloatArray, float]:
        xs = np.linspace(0, d, 12 * n + 1)
        ys = np.arange(-26, 26.01, DY / 2)
        x, y = np.meshgrid(xs, ys, indexing="ij")
        world = start + np.stack((x, y), axis=-1) @ frame
        grade = self._grade(world)
        cost = 0.008 * y**2 + 5 * grade**2
        distance = np.full(x.shape, 6.0)
        local = (self.hazards[:, :2] - start) @ frame.T
        radii = self.hazards[:, 2] / 2
        near = (local[:, 0] > -6 - radii) & (local[:, 0] < d + 6 + radii)
        near &= np.abs(local[:, 1]) < 32 + radii
        for (a, b), radius in zip(local[near], radii[near]):
            r = 6 + radius
            sl = slice(*xs.searchsorted([a - r, a + r])), slice(*ys.searchsorted([b - r, b + r]))
            np.minimum(distance[sl], np.hypot(x[sl] - a, y[sl] - b) - radius, out=distance[sl])
        cost += 0.20 * np.maximum(4 - distance, 0) ** 2
        outside = np.any(np.minimum(world - self.lo, self.hi - world) < ROVER + PAD, axis=-1)
        steep = grade > np.tan(np.deg2rad(self.max_slope_deg))
        cost[(distance < ROVER + PAD) | steep | outside] = np.inf
        return cost, ys[0]

    def _assess(self, route: Route) -> RouteStats | str:
        points = np.column_stack((route["x"], route["y"]))
        gaps = np.linalg.norm(np.diff(points, axis=0), axis=1)
        if gaps.max() > MAX_GAP or not np.isfinite(points).all():
            return "sampling"
        if np.minimum(points - self.lo, self.hi - points).min() < ROVER + MIN_CLEARANCE:
            return "boundary"
        grade = np.max(np.rad2deg(np.arctan(self._grade(points))))
        if not np.isfinite(grade) or grade > self.max_slope_deg:
            return "slope"
        curvature = np.max(np.abs(route["curvature"]))
        if curvature > 1 / MIN_RADIUS + 1e-10:
            return "curvature"

        # Every point on the polyline lies within half a sample gap of a
        # sample. Deduct that distance for a conservative clearance estimate.
        centres = self.hazards[:, :2]
        exclusion = ROVER + self.hazards[:, 2] / 2
        near, _ = cKDTree(points).query(centres)
        clearance = (near - exclusion - MAX_GAP / 2).min(initial=np.inf)
        if clearance < MIN_CLEARANCE:
            return "clearance"
        start, end = points[[0, -1]]
        rel, delta = centres - start, end - start
        t = np.clip((rel @ delta) / (delta @ delta), 0, 1)
        direct = np.linalg.norm(rel - t[:, None] * delta, axis=1)
        return {
            "start": start.tolist(),
            "end": end.tolist(),
            "straight_length_m": float(np.linalg.norm(delta)),
            "horizontal_length_m": float(route["s"][-1]),
            "min_turn_radius_m": float(1 / curvature) if curvature > 1e-12 else None,
            "max_slope_deg": float(grade),
            "min_clearance_m": float(clearance) if len(near) else None,
            "planned_intrusions": int(np.sum(near <= exclusion + gaps.max() / 2)),
            "straight_intrusions": int(np.sum(direct <= exclusion)),
        }

    def _plan(self, start: FloatArray, end: FloatArray) -> tuple[Route, RouteStats] | str:
        d = np.linalg.norm(end - start)
        ux, uy = (end - start) / d
        frame = np.array([[ux, uy], [-uy, ux]], dtype=float)
        ends = np.array([start, end])
        separation = np.linalg.norm(ends[:, None] - self.hazards[:, :2], axis=-1)
        if np.any(separation < ROVER + PAD + self.hazards[:, 2] / 2):
            return "endpoint"
        n = max(1, int(d / STEP))
        cost, y0 = self._cost(start, frame, d, n)
        controls = _search(cost, n, y0, step=_choose_step(float(d)))
        if controls is None:
            return "no_path"
        route = _sample(controls, start, end, frame)
        stats = self._assess(route)
        if isinstance(stats, str):
            return stats
        route["z"] = self.terrain.height(route["x"], route["y"])
        if not np.isfinite(route["z"]).all():
            return "elevation"
        return route, stats

    def generate(
        self, count: int, min_distance: float, max_distance: float, seed: int, max_attempts: int
    ) -> Iterator[tuple[Route, RouteStats]]:
        """Draw a uniform distance and bearing, then a fitting start. Retry invalid pairs."""
        lo, hi = self.lo + ROVER + PAD, self.hi - ROVER - PAD
        if count <= 0 or max_attempts < count:
            raise ValueError("require 0 < count <= max_attempts")
        if not (0 < min_distance <= max_distance < math.inf):
            raise ValueError("require finite 0 < min_distance <= max_distance")
        if min_distance >= np.linalg.norm(hi - lo):
            raise ValueError("minimum waypoint distance does not fit the area")
        self.attempts = 0
        self.rejected.clear()
        rng = np.random.default_rng(seed)
        accepted = 0
        while self.attempts < max_attempts:
            self.attempts += 1
            d = rng.uniform(min_distance, max_distance)
            angle = rng.uniform(-np.pi, np.pi)
            delta = d * np.array([np.cos(angle), np.sin(angle)])
            low, high = np.maximum(lo, lo - delta), np.minimum(hi, hi - delta)
            if np.any(low >= high):
                self.rejected["extent"] += 1
                continue
            start = rng.uniform(low, high)
            result = self._plan(start, start + delta)
            if isinstance(result, str):
                self.rejected[result] += 1
                continue
            accepted += 1
            yield result
            if accepted == count:
                return
        raise RuntimeError(
            f"Found {accepted}/{count} routes after {max_attempts} attempts. "
            f"Rejected: {dict(self.rejected)}"
        )
