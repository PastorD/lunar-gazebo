"""Deterministic crater lifetimes and rock coefficients for the browser previews."""

import math

import numpy as np

from lunar_sim.terrain import _generator, lifetime_myr


def crater_lifetimes() -> dict[int, float]:
    """Retention times keyed by slider diameter in decimetres.

    Reusing the simulator's float at a half-frame age avoids different rounding
    decisions caused by even a one-ULP difference in log or exp across runtimes.
    """
    return {i: lifetime_myr(i / 10) for i in range(5, 121)}


def rock_pack(seed: int) -> dict[str, float | list[list[float]]]:
    """Match the draw order in terrain._boulder, omitting the final texture offset.

    The browser computes the surface from these random coefficients. No mesh
    positions or model-specific fracture results need to be sent to the page.
    """
    rng = _generator(seed)
    power = rng.uniform(2.4, 5.0)
    cuts = rng.normal(size=(8, 3))
    cuts /= np.linalg.norm(cuts, axis=1, keepdims=True)
    offsets = rng.uniform(0.66, 1.0, size=8)
    axes = rng.normal(size=(6, 3))
    axes *= np.array([4, 6, 9, 13, 18, 24])[:, None] / np.linalg.norm(axes, axis=1, keepdims=True)
    phases = rng.uniform(0, 2 * math.pi, 6)
    return {
        "power": power,
        "cuts": np.column_stack((cuts, offsets)).round(10).tolist(),
        "waves": np.column_stack((axes, phases)).round(10).tolist(),
        "aspect": rng.uniform(0.63, 0.97),
        "angle": rng.uniform(0, 2 * math.pi),
        "exposure": float(np.clip(rng.normal(0.46, 0.18), 0.19, 0.89)),
    }
