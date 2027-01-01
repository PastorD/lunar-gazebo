"""Vectorized, single-band direct solar radiance factors (I/F = πL/E_sun).

Inputs use the same frame and point away from the surface. Geometry, units,
references, fit domains and camera integration are in docs/photometry.md.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite, pi, radians, sqrt, tan

import numpy as np
from numpy.typing import ArrayLike

MODELS = ("lambert", "lommel_seeliger", "lroc4", "lroc7", "shkuratov", "hapke")
_EPS = 1e-12
_NORMAL_ALBEDO = 0.12  # Engineering reference for the two fast models.


@dataclass(frozen=True)
class HapkeParameters:
    """Visible highland proxy, Kloos (2021), Table 3.1. c uses [-1, 1]."""

    w: float = 0.35
    b: float = 0.24
    c: float = 0.35
    b0: float = 1.75
    h: float = 0.08
    roughness_deg: float = 23.4

    def __post_init__(self) -> None:
        if not (0 <= self.w <= 1 and 0 <= self.b < 1 and -1 <= self.c <= 1):
            raise ValueError("Invalid Hapke albedo or phase parameters")
        if not (
            0 <= self.roughness_deg < 90
            and self.h > 0
            and self.b0 >= 0
            and isfinite(self.h)
            and isfinite(self.b0)
        ):
            raise ValueError("Invalid Hapke opposition or roughness parameters")


@dataclass(frozen=True)
class ShkuratovParameters:
    """Akimov disk and double exponential. Both phase slopes use radians."""

    # Visible proxy fitted to the Hapke preset on the bisector, g=0..120°.
    normal_albedo: float = 0.2069020464
    nu: float = 0.52
    mu1: float = 8.81182507
    mu2: float = 0.68551902
    m: float = 2.18475704

    @classmethod
    def lola_1064(cls, normal_albedo: float) -> ShkuratovParameters:
        """Walker et al. (2024), Table 1, highlands, passive LOLA data."""
        return cls(normal_albedo=normal_albedo, nu=0.52, mu1=17.0906, mu2=0.6814, m=2.3736)

    def __post_init__(self) -> None:
        values = (self.normal_albedo, self.nu, self.mu1, self.mu2, self.m)
        if not all(isfinite(x) and x >= 0 for x in values):
            raise ValueError("Shkuratov coefficients must be finite and nonnegative")


def _rough_geometry(
    mu0: np.ndarray, mu: np.ndarray, cos_g: np.ndarray, theta_deg: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray | float]:
    """Hapke (1984) effective cosines and rough surface shadowing factor."""
    if theta_deg == 0:
        return mu0, mu, 1.0

    t = tan(radians(theta_deg))
    chi = 1 / sqrt(1 + pi * t * t)

    def geometry(u: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Evaluate the roughness terms for one set of direction cosines."""
        s = np.sqrt(1 - u * u)
        cot = u / np.maximum(t * s, _EPS)
        e1 = np.exp((-2 / pi) * cot)
        e2 = np.exp((-1 / pi) * cot * cot)
        eta = chi * (u + s * t * e2 / (2 - e1))
        return s, e1, e2, eta

    # Sorting by cosine gives a single expression for both i <= e and i > e.
    smaller_i = mu0 >= mu
    hi = np.maximum(mu0, mu)
    lo = np.minimum(mu0, mu)
    sh, e1h, e2h, eta_h = geometry(hi)
    sl, e1l, e2l, eta_l = geometry(lo)
    sin_product = sh * sl
    # Relative azimuth is undetermined at zenith. Its coefficient vanishes.
    cos_psi = np.divide(
        cos_g - mu0 * mu, sin_product, out=np.ones_like(sin_product), where=sin_product > _EPS
    )
    cos_psi = np.clip(cos_psi, -1.0, 1.0)
    psi = np.arccos(cos_psi)
    f = np.exp(-2 * np.tan(psi / 2))
    denom = np.maximum(2 - e1l - (psi / pi) * e1h, _EPS)
    half = 0.5 * (1 - cos_psi) * e2h
    hi_eff = chi * (hi + sh * t * (cos_psi * e2l + half) / denom)
    lo_eff = chi * (lo + sl * t * (e2l - half) / denom)
    mu0_eff = np.where(smaller_i, hi_eff, lo_eff)
    mu_eff = np.where(smaller_i, lo_eff, hi_eff)
    shadow = chi * mu_eff * mu0 / (eta_h * eta_l) / np.maximum(1 - f + f * chi * hi / eta_h, _EPS)
    return mu0_eff, mu_eff, shadow


def _hapke(mu0: np.ndarray, mu: np.ndarray, g: np.ndarray, p: HapkeParameters) -> np.ndarray:
    """Two-term Henyey–Greenstein, SHOE and isotropic multiple scattering."""
    cos_g = np.cos(g)
    # At normal incidence the roughness exponentials approach zero.
    with np.errstate(under="ignore"):
        i_eff, e_eff, shadow = _rough_geometry(mu0, mu, cos_g, p.roughness_deg)
    b2 = p.b * p.b
    d = 2 * p.b * cos_g
    phase = (1 - b2) * 0.5 * ((1 + p.c) / (1 + b2 - d) ** 1.5 + (1 - p.c) / (1 + b2 + d) ** 1.5)
    surge = p.b0 / (1 + np.tan(g / 2) / p.h)
    gamma = sqrt(1 - p.w)
    r0 = (1 - gamma) / (1 + gamma)

    def h(x: np.ndarray) -> np.ndarray:
        """Approximate Chandrasekhar's H function following Hapke (2002)."""
        log_term = np.log1p(1 / np.maximum(x, _EPS))
        return 1 / (1 - p.w * x * (r0 + (0.5 - r0 * x) * log_term))

    imsa = h(i_eff) * h(e_eff) - 1
    return p.w / 4 * (i_eff / (i_eff + e_eff)) * shadow * ((1 + surge) * phase + imsa)


def _shkuratov(
    mu0: np.ndarray, mu: np.ndarray, g: np.ndarray, p: ShkuratovParameters
) -> np.ndarray:
    """Shkuratov et al. (2011) with the semi-empirical Akimov disk."""
    # Project onto the bisector and its perpendicular in the scattering
    # plane. At opposition use gamma=0, cos(beta)=mu, for which D=1.
    half_cos = np.cos(g / 2)
    x = (mu0 + mu) / np.maximum(2 * half_cos, _EPS)
    y = (mu0 - mu) / np.maximum(2 * np.sin(g / 2), _EPS)
    phi = np.arctan2(y, x)  # photometric longitude minus g/2
    cos_beta = np.minimum(np.hypot(x, y), 1.0)
    span = np.maximum(pi - g, _EPS)
    # 1/cos(gamma) = cos(beta)/mu
    with np.errstate(under="ignore"):
        disk = half_cos * np.cos(pi * phi / span) * cos_beta ** (1 + p.nu * g / span) / mu
    phase = (np.exp(-p.mu1 * g) + p.m * np.exp(-p.mu2 * g)) / (1 + p.m)
    return p.normal_albedo * phase * np.maximum(disk, 0.0)


def radiance_factor(
    mu0: ArrayLike,
    mu: ArrayLike,
    phase_rad: ArrayLike,
    model: str = "hapke",
    *,
    parameters: HapkeParameters | ShkuratovParameters | None = None,
) -> np.ndarray:
    """Compute I/F from cos(incidence), cos(emission) and phase in radians.

    Pass geometrically consistent, broadcastable values. Unlit or invisible
    facets return zero. The LROC fits extrapolate outside the recommended
    15–65 degree phase interval. Supply a HapkeParameters or
    ShkuratovParameters instance to customize the respective model.
    """
    if model not in MODELS:
        raise ValueError(f"Unknown model {model!r}, expected one of {MODELS}")
    if parameters is not None:
        cls = {"hapke": HapkeParameters, "shkuratov": ShkuratovParameters}.get(model)
        if cls is None or not isinstance(parameters, cls):
            raise TypeError(f"Invalid parameter type for {model}")
    u, v, g = np.broadcast_arrays(
        np.asarray(mu0, dtype=float),
        np.asarray(mu, dtype=float),
        np.asarray(phase_rad, dtype=float),
    )
    if not np.all((g >= 0) & (g <= pi)):
        raise ValueError("phase_rad must be between zero and pi")
    valid = (u > 0) & (v > 0) & (g < pi)
    # Use well-defined geometry on the far side of the terminator while
    # vectorizing. Apply the final visibility mask to all models equally.
    a = np.where(valid, np.clip(u, _EPS, 1.0), 1.0)
    b = np.where(valid, np.clip(v, _EPS, 1.0), 1.0)
    g = np.where(valid, g, 0.0)
    if model == "lambert":
        value = _NORMAL_ALBEDO * a
    elif model == "lommel_seeliger":
        value = 2 * _NORMAL_ALBEDO * a / (a + b)
    elif model == "lroc4":
        # USGS ISIS lronacpho (2014), broadband fit, degrees.
        value = np.exp(-2.9811422 - 0.0112862 * np.degrees(g) - 0.8084603 * b + 1.3248888 * a)
    elif model == "lroc7":
        # USGS ISIS lronacpho (2019), LS disk times a seven-term fit.
        deg = np.degrees(g)
        value = (
            a
            / (a + b)
            * np.exp(
                -1.479654495
                - 0.000083528 * deg**2
                + 0.012964707 * deg
                - 0.237774774 * np.sqrt(deg)
                + 0.556075496 * b
                + 0.663671460 * a
                - 0.439918609 * a**2
            )
        )
    elif model == "shkuratov":
        assert parameters is None or isinstance(parameters, ShkuratovParameters)
        value = _shkuratov(a, b, g, parameters or ShkuratovParameters())
    else:
        assert parameters is None or isinstance(parameters, HapkeParameters)
        value = _hapke(a, b, g, parameters or HapkeParameters())
    return np.where(valid, value, 0.0)


def _unit(vector: ArrayLike) -> np.ndarray:
    v = np.asarray(vector, dtype=float)
    if v.ndim == 0 or v.shape[-1] != 3:
        raise ValueError("Expected a direction with shape (..., 3)")
    length = np.linalg.norm(v, axis=-1, keepdims=True)
    return np.divide(v, length, out=np.zeros_like(v), where=length > 0)


def shade(
    normals: ArrayLike,
    sun: ArrayLike,
    view: ArrayLike,
    model: str = "hapke",
    *,
    relative_albedo: ArrayLike = 1.0,
    visibility: ArrayLike = 1.0,
    parameters: HapkeParameters | ShkuratovParameters | None = None,
) -> np.ndarray:
    """Direct monochromatic I/F per facet. Vectors point *from* the surface.

    normals, sun and view have shape (..., 3). Zero vectors mask missing
    samples. relative_albedo is a linear multiplier (1 for reference soil).
    visibility is the visible fraction of the Sun from a terrain/shadow pass.
    """
    n, s, v = _unit(normals), _unit(sun), _unit(view)
    mu0 = np.einsum("...i,...i->...", n, s)
    mu = np.einsum("...i,...i->...", n, v)
    if model in ("lambert", "lommel_seeliger"):
        g = 0.0  # phase independent
    else:
        g = np.arccos(np.clip(np.einsum("...i,...i->...", s, v), -1.0, 1.0))
    value = radiance_factor(mu0, mu, g, model, parameters=parameters)
    return value * np.clip(visibility, 0, 1) * np.maximum(np.asarray(relative_albedo), 0)
