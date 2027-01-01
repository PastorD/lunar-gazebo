"""Instantaneous Sun geometry in local lunar east, north, up (ENU).

The user specifies lunar local solar time and season independently.
This is a spherical scenario model, not an ephemeris for a UTC date.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import asin, atan2, cos, degrees, hypot, isfinite, radians, sin

import numpy as np
from numpy.typing import ArrayLike

OBLIQUITY_DEG = 1.542  # Lunar equator to ecliptic, NASA HLS-UG-001.
SOLAR_RADIUS_DEG = 0.2666  # Approximate angular radius at one AU.


@dataclass(frozen=True)
class SunPosition:
    """Site-relative direction and solar angles in degrees."""

    direction: np.ndarray
    azimuth_deg: float
    elevation_deg: float
    declination_deg: float
    subsolar_longitude_deg: float


def sun_position(
    latitude_deg: float, longitude_deg: float, local_hour: float, season_deg: float
) -> SunPosition:
    """Sun center as seen from a site, ignoring terrain occultation.

    East longitude is positive. 12 is local solar noon and 24 hours span
    one synodic month. Season 0 is northward equinox, 270 is southern
    summer solstice. Azimuth runs clockwise from north. At the pole the
    specified meridian fixes the local grid. Zenith/nadir use azimuth 0.
    """
    if not all(map(isfinite, (latitude_deg, longitude_deg, local_hour, season_deg))):
        raise ValueError("Sun position inputs must be finite")
    if not -90 <= latitude_deg <= 90:
        raise ValueError("latitude_deg must be in [-90, 90]")

    phi = radians(latitude_deg)
    season = radians(season_deg % 360)
    decl = asin(sin(radians(OBLIQUITY_DEG)) * sin(season))
    hour_deg = 15 * (local_hour % 24 - 12)
    sub_lon = (longitude_deg - hour_deg + 180) % 360 - 180
    # Longitude is already accounted for by *local* solar time.
    hour = radians(hour_deg)
    east = -cos(decl) * sin(hour)
    north = cos(phi) * sin(decl) - sin(phi) * cos(decl) * cos(hour)
    up = sin(phi) * sin(decl) + cos(phi) * cos(decl) * cos(hour)
    vector = np.array((east, north, up))
    # Make exact horizon, equinox and pole cases deterministic.
    vector[np.abs(vector) < 1e-15] = 0
    east, north, up = vector
    return SunPosition(
        direction=vector,
        azimuth_deg=degrees(atan2(east, north)) % 360,
        elevation_deg=degrees(atan2(up, hypot(east, north))),
        declination_deg=degrees(decl),
        subsolar_longitude_deg=sub_lon,
    )


def sun_direction(
    latitude_deg: float, longitude_deg: float, local_hour: float, season_deg: float
) -> np.ndarray:
    """Unit ENU vector from the site to the Sun. Negate for SDF light rays."""
    return sun_position(latitude_deg, longitude_deg, local_hour, season_deg).direction


def solar_visibility(
    elevation_deg: ArrayLike,
    horizon_deg: ArrayLike = 0.0,
    angular_radius_deg: float = SOLAR_RADIUS_DEG,
) -> np.ndarray | float:
    """Fraction of a uniformly bright Sun above a locally straight ridge.

    Elevation and terrain horizon angles in degrees can be arrays. Positive
    horizon elevation means an obstructing ridge above the local tangent.
    """
    if not isfinite(angular_radius_deg) or angular_radius_deg <= 0:
        raise ValueError("angular_radius_deg must be finite and positive")
    gap = np.asarray(elevation_deg, dtype=float) - np.asarray(horizon_deg, dtype=float)
    x = np.clip(gap / angular_radius_deg, -1.0, 1.0)
    return (np.arccos(-x) + x * np.sqrt(1 - x * x)) / np.pi
