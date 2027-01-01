"""Solar direction and partial visibility in the local lunar frame."""

import numpy as np
import pytest

from lunar_sim.sun import OBLIQUITY_DEG, solar_visibility, sun_direction, sun_position


def test_equator_equinox() -> None:
    """Check cardinal sunrise, noon, sunset and midnight directions."""
    np.testing.assert_allclose(sun_direction(0, 50, 6, 0), [1, 0, 0])
    np.testing.assert_allclose(sun_direction(0, 50, 12, 0), [0, 0, 1])
    np.testing.assert_allclose(sun_direction(0, 50, 18, 0), [-1, 0, 0])
    np.testing.assert_allclose(sun_direction(0, 50, 24, 0), [0, 0, -1])


@pytest.mark.parametrize("hour, azimuth", [(0, 180), (6, 90), (12, 0), (18, 270)])
def test_south_pole(hour: float, azimuth: float) -> None:
    """Match polar azimuth and seasonal elevations to the obliquity."""
    summer = sun_position(-90, -15, hour, 270)
    winter = sun_position(-90, -15, hour, 90)
    assert summer.azimuth_deg == pytest.approx(azimuth)
    assert summer.elevation_deg == pytest.approx(OBLIQUITY_DEG)
    assert winter.elevation_deg == pytest.approx(-OBLIQUITY_DEG)
    assert np.linalg.norm(summer.direction) == pytest.approx(1.0)


def test_polar_site_and_longitude() -> None:
    """Separate local solar time from subsolar longitude."""
    a = sun_position(-89, 175, 6, 270)
    b = sun_position(-89, -65, 14, 270)
    c = sun_position(-89, -65, 6, 270)
    assert a.subsolar_longitude_deg == b.subsolar_longitude_deg == -95
    np.testing.assert_allclose(a.direction, c.direction)
    assert sun_position(-89, 0, 12, 270).elevation_deg == pytest.approx(2.542)
    assert sun_position(-89, 0, 0, 270).elevation_deg == pytest.approx(0.542)


def test_partial_disk() -> None:
    """Integrate the visible disk symmetrically about the horizon."""
    frac = solar_visibility(1, [0.7, 0.9, 1, 1.1, 1.3])
    assert isinstance(frac, np.ndarray)
    np.testing.assert_allclose(frac[[0, 2, 4]], [1, 0.5, 0])
    np.testing.assert_allclose(frac + frac[::-1], 1)
    assert np.all(np.diff(frac) < 0)


def test_reject_invalid_geometry_inputs() -> None:
    """Reject invalid latitudes, times and disk radii."""
    with pytest.raises(ValueError):
        sun_position(-91, 0, 12, 0)
    with pytest.raises(ValueError):
        sun_position(0, 0, np.nan, 0)
    with pytest.raises(ValueError):
        solar_visibility(0, 0, 0)
