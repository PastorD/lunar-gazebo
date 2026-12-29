"""LOLA geometry and I/O checks. Set LUNAR_DEM_CACHE for the cached pole test."""

import hashlib
import io
import os
from pathlib import Path

import numpy as np
import pytest

from lunar_sim import dem


def test_south_polar_projection_and_orientation():
    # The meridian 0° points along +Y, and 90° east along +X.
    assert dem.project(-90, 0) == (0, 0)
    rho = 2 * dem.R * np.tan(np.deg2rad(2.5))
    np.testing.assert_allclose(dem.project(-85, 0), [0, rho], atol=1e-9)
    np.testing.assert_allclose(dem.project(-85, 90), [rho, 0], atol=1e-9)
    np.testing.assert_allclose(dem.project(-85, -180), [0, -rho], atol=1e-9)
    x, y = dem.project(-90, 90, [0, 1], np.array([[0], [1]]))
    np.testing.assert_allclose(x, [[0, 0], [1, 1]], atol=1e-9)
    np.testing.assert_allclose(y, [[0, -1], [0, -1]], atol=1e-9)
    for coords in ((-91, 0), (-80, 0), (-90, 181)):
        with pytest.raises(ValueError):
            dem.project(*coords)


def test_fine_site_coverage():
    for name, site in (
        ("pole", "04"),
        ("mouton", "20"),
        ("connecting", "01"),
        ("gerlache", "11"),
        ("malapert", "23"),
        ("cabeus", None),
    ):
        assert dem.fine_site(*dem.project(*dem.SITES[name])) == site
    x0, y0, _, _ = dem.FINE["20"]
    assert dem.fine_site(x0 + 5, y0 - 20) is None
    assert dem.fine_site(x0 + 6, y0 - 20) == "20"


@pytest.fixture
def polar_grid():
    # Exercise the actual interpolator with a 7600² view of a tiny synthetic ramp.
    # Pixel changes are two stored half-metres per column and one per row.
    d = dem.PolarDEM.__new__(dem.PolarDEM)
    d.lat, d.lon, d.site = -90, 0, None
    line = np.arange(3 * 7600, dtype="<i2")
    d.grid = np.lib.stride_tricks.sliding_window_view(line, 2 * 7600)[:7600, ::2]
    d.datum = float(d.absolute(0.0, 0.0))
    return d


def test_base_pixel_centres_scale_and_no_extrapolation(polar_grid):
    d = polar_grid
    # The pole lies between the four central pixels.
    assert d.datum == pytest.approx((3799.5 * 3) / 2)
    assert d.absolute(40.0, 40.0) == pytest.approx((3800 * 2 + 3799) / 2)
    z = d.absolute(np.array([80.0, 0, -80.0]), np.array([0.0, 80.0, 0.0]))
    np.testing.assert_allclose(z - d.datum, [1.0, -0.5, -1.0])
    assert np.isfinite(d.absolute(303960.0, 0.0))
    assert np.isnan(d.absolute(304000.0, 0.0))
    assert np.isnan(d.absolute(0.0, -304000.0))


def test_five_metre_sampling_blend_and_invalid_data(polar_grid):
    d = polar_grid
    x0, y0, width, _ = dem.FINE["04"]
    cols = np.array([0, 50, 100, 101, 102, 103])
    x = x0 + (cols + 0.5) * 5
    y = np.full_like(x, y0 - 1002.5)
    base = d.absolute(x, y)
    values = np.arange(width, dtype=float)
    values[103] = np.nan
    d.site = "04"
    d.detail = np.broadcast_to(values, (width, width))
    # First pixel has no fine contribution. At 250 m the weight is 1/2.
    # Well inside the patch, each five-metre shift advances one sample.
    z = d.absolute(x, y)
    np.testing.assert_allclose(z[:4], [base[0], (base[1] + 50) / 2, 100, 101])
    assert z[-1] == pytest.approx(base[-1])


def test_lunar_curvature_in_local_frame(polar_grid):
    d = polar_grid
    d.grid = np.broadcast_to(np.int16(0), d.grid.shape)
    d.datum = 0.0
    assert d(0.0, 0.0) == pytest.approx(0.0)
    # A distant point on a constant-radius Moon lies below the tangent plane.
    h = d(80000.0, 0.0)
    assert h == pytest.approx(-(80000.0**2) / (2 * dem.R), rel=0.002)
    assert np.rad2deg(np.arctan2(h, 80000.0)) == pytest.approx(-1.32, abs=0.01)


def test_horizon_azimuth_near_and_distant_ridges_and_partial_coverage():
    class Ridges(dem.PolarDEM):
        def __init__(self):
            self.site = "04"

        def __call__(self, x, y):
            east, north = x - 20, y - 45
            relief = np.where(np.isclose(north, 50), 7.0, 0.0)
            relief = np.where(np.isclose(east, 6200), 312.0, relief)
            return np.where(east < -50, np.nan, relief + 11.0)

    elev, distance, coverage = Ridges().horizon(
        [0, 90, 180, 270], 8000, height=2.0, center=(20, 45)
    )
    np.testing.assert_allclose(distance, [50, 6200, 8000, 50])
    np.testing.assert_allclose(elev, np.rad2deg(np.arctan2([5, 310, -2, -2], distance)))
    np.testing.assert_array_equal(coverage, [True, True, True, False])


def test_checked_download_atomic_replacement_and_cache_hit(tmp_path, monkeypatch):
    payload = b"complete synthetic raster"
    checksum = hashlib.sha256(payload).hexdigest()
    path = tmp_path / "cache" / "test.img"
    path.parent.mkdir()
    path.write_bytes(b"old")
    url = "https://example.invalid/test.img"
    responses = iter([b"partial", payload])
    monkeypatch.setattr(dem, "urlopen", lambda *args, **kwargs: io.BytesIO(next(responses)))
    with pytest.raises(ValueError, match="Unexpected bytes"):
        dem.download(url, path, checksum)
    assert path.read_bytes() == b"old"
    assert list(path.parent.iterdir()) == [path]
    assert dem.download(url, path, checksum) == path
    assert path.read_bytes() == payload
    # A third request would exhaust the response iterator.
    assert dem.download(url, path, checksum) == path


@pytest.mark.skipif(
    not os.getenv("LUNAR_DEM_CACHE"), reason="requires cached ldem.img and site04.tif"
)
def test_cached_lola_south_pole(monkeypatch):
    def offline(*args, **kwargs):
        pytest.fail("LUNAR_DEM_CACHE requires intact ldem.img and site04.tif")

    monkeypatch.setattr(dem, "urlopen", offline)
    d = dem.PolarDEM(*dem.SITES["pole"], Path(os.environ["LUNAR_DEM_CACHE"]))
    assert d.site == "04"
    assert d.datum == pytest.approx(d.detail[199:201, 1799:1801].mean(dtype=float), abs=1e-6)
    assert d(0.0, 0.0) == pytest.approx(0.0)
    elev, distance, covered = d.horizon([0, 90, 180, 270], 80000.0)
    assert covered.all()
    np.testing.assert_allclose(elev, [4.44439, -1.67204, 1.95587, 10.93538], atol=1e-4)
    np.testing.assert_allclose(distance, [170, 15480, 360, 175])
