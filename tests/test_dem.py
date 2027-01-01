"""South polar geometry and I/O. Set LUNAR_DEM_CACHE for real SDEM and LOLA checks."""

import hashlib
import io
import os
from pathlib import Path
from typing import Never

import numpy as np
import pytest
from numpy.typing import ArrayLike
from PIL import Image
from PIL.TiffImagePlugin import TiffImageFile
from scipy.ndimage import map_coordinates

from lunar_sim import dem


def test_south_polar_projection_and_orientation() -> None:
    """Verify cardinal meridians, tangent axes and coordinate bounds."""
    # The meridian 0° points along +Y, and 90° east along +X.
    assert dem.project(-90, 0) == (0, 0)
    rho = 2 * dem.R * np.tan(np.deg2rad(2.5))
    np.testing.assert_allclose(np.asarray(dem.project(-85, 0)), [0, rho], atol=1e-9)
    np.testing.assert_allclose(np.asarray(dem.project(-85, 90)), [rho, 0], atol=1e-9)
    np.testing.assert_allclose(np.asarray(dem.project(-85, -180)), [0, -rho], atol=1e-9)
    x, y = dem.project(-90, 90, [0, 1], np.array([[0], [1]]))
    np.testing.assert_allclose(x, [[0, 0], [1, 1]], atol=1e-9)
    np.testing.assert_allclose(y, [[0, -1], [0, -1]], atol=1e-9)
    for coords in ((-91, 0), (-80, 0), (-90, 181)):
        with pytest.raises(ValueError):
            dem.project(*coords)


def test_fine_site_coverage() -> None:
    """Select the best covered fine grid, including overlapping sites."""
    assert set(dem.FINE) == {f"A3{i:02d}" for i in range(13)}
    for code, region in dem.FINE.items():
        centre = region.west + 2.5 * region.width, region.north - 2.5 * region.height
        assert dem.fine_site(*centre) == code
    for name, site in (
        ("pole", None),
        ("shackleton", None),
        ("mouton", "A310"),
        ("connecting", "A306"),
        ("gerlache", "A309"),
        ("malapert", "A311"),
        ("nobile", "A307"),
        ("cabeus", None),
    ):
        assert dem.fine_site(*map(float, dem.project(*dem.SITES[name]))) == site
    region = dem.FINE["A310"]
    assert dem.fine_site(region.west + 5, region.north - 20) is None
    assert dem.fine_site(region.west + 6, region.north - 20) == "A310"
    # Nobile and Mons Mouton overlap. Prefer the grid farther from its edge.
    assert dem.fine_site(75000, 115000) == "A310"
    assert dem.fine_site(80000, 115000) == "A307"


@pytest.fixture
def polar_grid() -> dem.PolarDEM:
    """Provide a regional DEM with known row and column gradients."""
    # Exercise the actual interpolator with a 7600² view of a tiny synthetic ramp.
    # Pixel changes are two stored half-metres per column and one per row.
    d = dem.PolarDEM.__new__(dem.PolarDEM)
    d.lat, d.lon, d.site = -90, 0, None
    line = np.arange(3 * 7600, dtype="<i2")
    d.grid = np.lib.stride_tricks.sliding_window_view(line, 2 * 7600)[:7600, ::2]
    d.datum = float(d.absolute(0.0, 0.0))
    return d


def test_base_pixel_centres_scale_and_no_extrapolation(polar_grid: dem.PolarDEM) -> None:
    """Check the half-metre scale and reject samples beyond pixel centres."""
    d = polar_grid
    # The pole lies between the four central pixels.
    assert d.datum == pytest.approx((3799.5 * 3) / 2)
    assert d.absolute(40.0, 40.0) == pytest.approx((3800 * 2 + 3799) / 2)
    z = d.absolute(np.array([80.0, 0, -80.0]), np.array([0.0, 80.0, 0.0]))
    np.testing.assert_allclose(z - d.datum, [1.0, -0.5, -1.0])
    assert np.isfinite(d.absolute(303960.0, 0.0))
    assert np.isnan(d.absolute(304000.0, 0.0))
    assert np.isnan(d.absolute(0.0, -304000.0))


@pytest.mark.parametrize("fine", [False, True], ids=["80m", "5m"])
def test_curved_relief_across_sample_and_block_boundaries(
    polar_grid: dem.PolarDEM, fine: bool
) -> None:
    """Preserve a quadratic surface and its slope across spline blocks."""
    d = polar_grid
    # A local quadratic in row + column has nonzero slopes and curvature
    # in both directions. Its centre falls on a 256-pixel block corner.
    if fine:
        d.site = "A310"
        region = dem.FINE[d.site]
        x0, y0, width = region.west, region.north, region.width
        step, centre = 5, 1536
        x, y = x0 + (centre + 0.5) * step, y0 - (centre + 0.5) * step
    else:
        width, step, centre = 7600, 80, 3840
        x, y = (centre - 3799.5) * step, (3799.5 - centre) * step
    index = np.clip(np.arange(2 * width - 1) - 2 * centre, -32, 32)
    line = 100 + (index + 1) ** 2
    if fine:
        d.detail = np.lib.stride_tricks.sliding_window_view(line.astype("f"), width)
    else:
        d.grid = np.lib.stride_tricks.sliding_window_view((2 * line).astype("<i2"), width)

    # Check fractional heights and slope continuity across pixel boundaries.
    offsets = np.array([-1, -0.5, 0, 0.25, 1])
    u, v = offsets, offsets[:, None]
    np.testing.assert_allclose(
        d.absolute(x + step * u, y - step * v), 100 + (u + v + 1) ** 2, atol=1e-6
    )
    eps = 1.0e-3
    for dx, dy in [(step, 0), (0, -step)]:
        z = [d.absolute(x + dx * t, y + dy * t) for t in (-eps, 0, eps)]
        np.testing.assert_allclose(np.diff(z) / eps, [2 - eps, 2 + eps], atol=1e-5)


def test_block_cache_matches_full_raster_spline() -> None:
    """Compare cached blocks to a whole-grid spline, including edge blocks."""
    # Irregular relief, reversed order, an incomplete edge block and samples
    # either side of two block boundaries in the middle of the grid.
    z = np.random.default_rng(42).integers(-10000, 10000, size=(550, 546), dtype=np.int16)
    grid = dem._CubicGrid(z, fine=False)
    u = np.array([544.75, 255.99, 512.01, 256, 511.99, 256.01, 0.0, 9.5])
    v = np.array([12.1, 256.01, 511.99, 256, 512.01, 255.99, 0.0, 549])
    expected = map_coordinates(z, [v, u], order=3, mode="mirror", output=np.float64)
    np.testing.assert_allclose(grid(u, v), expected, atol=1e-8, rtol=0)
    # A query restricted to a single block must select the same coefficients.
    np.testing.assert_allclose(grid(u[1:2], v[1:2]), expected[1:2], atol=1e-8, rtol=0)


def test_five_metre_sampling_blend_and_invalid_data(polar_grid: dem.PolarDEM) -> None:
    """Blend fine elevations into the regional grid at edges and voids."""
    d = polar_grid
    region = dem.FINE["A310"]
    x0, y0, width = region.west, region.north, region.width
    cols = np.array([0, 50, 100, 101, 102, 103, 104, 105, 106])
    x = x0 + (cols + 0.5) * 5
    y = np.full_like(x, y0 - 1002.5)
    base = d.absolute(x, y)
    values = np.arange(width, dtype=float)
    values[103] = np.nan
    values[105] = -32768
    d.site = "A310"
    d.detail = np.broadcast_to(values, (region.height, width))
    # First pixel has no fine contribution. At 250 m the weight is 1/2.
    # Well inside the patch, each five-metre shift advances one sample.
    z = d.absolute(x, y)
    np.testing.assert_allclose(z[:2], [base[0], (base[1] + 50) / 2])
    # Neither a NaN nor a fill sentinel should contaminate valid neighbours.
    np.testing.assert_allclose(z[[2, 3, 4, 6, 8]], [100, 101, 102, 104, 106])
    np.testing.assert_allclose(z[[5, 7]], base[[5, 7]])
    # Crossing into a void smoothly approaches the regional fallback.
    near = x[5] - np.array([0.01, 0.001])
    blended = d.absolute(near, y[5])
    d.site = None
    error = np.abs(blended - d.absolute(near, y[5]))
    assert 0 < error[1] < error[0] / 50


def test_lunar_curvature_in_local_frame(polar_grid: dem.PolarDEM) -> None:
    """Check the horizon drop of a sphere relative to the tangent plane."""
    d = polar_grid
    d.grid = np.broadcast_to(np.int16(0), d.grid.shape)
    d.datum = 0.0
    assert d(0.0, 0.0) == pytest.approx(0.0)
    # A distant point on a constant-radius Moon lies below the tangent plane.
    h = d(80000.0, 0.0)
    assert h == pytest.approx(-(80000.0**2) / (2 * dem.R), rel=0.002)
    assert np.rad2deg(np.arctan2(h, 80000.0)) == pytest.approx(-1.32, abs=0.01)


def test_horizon_azimuth_near_and_distant_ridges_and_partial_coverage() -> None:
    """Locate ridges by azimuth and flag incomplete profiles."""

    class Ridges(dem.PolarDEM):
        """Model two isolated peaks and a gap in western coverage."""

        def __init__(self) -> None:
            self.site = "A310"

        def __call__(self, east: ArrayLike, north: ArrayLike) -> np.ndarray:
            """Return synthetic ridge heights in the local frame."""
            east, north = np.asarray(east) - 20, np.asarray(north) - 45
            relief = np.where(np.isclose(north, 50), 7.0, 0.0)
            relief = np.where(np.isclose(east, 6200), 312.0, relief)
            return np.where(east < -50, np.nan, relief + 11.0)

    elev, distance, coverage = Ridges().horizon(
        [0, 90, 180, 270], 8000, height=2.0, center=(20, 45)
    )
    np.testing.assert_allclose(distance, [50, 6200, 8000, 50])
    np.testing.assert_allclose(elev, np.rad2deg(np.arctan2([5, 310, -2, -2], distance)))
    np.testing.assert_array_equal(coverage, [True, True, True, False])


def test_checked_download_atomic_replacement_and_cache_hit(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Keep an old raster until a replacement verifies and reuse valid bytes."""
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


@pytest.fixture
def offline_cache(monkeypatch: pytest.MonkeyPatch) -> Path:
    """Use only local DEM data and fail any attempted network access."""
    if not os.getenv("LUNAR_DEM_CACHE"):
        pytest.skip("set LUNAR_DEM_CACHE for local Product 104 and regional data")

    def offline(*args: object, **kwargs: object) -> Never:
        """Fail on any attempt to fetch missing terrain data."""
        pytest.fail("place ldem.img and A310_GLDELEV_005.tif in LUNAR_DEM_CACHE")

    monkeypatch.setattr(dem, "urlopen", offline)
    return Path(os.environ["LUNAR_DEM_CACHE"])


def reference(grid: np.ndarray, u: float | np.ndarray, v: float | np.ndarray) -> np.ndarray:
    """Independent cubic interpolation on a crop away from blending zones."""
    x0, y0 = int(np.mean(u)) - 32, int(np.mean(v)) - 32
    return map_coordinates(
        grid[y0 : y0 + 64, x0 : x0 + 64],
        [np.atleast_1d(v) - y0, np.atleast_1d(u) - x0],
        order=3,
        output=np.float64,
    )


def test_regional_only(offline_cache: Path) -> None:
    """Match regional heights at the pole and at a site with detail disabled."""
    # The exact pole lies outside Product 104. At Mouton the regional grid is optional.
    for site, fine in (("pole", True), ("mouton", False)):
        d = dem.PolarDEM(*dem.SITES[site], offline_cache, fine=fine)
        assert d.site is None
        assert d.product == "LOLA 80 m"
        assert d.sources == {dem.BASE: dem.BASE_SHA}
        x, y = dem.project(*dem.SITES[site])
        h = 0.5 * reference(d.grid, 3799.5 + x / 80, 3799.5 - y / 80)
        assert d.datum == pytest.approx(h[0], abs=1e-6)


def test_cached_mouton_sdem(offline_cache: Path) -> None:
    """Compare Mouton heights and horizon peaks to the original GeoTIFF."""
    lat, lon = dem.SITES["mouton"]
    d = dem.PolarDEM(lat, lon, offline_cache)
    assert d.site == "A310"
    region = dem.FINE["A310"]
    assert d.sources == {
        dem.BASE: dem.BASE_SHA,
        f"{region.url}#A310_GLDELEV_005.tif": region.sha256,
    }
    # Read the original compressed raster and derive its grid from GeoTIFF
    # tags independently of the loader's extent table and source blocks.
    with Image.open(offline_cache / "A310_GLDELEV_005.tif") as im:
        assert isinstance(im, TiffImageFile)
        west, north = im.tag_v2[33922][3:5]
        dx, dy = im.tag_v2[33550][:2]
        # South polar stereographic, central meridian 0°, spherical Moon.
        assert im.tag_v2[34736] == (-90, 0, 1, 0, 0, dem.R, dem.R, 0)
        detail = np.array(im)
    assert (west, north, dx, dy) == (65000, 126000, 5, 5)

    def sdem(x: float | np.ndarray, y: float | np.ndarray) -> np.ndarray:
        """Interpolate the independent GeoTIFF at projected coordinates."""
        return reference(detail, (x - west) / dx - 0.5, (north - y) / dy - 0.5)

    datum = sdem(*dem.project(lat, lon))[0]
    assert d.datum == pytest.approx(datum, abs=1e-6)
    assert d(0.0, 0.0) == pytest.approx(0.0)
    # Three nearby crests inside Product 104 and one distant regional ridge.
    azimuths = [0, 90, 180, 240]
    elev, distance, covered = d.horizon(azimuths, 80000.0)
    assert covered.all()
    for k, peak in enumerate([210, 40, 1655, 66320]):
        az = np.deg2rad(azimuths[k])
        r = peak + np.arange(-5, 6) * (40 if peak > 6000 else 5)
        x, y = dem.project(lat, lon, r * np.sin(az), r * np.cos(az))
        if peak > 6000:
            h = 0.5 * reference(d.grid, 3799.5 + x / 80, 3799.5 - y / 80)
        else:
            h = sdem(x, y)
        z = (dem.R + h) * dem.R / np.hypot(dem.R, r) - (dem.R + datum)
        angles = np.rad2deg(np.arctan2(z - 2, r))
        assert elev[k] == pytest.approx(angles.max(), abs=1e-5)
        assert distance[k] == r[np.argmax(angles)]
