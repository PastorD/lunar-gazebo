"""PGDA 104 shape-from-shading terrain with regional LRO LOLA coverage. All geometry is in metres relative to the spawn site."""

from __future__ import annotations

import hashlib
import math
import os
import shutil
import tempfile
import zlib
from functools import lru_cache, partial
from pathlib import Path
from typing import IO
from urllib.request import Request, urlopen

import numpy as np
from numpy.typing import ArrayLike
from PIL import Image
from PIL.TiffImagePlugin import TiffImageFile
from scipy.ndimage import distance_transform_edt, map_coordinates, spline_filter

from .sdem import FINE, Region

R = 1_737_400.0
BASE = (
    "https://pds-geosciences.wustl.edu/lro/lro-l-lola-3-rdr-v1/"
    "lrolol_1xxx/data/lola_gdr/polar/img/ldem_80s_80m.img"
)
BASE_SHA = "e6591eeea35402ca5e124ca00f5bf0774381a2d4fa919144b455d82b8ff65fdc"
SITES = {
    "mouton": (-85.42088, 31.6218),
    "pole": (-90.0, 0.0),
    "shackleton": (-89.7668, -171.87),
    "connecting": (-89.4632, -137.49),
    "gerlache": (-88.6834, -67.9321),
    "malapert": (-85.9948, -0.23578),
    "nobile": (-85.4381, 37.36667),
    "cabeus": (-86.9243, -71.5651),
}


def _elevation_member(region: Region, target: IO[bytes]) -> None:
    """Fetch only one elevation file. Refuse unbounded multi-GB ZIP responses."""
    start = region.offset
    end = start + region.compressed_size - 1
    request = Request(
        region.url, headers={"Range": f"bytes={start}-{end}", "Accept-Encoding": "identity"}
    )
    with urlopen(request, timeout=180) as response:
        if response.status != 206 or not response.headers.get("Content-Range", "").startswith(
            f"bytes {start}-{end}/"
        ):
            raise OSError(
                "Zenodo did not return the requested elevation range. "
                "Cache the GLDELEV_005.tif member manually or use --regional-only."
            )
        decoder = zlib.decompressobj(-zlib.MAX_WBITS)
        remaining = region.compressed_size
        while remaining:
            chunk = response.read(min(remaining, 1 << 20))
            if not chunk:
                raise OSError(f"Truncated elevation transfer from {region.url}")
            remaining -= len(chunk)
            decoded = decoder.decompress(chunk, region.nbytes + 1 - target.tell())
            target.write(decoded)
            if target.tell() > region.nbytes:
                raise ValueError(f"Oversized elevation member in {region.archive}")
        if not decoder.eof or decoder.unused_data or target.tell() != region.nbytes:
            raise ValueError(f"Bad elevation stream in {region.archive}")


def _read_sdem(path: Path, region: Region) -> np.ndarray:
    """Decode tiled floating-point GeoTIFFs with the libtiff floating-point predictor."""
    with Image.open(path) as image:
        if (
            not isinstance(image, TiffImageFile)
            or image.mode != "F"
            or image.size != (region.width, region.height)
            or image.tag_v2.get(33550) != (5, 5, 0)
            or image.tag_v2.get(33922) != (0, 0, 0, region.west, region.north, 0)
        ):
            raise ValueError(f"Unexpected Product 104 grid or georeferencing in {path}")
        return np.asarray(image)


def download(url: str, path: Path, checksum: str, *, region: Region | None = None) -> Path:
    """Validate cached and incoming data. A partial response cannot replace a grid."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)

    def digest(p: Path) -> str:
        """Hash the complete file before accepting it into the cache."""
        with p.open("rb") as f:
            return hashlib.file_digest(f, "sha256").hexdigest()

    if path.exists() and digest(path) == checksum:
        return path
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as file:
        tmp = Path(file.name)
        try:
            if region is None:
                with urlopen(url, timeout=120) as response:
                    shutil.copyfileobj(response, file, 1 << 20)
            else:
                _elevation_member(region, file)
            file.close()
            if digest(tmp) != checksum:
                raise ValueError(f"Unexpected bytes for {url}, check data version or transfer")
            os.replace(tmp, path)
        finally:
            tmp.unlink(missing_ok=True)
    return path


def project(
    latitude: float, longitude: float, east: ArrayLike = 0.0, north: ArrayLike = 0.0
) -> tuple[np.ndarray | float, np.ndarray | float]:
    """Ray from lunar center through the local tangent plane, stereographic to MOON_ME."""
    if not (-90 <= latitude <= -80.2 and -180 <= longitude <= 180):
        raise ValueError("supported coordinates are 80.2–90° S, longitude ±180° east")
    p, lon = np.radians([latitude + 90, longitude])
    a, b = math.cos(p), math.sin(p)
    e, n = np.asarray(east, dtype=float), np.asarray(north, dtype=float)
    k = (2 * R) / (np.sqrt(R**2 + e * e + n * n) + R * a - n * b)
    q = R * b + n * a
    return k * (e * math.cos(lon) + q * math.sin(lon)), k * (q * math.cos(lon) - e * math.sin(lon))


def fine_site(x: float, y: float) -> str | None:
    """Choose one region at spawn, preferring the largest interior margin in overlaps."""
    margins = {s: region.margin(x, y) for s, region in FINE.items()}
    site = max(margins, key=margins.__getitem__)
    return site if margins[site] > 5 else None


# Each block has the same boundaries in source pixels for every call, independent
# of the rover or mesh LOD. Cubic spline prefilter transients decay by 2-sqrt(3)
# per pixel. A 24-pixel halo puts them below 1e-8 m at the block boundary.
_BLOCK = 256
_HALO = 24


def _coefficients(
    source: np.ndarray, fine: bool, row: int, col: int
) -> tuple[np.ndarray | None, np.ndarray | None]:
    values = source[
        max(0, row - _HALO) : row + _BLOCK + _HALO,
        max(0, col - _HALO) : col + _BLOCK + _HALO,
    ]
    valid = None
    if fine:
        # A single NaN or fill value would poison the recursive prefilter.
        # Extend nearby heights into holes, then use the regional DEM there.
        good = np.isfinite(values) & (np.abs(values) < 15000.0)
        if not good.all():
            if not good.any():
                return None, None
            nearest = distance_transform_edt(~good, return_distances=False, return_indices=True)
            values = values[tuple(nearest)]
            valid = good.astype(float)
    return spline_filter(values, order=3, mode="mirror"), valid


class _CubicGrid:
    """Bounded cache of interpolating B-spline coefficients for a read-only DEM."""

    def __init__(self, source: np.ndarray, fine: bool) -> None:
        self.source = source
        # Avoid prefiltering the full 7600² regional DEM (~441 MiB in float64).
        self.block = lru_cache(maxsize=64)(partial(_coefficients, source, fine))

    def __call__(
        self, u: np.ndarray, v: np.ndarray, fallback: np.ndarray | None = None
    ) -> np.ndarray:
        """Sample in-bounds coordinates, blending toward the regional DEM at voids."""
        shape = u.shape
        u, v = u.ravel(), v.ravel()
        result = np.empty(u.size)
        if not u.size:
            return result.reshape(shape)
        stride = math.ceil(self.source.shape[1] / _BLOCK)
        ids = (v.astype(np.int32) // _BLOCK) * stride + u.astype(np.int32) // _BLOCK
        if ids.min() == ids.max():
            groups = (slice(None),)
        else:
            order = np.argsort(ids, kind="stable")
            groups = np.split(order, np.flatnonzero(np.diff(ids[order])) + 1)
        for group in groups:
            first = 0 if isinstance(group, slice) else group[0]
            row, col = divmod(int(ids[first]), stride)
            row, col = row * _BLOCK, col * _BLOCK
            coeff, valid = self.block(row, col)
            if coeff is None:
                result[group] = np.nan
                continue
            coords = np.array([v[group] - max(0, row - _HALO), u[group] - max(0, col - _HALO)])
            values = map_coordinates(coeff, coords, order=3, mode="mirror", prefilter=False)
            if valid is not None:
                assert fallback is not None
                # C1 weights on each axis avoid introducing a new step at a void.
                cell = np.floor(coords)
                t = coords - cell
                uv = cell + t * t * (3 - 2 * t)
                support = map_coordinates(valid, uv, order=1, mode="mirror")
                values = support * values + (1 - support) * fallback[group]
            result[group] = values
        return result.reshape(shape)


class PolarDEM:
    """Sample regional and high-resolution elevation relative to the spawn site."""

    def __init__(self, latitude: float, longitude: float, cache: Path, fine: bool = True) -> None:
        self.lat, self.lon = latitude, longitude
        x, y = project(latitude, longitude)
        base = download(BASE, Path(cache) / "ldem.img", BASE_SHA)
        self.grid = np.memmap(base, mode="r", dtype="<i2", shape=(7600, 7600))
        self.site = fine_site(float(x), float(y)) if fine else None
        self.product = "PGDA 104" if self.site else "LOLA 80 m"
        self.sources = {BASE: BASE_SHA}
        if self.site:
            region = FINE[self.site]
            name = f"{self.site}_GLDELEV_005.tif"
            path = download(region.url, Path(cache) / name, region.sha256, region=region)
            self.sources[f"{region.url}#{name}"] = region.sha256
            self.detail = _read_sdem(path, region)
        self.datum = float(self.absolute(x, y))

    @property
    def grid(self) -> np.ndarray:
        """Return the regional LOLA elevation raster."""
        return self._regional.source

    @grid.setter
    def grid(self, source: np.ndarray) -> None:
        """Replace the regional raster and invalidate its interpolation cache."""
        self._regional = _CubicGrid(source, fine=False)

    @property
    def detail(self) -> np.ndarray:
        """Return the local high-resolution elevation raster."""
        return self._fine.source

    @detail.setter
    def detail(self, source: np.ndarray) -> None:
        """Replace the fine raster and invalidate its interpolation cache."""
        self._fine = _CubicGrid(source, fine=True)

    def absolute(self, x: ArrayLike, y: ArrayLike) -> np.ndarray:
        """Blend both elevation grids at projected coordinates in metres."""
        x, y = np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
        u, v = 3799.5 + x / 80.0, 3799.5 - y / 80.0
        covered = (u >= 0) & (v >= 0) & (u <= 7599) & (v <= 7599)
        z = np.full(x.shape, np.nan)
        z[covered] = 0.5 * self._regional(u[covered], v[covered])
        if self.site:
            region = FINE[self.site]
            u, v = (x - region.west) / 5 - 0.5, (region.north - y) / 5 - 0.5
            m = np.minimum(
                np.minimum(u, v), np.minimum(region.width - 1 - u, region.height - 1 - v)
            )
            mask = m > 0
            if np.any(mask):
                t = np.minimum(m[mask] / 100.0, 1.0)
                q = self._fine(u[mask], v[mask], fallback=z[mask])
                valid = np.isfinite(q) & (np.abs(q) < 15000.0)
                z[mask] += t * t * (3 - 2 * t) * np.where(valid, q - z[mask], 0.0)
        return z

    def __call__(self, east: ArrayLike, north: ArrayLike) -> np.ndarray:
        """Convert east and north offsets to local heights including lunar curvature."""
        x, y = project(self.lat, self.lon, east, north)
        h = self.absolute(x, y)
        # Express spherical elevations in a local Cartesian frame. At 80 km,
        # omitting curvature would raise the horizon by about 1.3 degrees.
        return (R + h) * (
            R / np.sqrt(R * R + np.square(np.asarray(east)) + np.square(np.asarray(north)))
        ) - (R + self.datum)

    def horizon(
        self,
        azimuth_deg: ArrayLike,
        radius: float,
        height: float = 2.0,
        center: tuple[float, float] = (0.0, 0.0),
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Direct DEM profile. Returns elevation (degrees), ridge distance, coverage."""
        az = np.radians(np.atleast_1d(azimuth_deg))[:, None]
        r = np.r_[
            np.arange(5.0, min(6000.0, radius), 5 if self.site else 40),
            np.arange(6000.0, radius, 40.0),
            float(radius),
        ]
        z = self(center[0] + np.sin(az) * r, center[1] + np.cos(az) * r)
        elev = np.arctan2(z - (self(*center) + height), r)
        peak = np.nanargmax(elev, axis=1)
        return (np.degrees(elev[np.arange(len(peak)), peak]), r[peak], np.isfinite(elev[:, -1]))
