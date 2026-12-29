"""LRO LOLA polar products. All geometry is in metres relative to the spawn site."""

from __future__ import annotations

import hashlib
import math
import os
import shutil
import tempfile
from functools import lru_cache, partial
from pathlib import Path
from urllib.request import urlopen

import numpy as np
import tifffile
from scipy.ndimage import distance_transform_edt, map_coordinates, spline_filter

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
# NASA PGDA product 78. Upper left corner (raster rows
# run towards -Y), width in pixels and checksum of each original GeoTIFF.
FINE = {
    "01": (-19000, -4000, 3200, "3ba7b97cb00a2bcf21189c3aeb535f65afc21207154ab9f0d43c5bdc1f7e747e"),
    "04": (-9000, 1000, 3200, "38ff70dbdf2f066c2cfa94a646c3a59d653ce7f6b4528b15fc1b43ee397ce758"),
    "07": (22000, -12000, 3200, "38aaee10bb4da4d63e7427aa1ca25c79bdbc649d212079a04990e135462091f8"),
    "11": (-45000, 23000, 3200, "58f3372c35bbd6baf38ffd5633c1c96b59bd89dbd252150581d12893a43136e5"),
    "20": (65000, 126000, 3200, "e51451f3629ba7cd5cfc1b32c8c0ee3c5c454607488b00ea00cd06a9e301a892"),
    "23": (
        -11000,
        132000,
        4200,
        "12d280a59cd7580415f6bada638d0abe025ce6727541fddf68d5dc371a6c94cf",
    ),
}


def download(url, path, checksum):
    """Validate cached and incoming data. A partial response cannot replace a grid."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)

    def digest(p):
        with p.open("rb") as f:
            return hashlib.file_digest(f, "sha256").hexdigest()

    if path.exists() and digest(path) == checksum:
        return path
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as file:
        tmp = Path(file.name)
        try:
            with urlopen(url, timeout=120) as response:
                shutil.copyfileobj(response, file, 1 << 20)
            file.close()
            if digest(tmp) != checksum:
                raise ValueError(f"Unexpected bytes for {url}, check data version or transfer")
            os.replace(tmp, path)
        finally:
            tmp.unlink(missing_ok=True)
    return path


def project(latitude, longitude, east=0.0, north=0.0):
    """Ray from lunar center through the local tangent plane, stereographic to MOON_ME."""
    if not (-90 <= latitude <= -80.2 and -180 <= longitude <= 180):
        raise ValueError("supported coordinates are 80.2–90° S, longitude ±180° east")
    p, l = np.radians([latitude + 90, longitude])
    a, b = math.cos(p), math.sin(p)
    e, n = np.asarray(east, dtype=float), np.asarray(north, dtype=float)
    k = (2 * R) / (np.sqrt(R**2 + e * e + n * n) + R * a - n * b)
    q = R * b + n * a
    return k * (e * math.cos(l) + q * math.sin(l)), k * (q * math.cos(l) - e * math.sin(l))


def fine_site(x, y):
    margins = {
        s: min(x - i, j - y, i + 5 * w - x, y - j + 5 * w) for s, (i, j, w, _) in FINE.items()
    }
    site = max(margins, key=margins.get)
    return site if margins[site] > 5 else None


# Each block has the same boundaries in source pixels for every call, independent
# of the rover or mesh LOD. Cubic spline prefilter transients decay by 2-sqrt(3)
# per pixel. A 24-pixel halo puts them below 1e-8 m at the block boundary.
_BLOCK = 256
_HALO = 24


def _coefficients(source, fine, row, col):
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

    def __init__(self, source, fine):
        self.source = source
        # Avoid prefiltering the full 7600² regional DEM (~441 MiB in float64).
        self.block = lru_cache(maxsize=64)(partial(_coefficients, source, fine))

    def __call__(self, u, v, fallback=None):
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
                # C1 weights on each axis avoid introducing a new step at a void.
                cell = np.floor(coords)
                t = coords - cell
                uv = cell + t * t * (3 - 2 * t)
                support = map_coordinates(valid, uv, order=1, mode="mirror")
                values = support * values + (1 - support) * fallback[group]
            result[group] = values
        return result.reshape(shape)


class PolarDEM:
    def __init__(self, latitude, longitude, cache, fine=True):
        self.lat, self.lon = latitude, longitude
        x, y = project(latitude, longitude)
        base = download(BASE, Path(cache) / "ldem.img", BASE_SHA)
        self.grid = np.memmap(base, mode="r", dtype="<i2", shape=(7600, 7600))
        self.site = fine_site(x, y) if fine else None
        self.sources = {BASE: BASE_SHA}
        if self.site:
            s = self.site
            _, _, w, sha = FINE[s]
            url = (
                f"https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/Site{s}/Site{s}_final_adj_5mpp_surf.tif"
            )
            path = download(url, Path(cache) / f"site{s}.tif", sha)
            self.sources[url] = sha
            self.detail = tifffile.memmap(path, mode="r")
            if self.detail.shape != (w, w):
                raise ValueError("unexpected fine DEM dimensions")
        self.datum = float(self.absolute(x, y))

    @property
    def grid(self):
        return self._regional.source

    @grid.setter
    def grid(self, source):
        self._regional = _CubicGrid(source, fine=False)

    @property
    def detail(self):
        return self._fine.source

    @detail.setter
    def detail(self, source):
        self._fine = _CubicGrid(source, fine=True)

    def absolute(self, x, y):
        x, y = np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
        u, v = 3799.5 + x / 80.0, 3799.5 - y / 80.0
        covered = (u >= 0) & (v >= 0) & (u <= 7599) & (v <= 7599)
        z = np.full(x.shape, np.nan)
        z[covered] = 0.5 * self._regional(u[covered], v[covered])
        if self.site:
            i, j, w, _ = FINE[self.site]
            u, v = (x - i) / 5 - 0.5, (j - y) / 5 - 0.5
            m = np.minimum(np.minimum(u, v), w - 1 - np.maximum(u, v))
            mask = m > 0
            if np.any(mask):
                t = np.minimum(m[mask] / 100.0, 1.0)
                q = self._fine(u[mask], v[mask], fallback=z[mask])
                valid = np.isfinite(q) & (np.abs(q) < 15000.0)
                z[mask] += t * t * (3 - 2 * t) * np.where(valid, q - z[mask], 0.0)
        return z

    def __call__(self, east, north):
        x, y = project(self.lat, self.lon, east, north)
        h = self.absolute(x, y)
        # Express spherical elevations in a local Cartesian frame. At 80 km,
        # omitting curvature would raise the horizon by about 1.3 degrees.
        return (R + h) * (R / np.sqrt(R * R + np.square(east) + np.square(north))) - (
            R + self.datum
        )

    def horizon(self, azimuth_deg, radius, height=2.0, center=(0.0, 0.0)):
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
