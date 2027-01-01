"""Zenodo range and cache contract, without requiring the archive or network."""

import hashlib
import io
import zlib
from dataclasses import replace
from pathlib import Path
from urllib.request import Request

import pytest

from lunar_sim import dem


class Response(io.BytesIO):
    """Mimic an archive range response in memory."""

    def __init__(self, data: bytes, status: int, header: str) -> None:
        super().__init__(data)
        self.status = status
        self.headers = {"Content-Range": header}


def test_range_download_and_integrity(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Validate requested byte bounds, decompressed data and cache reuse."""
    payload = b"example GeoTIFF" * 2048
    encoded = zlib.compress(payload, wbits=-15)
    region = replace(
        dem.FINE["A310"],
        offset=93,
        nbytes=len(payload),
        compressed_size=len(encoded),
        sha256=hashlib.sha256(payload).hexdigest(),
    )
    target = tmp_path / "A310_GLDELEV_005.tif"
    target.write_bytes(b"old")
    span = f"93-{92 + len(encoded)}"
    requests = []

    def fetch(request: Request, timeout: float) -> Response:
        """Check the archive range request and return the compressed member."""
        requests.append(request)
        assert request.full_url == region.url
        assert request.get_header("Range") == f"bytes={span}"
        assert request.get_header("Accept-encoding") == "identity"
        return Response(encoded, 206, f"bytes {span}/5000")

    monkeypatch.setattr(dem, "urlopen", fetch)
    with pytest.raises(ValueError, match="Unexpected bytes"):
        dem.download(region.url, target, "invalid", region=region)
    assert target.read_bytes() == b"old"
    for _ in range(2):
        assert dem.download(region.url, target, region.sha256, region=region) == target
        assert target.read_bytes() == payload
    assert len(requests) == 2  # A verified cache hit needs no Zenodo request.


@pytest.mark.parametrize("reason", ["full", "wrong_offset", "truncated", "oversize", "trailing"])
def test_failed_range_keeps_cache(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, reason: str
) -> None:
    """Preserve existing data when a range response is unusable."""
    payload = zlib.compress(b"demo", wbits=-15)
    if reason == "trailing":
        payload += b"extra"
    region = replace(
        dem.FINE["A306"],
        offset=0,
        nbytes=3 if reason == "oversize" else 4,
        compressed_size=len(payload),
    )
    status = 200 if reason == "full" else 206
    start = int(reason == "wrong_offset")
    response = Response(
        payload[:-1] if reason == "truncated" else payload,
        status,
        f"bytes {start}-{len(payload) - 1}/4096",
    )
    if reason in ("full", "wrong_offset"):
        response.read = lambda n=-1: pytest.fail("Should reject before reading a multi-GB archive")
    monkeypatch.setattr(dem, "urlopen", lambda *args, **kwargs: response)
    path = tmp_path / "A306_GLDELEV_005.tif"
    path.write_bytes(b"old")
    with pytest.raises((ValueError, OSError)):
        dem.download(region.url, path, region.sha256, region=region)
    assert path.read_bytes() == b"old"
    assert list(tmp_path.iterdir()) == [path]
