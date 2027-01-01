"""Verify that acceleration leaves the exported Gazebo geometry unchanged."""

from collections.abc import Iterator
from pathlib import Path

import numpy as np
import pytest

from lunar_sim import obj_writer
from lunar_sim.terrain import Mesh


@pytest.fixture(autouse=True)
def clear_writer() -> Iterator[None]:
    """Isolate cached native library selection between tests."""
    obj_writer.native_writer.cache_clear()
    yield
    obj_writer.native_writer.cache_clear()


def test_optional_library(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Check fallback and forced selection when the shared library is absent."""
    monkeypatch.setattr(obj_writer, "_path", lambda: tmp_path / "absent.so")
    for mode in ("python", "auto"):
        monkeypatch.setenv("LUNAR_OBJ_WRITER", mode)
        obj_writer.native_writer.cache_clear()
        assert obj_writer.native_writer() is None
    monkeypatch.setenv("LUNAR_OBJ_WRITER", "native")
    obj_writer.native_writer.cache_clear()
    with pytest.raises(RuntimeError, match="LunarObj"):
        obj_writer.native_writer()
    monkeypatch.setenv("LUNAR_OBJ_WRITER", "invalid")
    with pytest.raises(ValueError, match="LUNAR_OBJ_WRITER"):
        obj_writer.native_writer()


@pytest.fixture
def native() -> None:
    """Require a built writer for byte-level comparison tests."""
    if obj_writer.native_writer() is None:
        pytest.skip("Build the LunarObj target to check the native writer")


@pytest.mark.parametrize("mtl", [True, False])
@pytest.mark.parametrize("size", [0, 3, 1031])
def test_byte_identity(
    native: None, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mtl: bool, size: int
) -> None:
    """Compare native and Python OBJ bytes for strided coordinates and optional materials."""
    if mtl:
        (tmp_path / "lunar.mtl").touch()
    rng = np.random.default_rng(42)
    xyz = rng.normal(size=(size, 6))[:, ::2]
    if size:
        xyz[0] = (-0.0, -123.5678912345, 1e-14)
    triangles = rng.integers(0, max(1, size), size=(size, 3), dtype="int64")
    mesh = Mesh(xyz, triangles, xyz[:, :2])
    mesh.normals = rng.normal(size=(size, 3)).astype("f")
    actual = mesh.write_obj(tmp_path / "native.obj").read_bytes()
    monkeypatch.setenv("LUNAR_OBJ_WRITER", "python")
    obj_writer.native_writer.cache_clear()
    expected = mesh.write_obj(tmp_path / "python.obj").read_bytes()
    assert actual == expected


def test_invalid_input_never_reaches_native_writer(native: None, tmp_path: Path) -> None:
    """Reject invalid paths, UV counts and face indices before writing files."""
    mesh = Mesh(np.eye(3), np.array([[0, 1, 2]]), np.zeros((3, 2)))
    with pytest.raises(OSError):
        mesh.write_obj(tmp_path)
    mesh.uv = mesh.uv[:2]
    with pytest.raises(ValueError, match="coordinates"):
        mesh.write_obj(tmp_path / "short.obj")
    mesh.faces[0, 1] = 2**32
    with pytest.raises(ValueError, match="index"):
        mesh.write_obj(tmp_path / "overflow.obj")
    assert not list(tmp_path.iterdir())
