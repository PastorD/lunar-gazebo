"""Optional C++ OBJ writer. The Python package also works without a CMake build."""

from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING

import ctypes as ct
import os
import warnings
from functools import lru_cache
from pathlib import Path

import numpy as np

if TYPE_CHECKING:
    from .terrain import Mesh


def _path(name: str = "LunarObj") -> Path:
    package = Path(__file__).absolute().parent
    if package.parent.name in ("site-packages", "dist-packages"):
        # The ROS install puts the DSO in <prefix>/lib alongside the Gazebo plugin.
        folder = package.parents[2]
    else:
        folder = package.parent / "build" / "soil"
    return folder / f"lib{name}.so"


@lru_cache(maxsize=1)
def native_writer() -> Callable[..., int] | None:
    """Choose once per process. Forced native mode must never silently time Python."""
    choice = os.environ.get("LUNAR_OBJ_WRITER", "auto")
    if choice == "python":
        return None
    if choice not in ("auto", "native"):
        raise ValueError("LUNAR_OBJ_WRITER must be auto, native or python")
    path = _path()
    if choice == "auto" and not path.is_file():
        return None
    try:
        lib = ct.CDLL(str(path))
        vector = np.ctypeslib.ndpointer(np.float64, ndim=2, flags=("C_CONTIGUOUS", "ALIGNED"))
        triangles = np.ctypeslib.ndpointer(np.int32, ndim=2, flags=("C_CONTIGUOUS", "ALIGNED"))
        lib.lunar_write_obj_v1.argtypes = [
            ct.c_char_p,
            ct.c_int,
            ct.c_size_t,
            vector,
            vector,
            vector,
            ct.c_size_t,
            triangles,
        ]
        lib.lunar_write_obj_v1.restype = ct.c_int
    except (OSError, AttributeError) as error:
        if choice == "native":
            raise RuntimeError(f"Build the LunarObj target at {path}") from error
        warnings.warn(f"Falling back to Python OBJ export: {error}", RuntimeWarning, stacklevel=2)
        return None
    return lib.lunar_write_obj_v1


def write_native(path: Path, mesh: Mesh) -> bool:
    """Return False only if the optional shared library is unavailable."""
    writer = native_writer()
    if writer is None:
        return False

    filename = os.fsencode(path)
    if b"\0" in filename:
        raise ValueError("embedded null byte")
    count = len(mesh.vertices)
    faces = np.asarray(mesh.faces)
    if faces.ndim != 2 or faces.shape[1] != 3 or faces.dtype.kind not in "iu":
        raise ValueError("Expected triangular integer faces")
    if faces.size and (faces.min() < 0 or faces.max() >= min(count, 2**31)):
        raise ValueError("OBJ face index outside the vertex table")
    faces = np.require(faces, dtype=np.int32, requirements=["C", "A"])

    def coordinates(values: np.ndarray, width: int) -> np.ndarray:
        """Check the shape and memory layout before passing coordinates to C++."""
        data = np.require(values, dtype=np.float64, requirements=["C", "A"])
        if data.shape != (count, width):
            raise ValueError(f"Expected {count} rows of {width} OBJ coordinates")
        return data

    vertices = coordinates(mesh.vertices, 3)
    uv = coordinates(mesh.uv, 2)
    normals = coordinates(mesh.normals, 3)
    code = writer(
        filename,
        (path.parent / "lunar.mtl").exists(),
        count,
        vertices,
        uv,
        normals,
        len(faces),
        faces,
    )
    if code:
        raise OSError(code, os.strerror(code), path)
    return True
