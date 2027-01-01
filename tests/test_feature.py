"""Regression tests for isolated simulator camera examples."""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from tools.feature import CASES, example, render, world


def test_camera_pair(tmp_path: Path) -> None:
    """Compare rendered and exported camera geometry at two mesh resolutions."""
    scene, tile, info = example(tmp_path, **CASES["block"], width=128, aa=1)
    assert info["rock_faces"] == 5120
    render(scene, info)
    with Image.open(tmp_path / "hapke.png") as frame:
        assert frame.size == (128, 72)
        assert np.asarray(frame).std() > 5
    sdf = ET.parse(world(scene, tile, info))
    assert sdf.findtext(".//sensor/topic") == "/feature/image"
    assert sdf.findtext(".//sensor/camera/image/width") == "128"
    assert (tmp_path / "patch_rock.obj").is_file()
    coarse = example(tmp_path, **CASES["coarse"])[2]
    assert coarse["rock_faces"] == 320
    assert coarse["camera_xyz"] == info["camera_xyz"]


def test_erosion(tmp_path: Path) -> None:
    """Check that ageing reduces relief and ejecta and coarse grids cull small rocks."""
    fresh, worn, old = [example(tmp_path, **CASES[name])[2] for name in ("fresh", "worn", "old")]
    assert fresh["relief_m"] > worn["relief_m"] > old["relief_m"]
    assert fresh["fragments"] > worn["fragments"] > old["fragments"] == 0
    with pytest.raises(ValueError, match="culled"):
        example(tmp_path, "rock", diameter=0.1, step=0.25)
