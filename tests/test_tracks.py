"""Rendering uses the same metric depths as SCM, including across live updates."""

import struct
import xml.etree.ElementTree as ET
from collections.abc import Iterable
from pathlib import Path
from urllib.parse import unquote, urlparse

import numpy as np
import pytest

from lunar_sim.render import RaySensors
from lunar_sim.rover import Rover
from lunar_sim.terrain import RollingWindow
from lunar_sim.tracks import Tracks
from lunar_sim.world import Scene
from tools.track_demo import Bowl, example


def snapshot(cells: Iterable[tuple[int, int, float]], t: float = 1) -> bytes:
    """Encode a synthetic SCM snapshot with metric depths."""
    return struct.pack("<8sdd", b"LSCM0001", 0.02, t) + b"".join(
        struct.pack("<iif", *row) for row in cells
    )


def publish(
    scene: Scene, cells: Iterable[tuple[int, int, float]], t: float = 1
) -> tuple[list[ET.Element], list[str]]:
    """Replace the solver snapshot atomically and update the scene."""
    assert scene.tracks is not None
    path = scene.tracks.path
    assert path is not None
    temp = path.with_suffix(".tmp")
    temp.write_bytes(snapshot(cells, t))
    temp.replace(path)
    assert scene.needs_update(0, 0)
    return scene.update(0, 0)


def ranges(ray: RaySensors) -> np.ndarray:
    """Probe wheel depths on both sides of page and tile boundaries."""
    # Both the tile edge x=0 and the page boundary x=-2 cross the tracks.
    origins = np.array([[x, -1, 1] for x in (-2.01, -1.99, -0.01, 0.01, 1)])
    return ray._query(origins, np.tile([0, 0, -1], (len(origins), 1)))["tfar"]


def test_replacement_is_visual_only_and_load_dependent(tmp_path: Path) -> None:
    """Update visual depths without changing the soil contact mesh."""
    (tmp_path / "deformation.bin").write_bytes(snapshot([(0, -50, 0.1)]))
    scene = example(tmp_path, 96)
    scene.update(0, 0)
    assert scene.tracks is not None
    assert not scene.tracks.raw
    old = RaySensors(scene)
    contact = (tmp_path / "soil.bin").read_bytes()
    base = scene.models["lunar_0_0_-1"]
    assert base.find(".//collision[@name='rock_support']") is not None
    assert base.find(".//visual[@name='regolith']") is None
    cells = [
        (x, y, d)
        for x0, d in [(-100, 0.004), (0, 0.013)]
        for x in range(x0 - 4, x0 + 5)
        for y in range(-54, -45)
    ]
    added, removed = publish(scene, cells)
    assert added and removed and not scene.needs_update(0, 0)
    assert all(m.find(".//collision") is None for m in added)
    assert all(n.startswith("surface_") and n not in scene.models for n in removed)
    assert scene.models["lunar_0_0_-1"] is base
    assert (tmp_path / "soil.bin").read_bytes() == contact
    for model in added:
        for mesh in model.findall(".//visual/geometry/mesh/uri"):
            assert mesh.text is not None
            assert Path(unquote(urlparse(mesh.text).path)).is_file()
    loaded = RaySensors(scene)
    np.testing.assert_allclose(ranges(old), 1, atol=1e-6)
    expected = [1.004, 1.004, 1.013, 1.013, 1]
    np.testing.assert_allclose(ranges(loaded), expected, atol=1e-6)
    assert publish(scene, cells[::-1], 2) == ([], [])
    # Roll away and back. Neither the old exposure nor the support surface moves.
    scene.update(24, 0)
    scene.update(0, 0)
    np.testing.assert_allclose(ranges(RaySensors(scene)), expected, atol=1e-6)
    replay = Scene(scene.cfg, dem=Bowl())
    replay.window = RollingWindow(scene.terrain, scene.window.levels)
    replay.enable_tracks(scene.tracks.raw)
    replay.update(0, 0, export=False)
    publish(scene, [], 0)
    np.testing.assert_allclose(ranges(RaySensors(scene)), 1, atol=1e-6)
    np.testing.assert_allclose(ranges(loaded), expected, atol=1e-6)
    np.testing.assert_allclose(ranges(RaySensors(replay)), expected, atol=1e-6)


@pytest.mark.parametrize("soil", ["scm", "rigid", "bekker-wong"])
def test_only_scm_exports_deformation(tmp_path: Path, soil: str) -> None:
    """Enable deformation output only for SCM and preserve the initial pitch."""
    robot = ET.parse(Rover().write(tmp_path, soil, 0, (), 64, pitch=28))
    assert robot.findtext(".//deformation") == (
        str(tmp_path / "deformation.bin") if soil == "scm" else None
    )
    assert float(robot.findtext(".//initial_position", "")) == pytest.approx(np.radians(28))


@pytest.mark.parametrize(
    "raw",
    [
        b"",
        snapshot([]) + b"x",
        snapshot([(1, 1, np.nan)]),
        snapshot([(0, 0, -0.01)]),
        b"badmagic" + snapshot([])[8:],
    ],
)
def test_bad_surface_is_rejected(raw: bytes) -> None:
    """Reject malformed snapshots and invalid cell depths."""
    with pytest.raises(ValueError):
        Tracks(None).load(raw)
