"""Rock generation, collision filtering, streaming and sensor consistency."""

import json
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Protocol

import numpy as np
import pytest
from numpy.typing import ArrayLike

from lunar_sim.render import RaySensors, scan_rays
from lunar_sim.rover import transform
from lunar_sim.terrain import FIXED_DIAMETER, Level, LooseRock, RollingWindow, Terrain
from lunar_sim.world import Config, Scene
from tools import compare_os1
from tools.rock_contact import drop_world, field


class SceneFactory(Protocol):
    """Build a flat rock scene with the requested contact and streaming options."""

    def __call__(self, *, soil: str = "rigid", stream_rocks: bool = False) -> Scene:
        """Create a fresh scene for each test."""
        ...


@pytest.fixture
def make_scene(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> SceneFactory:
    """Build a repeatable rock field over a flat DEM for each configuration."""

    class FlatDEM:
        """Provide a level reference surface with identifiable metadata."""

        sources = {"test": "flat"}

        def __call__(self, x: ArrayLike, y: ArrayLike) -> float:
            """Return the reference height for every location."""
            return 0.0

    monkeypatch.setattr("lunar_sim.world.PolarDEM", lambda *_: FlatDEM())

    def create(*, soil: str = "rigid", stream_rocks: bool = False) -> Scene:
        """Populate a test scene for one contact method and streaming mode."""
        cfg = Config(
            out=tmp_path, quality="fast", sensors=False, soil=soil, stream_rocks=stream_rocks
        )
        return field(Scene(cfg))

    return create


@pytest.mark.parametrize("soil", ["rigid", "bekker-wong", "scm"])
def test_contact_layers_and_inertia(make_scene: SceneFactory, soil: str) -> None:
    """Check collider masks, support geometry and loose rock inertia."""
    scene = make_scene(soil=soil)
    sdf = ET.parse(drop_world(scene))
    assert set(scene.loose_rocks) == {"loose_6", "loose_7"}
    mask = "surface/contact/collide_bitmask"
    for name, body in scene.loose_rocks.items():
        model = sdf.find(f"world/model[@name='{name}']")
        assert model is not None
        assert model.findtext("static") == "false"
        assert len(model.findall("link")) == len(model.findall("link/collision")) == 1
        assert model.findtext("link/collision/" + mask) == "3"
        size = np.fromstring(model.findtext("link/collision/geometry/box/size", ""), sep=" ")
        np.testing.assert_allclose(size, body.size)
        p = np.fromstring(model.findtext("pose", ""), sep=" ")
        assert p[2] - size[2] / 2 == pytest.approx(0.0005)
        assert p[2] + body.mesh.vertices[:, 2].min() == pytest.approx(0.0005)
        m = float(model.findtext("link/inertial/mass", ""))
        assert 5 < m < 15
        for i, j, k in [(0, 1, 2), (1, 2, 0), (2, 0, 1)]:
            axis = "xyz"[i] * 2
            moment = float(model.findtext("link/inertial/inertia/i" + axis, ""))
            assert moment == pytest.approx(m * (size[j] ** 2 + size[k] ** 2) / 12)

    tile = next(t for t in scene.window.tiles.values() if t.rocks)
    model = scene.models[tile.name]
    assert model.findtext("static") == "true"
    assert tile.fixed_mesh.vertices[:, 2].min() < 0 < tile.fixed_mesh.vertices[:, 2].max()
    assert tile.fixed_mesh.vertices[:, 1].min() > 2  # no embedded copies of either loose stone
    fixed = model.find("link/collision[@name='rock_collision']")
    assert fixed is not None
    assert fixed.findtext(mask) == "3"
    assert fixed.findtext("geometry/mesh/uri") == model.findtext(
        "link/visual[@name='rock']/geometry/mesh/uri"
    )
    assert scene.far_name is not None
    assert scene.models[scene.far_name].find(".//collision") is None
    if soil == "rigid":
        assert model.findtext("link/collision[@name='regolith_collision']/" + mask) == "3"
    else:
        assert model.findtext("link/collision[@name='rock_support']/" + mask) == "2"
        assert model.find("link/collision[@name='regolith_collision']") is None
        assert scene.rover is not None
        urdf = ET.parse(scene.rover.write(scene.cfg.out, soil, 0, (), 64, False))
        for wheel in scene.rover.wheels:
            assert urdf.findtext(f"gazebo[@reference='{wheel}']/collision/" + mask) == "1"


def test_diameter_boundary_and_surface_clearance_across_a_seam() -> None:
    """Split loose and fixed rocks at the cutoff and seat a rock across two tiles."""

    def ground(x: float | np.ndarray, y: float | np.ndarray) -> float | np.ndarray:
        """Evaluate the slope on both sides of the tile seam."""
        return 0.32 * x - 0.21 * y

    class Slope(Terrain):
        """Place one rock on each side of the fixed-diameter threshold."""

        def _background(self, i: int, j: int) -> tuple[tuple[float, float, float, int, None], ...]:
            if i == j == 0:
                return ((0.01, 1, 0.249, 7, None), (1, 2, 0.25, 4, None))
            return ()

    assert FIXED_DIAMETER == 0.25
    window = RollingWindow(Slope(ground, roughness=0, crater_density=0), (Level(8, 64, 1),))
    tiles, _ = window.update(0, 0)
    tile = next(t for t in tiles if t.rocks)
    assert tile.fixed_mesh.vertices[:, 0].min() > 0.75
    (rock,) = (r for r in tile.rocks if r.diameter < FIXED_DIAMETER)
    body = LooseRock.on_surface(rock, tile, window)
    x, y, z = (body.mesh.vertices + body.pose[:3, 3]).T
    assert x.min() < 0 < x.max()
    assert np.min(z - ground(x, y)) >= 0.00049
    for i in (-0.5, 0.5):
        for j in (-0.5, 0.5):
            x, y, z = body.pose[:3, 3] + body.size * (i, j, -0.5)
            assert z >= ground(x, y) + 0.00049


def test_displaced_stone_survives_parking_and_tile_retirement(
    make_scene: SceneFactory,
) -> None:
    """Restore the displaced pose exactly once after leaving and revisiting a tile."""
    scene = make_scene(stream_rocks=True)
    name = "loose_7"
    pose = scene.loose_rocks[name].pose.copy()
    pose[:2, 3] += [0.55, 0.20]
    pose[:2, :2] = [[0, -1], [1, 0]]
    scene.sync_rock_poses({name: pose})
    assert not scene.needs_update(1.9, 0)
    assert scene.needs_update(2.1, 0)
    _, removed = scene.update(9.2, 0)
    assert name not in removed and name in scene.loose_rocks  # within retirement radius
    _, removed = scene.update(11.5, 0)
    assert name in removed and name not in scene.loose_rocks
    assert sum(name in names for _, names, _ in scene.parked.values()) == 1
    assert name not in scene.models
    scene.update(40, 0)
    assert not scene.loose_rocks and not scene.parked
    added, _ = scene.update(0, 0)
    assert sum(m.get("name") == name for m in added) == 1
    assert not scene.parked
    np.testing.assert_allclose(scene.loose_rocks[name].pose, pose)
    sdf_pose = np.fromstring(scene.models[name].findtext("pose", ""), sep=" ")
    np.testing.assert_allclose(sdf_pose, [*pose[:3, 3], 0, 0, np.pi / 2])


def test_photometric_depth_moves_with_rock_without_a_ghost(
    make_scene: SceneFactory,
) -> None:
    """Remove the old depth hit when a stone enters a different ray."""
    scene = make_scene()
    sensor = RaySensors(scene)
    pose = scene.loose_rocks["loose_7"].pose.copy()
    x, y = pose[:2, 3]
    origin = np.array([x + 0.25, y, 2.0])
    rays = np.array([[-0.25, 0, -2.0], [0.25, 0, -2.0]])
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)

    def heights() -> np.ndarray:
        """Recover world heights at the original and displaced rock locations."""
        ok, depth, pixels = sensor._samples(origin, rays, 64, ["lambert"], 1)
        assert ok.all() and np.isfinite(pixels["lambert"]).all()
        return origin[-1] + rays[:, 2] * depth

    before = heights()
    pose[0, 3] += 0.5
    sensor.update_rocks({"loose_7": pose})
    after = heights()
    assert before[0] > 0.15 and after[1] > 0.15
    np.testing.assert_allclose([before[1], after[0]], 0, atol=1e-6)


def test_os1_recast_restores_displaced_stone(
    make_scene: SceneFactory, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Compare lidar recasts to ray hits and reject mismatched replay metadata."""
    scene = make_scene(stream_rocks=True)
    sensor = RaySensors(scene)
    pose = scene.loose_rocks["loose_7"].pose.copy()
    pose[0, 3] += 0.5
    # Aim a clear beam straight down over the destination, initially empty.
    x, y = pose[:2, 3]
    lidar = transform((x, y, 2), (0, np.pi / 2, 0))
    assert scene.rover is not None
    head = lidar @ np.linalg.inv(scene.rover.sensor_in_head("os1_rev8"))
    before, _ = sensor.scan(head)
    sensor.update_rocks({"loose_7": pose})
    after, _ = sensor.scan(head)
    assert before[64, 0] - after[64, 0] > 0.15

    # The lidar distance-only path must agree with the full camera hit query,
    # including occlusion by a moving rock and the native scan range limits.
    mask = scene.rover.aperture()
    profile = scene.rover.profile
    actual_pose = sensor.pose("os1_rev8", head)
    rays = scan_rays(profile)[mask] @ actual_pose[:3, :3].T
    expected = sensor._query(np.broadcast_to(actual_pose[:3, 3], rays.shape), rays)["tfar"]
    expected[(expected < profile["min_range_m"]) | (expected > profile["max_range_m"])] = np.nan
    np.testing.assert_array_equal(after[mask], expected)

    meta = {"config": vars(scene.cfg), "dem_sources": scene.dem.sources}
    (tmp_path / "scene.json").write_text(json.dumps(meta, default=str))
    np.savez(
        tmp_path / "os1_gazebo.npz",
        world_from_head=head,
        world_from_base=np.eye(4),
        ranges_m=after,
        rock_names=["loose_7"],
        rock_poses=[pose],
        stamp=1.0,
        pose_stamp=1.0,
    )
    monkeypatch.setattr(compare_os1, "Scene", lambda cfg: field(Scene(cfg)))
    compare_os1.compare(tmp_path)
    with np.load(tmp_path / "os1_residuals.npz") as result:
        np.testing.assert_allclose(result["reference_m"], after, equal_nan=True)
    with np.load(tmp_path / "os1_gazebo.npz") as record:
        incomplete = {key: record[key] for key in record.files if key != "world_from_base"}
    np.savez(tmp_path / "os1_gazebo.npz", **incomplete)
    with pytest.raises(ValueError, match="world_from_base"):
        compare_os1.compare(tmp_path)
    meta["dem_sources"] = {"test": "other-grid"}
    (tmp_path / "scene.json").write_text(json.dumps(meta, default=str))
    with pytest.raises(ValueError, match="DEM sources differ"):
        compare_os1.compare(tmp_path)
