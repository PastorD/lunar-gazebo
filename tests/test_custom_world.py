"""Contract between robot descriptions, rolling worlds and terrain photometry."""

import os
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Never

import numpy as np
import pytest
from numpy.typing import ArrayLike

from lunar_sim import cli
from lunar_sim.mounts import cameras_for, mount_for
from lunar_sim.render import RaySensors
from lunar_sim.robot import load_robot
from lunar_sim.rover import transform
from lunar_sim.world import Config, Scene

SCOUT = Path(__file__).parents[1] / "examples/scout.urdf"


@pytest.mark.parametrize(
    "command",
    [
        "build --world-only --robot a.urdf",
        "run --follow my_vehicle",
        "snapshot --robot a.urdf",
        "run --robot a.urdf --speed 0.4",
        "build --world-only --soil scm",
        "run --world-only --record",
        "build --spawn-height 1.0",
        "build --robot a.urdf --spawn-height nan",
    ],
)
def test_bad_flags_are_rejected_before_fetching_dem(
    monkeypatch: pytest.MonkeyPatch, command: str
) -> None:
    """Fail conflicting world and rover arguments during CLI parsing."""
    monkeypatch.setattr("sys.argv", ["lunar", *command.split()])
    with pytest.raises(SystemExit) as exc:
        cli.main()
    assert exc.value.code == 2


def test_camera_uses_moving_ancestor_and_fixed_offsets(tmp_path: Path) -> None:
    """Compose the turret rotation with the camera housing and sensor offsets."""
    path = tmp_path / "camera.urdf"
    path.write_text("""<robot name="turntable">
      <link name="body"/><link name="turret"/><link name="housing"/>
      <joint name="pan" type="continuous"><parent link="body"/><child link="turret"/>
        <origin xyz="0 0 1"/><axis xyz="0 0 1"/></joint>
      <joint name="lens" type="fixed"><parent link="turret"/><child link="housing"/>
        <origin xyz="0.2 0 0"/></joint>
      <gazebo reference="housing"><sensor name="nav" type="camera">
        <pose degrees="true">0.1 0 0 0 90 0</pose>
        <camera><image><width>120</width><height>90</height></image></camera>
      </sensor></gazebo>
    </robot>""")
    robot = load_robot(path)
    cam = cameras_for(robot)["nav"]
    assert cam.mount.link == "turret"
    assert (cam.width, cam.height) == (120, 90)
    base = transform([4, 5, 6], [0, 0, 0])
    assert cam.mount.world(base, {}) is None
    links = {"turret": transform([0, 0, 1], [0, 0, np.pi / 2])}
    pose = cam.mount.world(base, links)
    assert pose is not None
    np.testing.assert_allclose(pose[:3, 3], [4, 5.3, 7])
    np.testing.assert_allclose(pose[:3, 0], [0, 0, -1], atol=1e-10)
    housing = mount_for(robot, "housing").world(base, links)
    assert housing is not None
    np.testing.assert_allclose(housing[:3, 3], [4, 5.2, 7])


def test_custom_and_empty_modes_do_not_require_demo(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Build custom and empty scenes without constructing the example rover."""

    def no_demo() -> Never:
        """Fail if scene construction tries to instantiate the built-in rover."""
        pytest.fail("Custom worlds must not instantiate the example rover")

    monkeypatch.setattr("lunar_sim.world.Rover", no_demo)

    class FlatDEM:
        """Supply a level surface without any DEM downloads."""

        product = "flat"
        site = None
        datum = 0.0
        sources = ()

        def __call__(self, x: ArrayLike, y: ArrayLike) -> np.ndarray:
            """Return zero elevation at all coordinates."""
            return np.zeros(np.broadcast(x, y).shape)

        def horizon(
            self, azimuth: ArrayLike, radius: float
        ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
            """Place a level horizon at the requested range."""
            angles = np.zeros_like(np.atleast_1d(azimuth), dtype=float)
            return angles, angles + radius, np.ones_like(angles, dtype=bool)

    flat = FlatDEM()
    scene = Scene(Config(out=tmp_path, robot=SCOUT, spawn_height=0.5), dem=flat)
    assert scene.spawn_z == 0.5 and scene.tracked_model == "scout"
    assert scene.cameras["bow_camera"].frame == "bow_optical_frame"
    fixed = Scene(Config(out=tmp_path, world_only=True, stream_rocks=True), dem=flat)
    assert fixed.tracked_model is None and not fixed.cfg.stream_rocks
    bare = Scene(
        Config(out=tmp_path, world_only=True, follow="walker", stream_rocks=True), dem=flat
    )
    assert bare.cfg.stream_rocks
    assert bare.tracked_model == "walker" and not bare.cfg.cameras
    assert bare.robot is bare.rover is None


@pytest.mark.skipif(not os.getenv("LUNAR_DEM_CACHE"), reason="requires cached Mons Mouton DEM")
def test_mouton_custom_scm_and_camera(tmp_path: Path) -> None:
    """Check Scout placement, soil export and a 4:3 camera image at Mouton."""
    scene = Scene(
        Config(
            cache=Path(os.environ["LUNAR_DEM_CACHE"]),
            out=tmp_path,
            robot=SCOUT,
            soil="scm",
            quality="fast",
            stream_rocks=True,
        )
    )
    scene.enable_tracks()
    world = ET.parse(scene.build())
    assert world.findtext("world/include/name") == "scout"
    assert len(world.findall("world/include")) == 1
    assert not (tmp_path / "rover.urdf").exists()
    assert (tmp_path / "soil.bin").is_file()
    assert scene.spawn_z == pytest.approx(0.35)
    camera = scene.cameras["bow_camera"]
    assert camera.topic == "/scout/front/image"
    base = transform([0, 0, scene.spawn_z], [0, 0, 0])
    pose = camera.mount.world(base, {})
    assert pose is not None
    np.testing.assert_allclose(pose[:3, 3], [0.65, 0, 0.39], atol=1e-7)
    rays = RaySensors(scene)
    try:
        # Exercise a 4:3 image in addition to the native 16:9 example.
        camera.width, camera.height = 120, 90
        frames, distance = rays.camera("bow_camera", world_pose=pose)
        assert distance.shape == (90, 120)
        assert np.isfinite(distance).mean() > 0.25
        assert np.isfinite(frames["hapke"]).all() and frames["hapke"].std() > 0.0001
    finally:
        rays.close()
