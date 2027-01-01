"""Sensor conventions, grazing sunlight and an optional full rover site test."""

import json
import os
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
from typing import Never

import numpy as np
import pytest

from lunar_sim import dem
from lunar_sim.cli import main
from lunar_sim.photometry import MODELS
from lunar_sim.render import RaySensors, camera_rays, display, scan_rays, snapshot
from lunar_sim.rover import CAMERAS
from lunar_sim.terrain import Mesh
from lunar_sim.world import Config, Scene


@pytest.mark.parametrize("flag", ["--until", "--timeout", "--photo-hz", "--clear-radius"])
@pytest.mark.parametrize("value", ["nan", "inf"])
def test_nonfinite_run_controls(monkeypatch: pytest.MonkeyPatch, flag: str, value: str) -> None:
    """Reject nonfinite run settings before starting a simulation."""
    monkeypatch.setattr("sys.argv", ["lunar", "run", flag, value])
    with pytest.raises(SystemExit) as exc:
        main()
    assert exc.value.code == 2


def test_pinhole_enu_and_subpixels() -> None:
    """Check unit ray directions and the sign of subpixel offsets."""
    rays = camera_rays(64, np.pi / 2)
    assert rays.shape == (36, 64, 3)
    np.testing.assert_allclose(np.linalg.norm(rays, axis=-1), 1)
    assert np.all(rays[0, 0] > 0)  # +x forward, +y left, +z up
    np.testing.assert_allclose(rays[0, 0], rays[-1, -1] * [1, -1, -1])
    shifted = camera_rays(64, np.pi / 2, (0.25, 0.25))
    assert shifted[18, 32, 1] < rays[18, 32, 1] and shifted[18, 32, 2] < rays[18, 32, 2]


def test_os1_uniform_grid() -> None:
    """Verify lidar channel endpoints and uniform azimuth spacing."""
    rays = scan_rays(dict(columns=1024, channels=128, vertical_min_deg=-22, vertical_max_deg=22))
    assert rays.shape == (128, 1024, 3)
    np.testing.assert_allclose(np.linalg.norm(rays, axis=-1), 1)
    np.testing.assert_allclose(np.degrees(np.arcsin(rays[[0, -1], 0, 2])), [-22, 22])
    a = np.arctan2(rays[0, :, 1], rays[0, :, 0])
    np.testing.assert_allclose(np.unwrap(a), np.arange(1024) * np.pi / 512)


def test_tone_curve() -> None:
    """Map radiance to monotonically increasing, clipped display values."""
    gray = display(np.array([-1, 0, 0.01, 0.1, 10.0, 1.0e8]))
    assert gray.dtype == np.uint8 and gray[0] == gray[1] == 0 and gray[-1] == 255
    assert np.all(np.diff(gray.astype(int)[1:]) > 0)


def test_partial_disk_above_horizon() -> None:
    """Compare integrated illumination to a half-visible solar disk."""
    # The central solar ray is parallel to an untextured horizontal surface.
    v = np.array([[-10, -10, 0], [10, -10, 0], [0, 10, 0]], dtype=float)
    scene = SimpleNamespace(
        cfg=SimpleNamespace(yaw=0),
        spawn_z=0,
        rover=None,
        far=Mesh(v, np.array([[0, 1, 2]]), v[:, :2]),
        window=SimpleNamespace(tiles={}),
        sun=SimpleNamespace(direction=np.array([1.0, 0.0, 0.0])),
    )
    sensor = RaySensors(scene)

    def value(count: int) -> float:
        """Evaluate the overhead Lambertian pixel for a given disk sample count."""
        ok, d, if_values = sensor._samples(
            np.array([0.0, 0.0, 2.0]), np.array([[0.0, 0.0, -1.0]]), 64, ["lambert"], count
        )
        assert ok[0] and d[0] == pytest.approx(2)
        return if_values["lambert"][0]

    assert value(1) == 0
    # Mean positive projected height of a disk of radius r is 2r/(3*pi).
    assert value(127) == pytest.approx(0.12 * 2 * np.radians(0.2666) / (3 * np.pi), rel=0.04)


@pytest.mark.skipif(
    not os.getenv("LUNAR_DEM_CACHE"),
    reason="set LUNAR_DEM_CACHE to run with local data",
)
def test_mouton_rover(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Check rover geometry, sensor exports and stereo depth on cached Mouton data."""

    def offline(*args: object, **kwargs: object) -> Never:
        """Fail on any attempt to fetch missing terrain data."""
        pytest.fail("place ldem.img and A310_GLDELEV_005.tif in LUNAR_DEM_CACHE")

    monkeypatch.setattr(dem, "urlopen", offline)
    cfg = Config(
        cache=Path(os.environ["LUNAR_DEM_CACHE"]),
        out=tmp_path,
        width=96,
        aa=2,
        quality="fast",
        cameras=CAMERAS,
        soil="scm",
    )
    scene = Scene(cfg)
    assert scene.dem.datum == pytest.approx(6417.352343, abs=1e-4)
    assert scene.rover is not None
    assert scene.rover.aperture().sum() == 38484
    sdf = ET.parse(scene.build())
    metadata = json.loads((tmp_path / "scene.json").read_text())
    assert metadata["dem_interpolation"] == "cubic_bspline"
    assert metadata["site"] == "A310"
    assert metadata["dem_product"] == "PGDA 104"
    assert metadata["dem_sources"] == scene.dem.sources
    assert sdf.findtext("world/gravity") == "0 0 -1.62"
    assert sdf.findtext("world/physics/real_time_factor") == "1.0"
    assert sdf.find("world/plugin[@name='lunar::BenchmarkSystem']") is None
    assert scene.loose_rocks
    names = [m.get("name") for m in sdf.findall("world/model")]
    assert len(set(names)) == len(names)
    assert set(names) == set(scene.window.tiles) | {scene.far_name} | set(scene.loose_rocks)
    assert not sdf.findall(".//collision[@name='regolith_collision']")
    assert sdf.findall(".//collision[@name='rock_support']")
    assert sdf.findall(".//collision[@name='rock_collision']")
    robot = ET.parse(tmp_path / "rover.urdf")
    assert len(robot.findall(".//sensor[@type='camera']")) == 4
    assert len(robot.findall(".//sensor[@type='gpu_lidar']")) == 1
    assert len(robot.findall(".//plugin[@name='lunar::SoilSystem']/wheel")) == 6
    assert snapshot(scene, MODELS, disc_samples=3) > 32000
    with np.load(tmp_path / "os1.npz") as scan:
        assert not np.isfinite(scan["ranges_m"][~scene.rover.aperture()]).any()
        np.testing.assert_allclose(
            np.linalg.norm(scan["xyz_sensor_m"], axis=-1),
            scan["ranges_m"],
            rtol=1e-6,
            equal_nan=True,
        )
    with (
        np.load(tmp_path / "stereo_left.npz") as left,
        np.load(tmp_path / "stereo_right.npz") as right,
    ):
        assert np.linalg.norm(
            left["world_from_camera"][:3, 3] - right["world_from_camera"][:3, 3]
        ) == pytest.approx(0.4)
        np.testing.assert_allclose(
            left["world_from_optical"][:3, 2], left["world_from_camera"][:3, 0], atol=1e-10
        )
        for model in MODELS:
            assert left[model].shape == (54, 96)
            assert np.isfinite(left[model]).all() and left[model].max() > 0
        assert not np.allclose(left["hapke"], right["hapke"])
        assert not np.allclose(left["hapke"], left["lroc4"])
        _, depth = RaySensors(scene).camera("stereo_left")
        cfg.aa = 1
        _, center = RaySensors(scene).camera("stereo_left")
        np.testing.assert_allclose(depth, center, equal_nan=True)


def test_integrated_compute_image(tmp_path: Path) -> None:
    """EGL parity through the actual shadow and subpixel integration path."""
    from lunar_sim.rover import Rover

    v = np.array([[-10, -10, 0], [10, -10, 0], [0, 10, 0]], dtype=float)
    cfg = Config(out=tmp_path, pitch=30, aa=2, width=64, disc_samples=3)
    scene = SimpleNamespace(
        cfg=cfg,
        spawn_z=0.91,
        rover=Rover(),
        far=Mesh(v, np.array([[0, 1, 2]]), v[:, :2]),
        window=SimpleNamespace(tiles={}),
        sun=SimpleNamespace(direction=np.array([0.0, 0.8, 0.6])),
    )
    sensor = RaySensors(scene)
    try:
        cpu, depth = sensor.camera("stereo_left", models=MODELS)
        cfg.backend = "gl"
        compute, depth_gl = sensor.camera("stereo_left", models=MODELS)
        assert np.isfinite(depth).sum() > 100
        np.testing.assert_array_equal(depth, depth_gl)
        assert (tmp_path / "renderer.txt").read_text().strip()
        for model in MODELS:
            assert np.max(cpu[model]) > 0
            np.testing.assert_allclose(cpu[model], compute[model], atol=2e-5, rtol=1e-4)
    finally:
        sensor.close()
