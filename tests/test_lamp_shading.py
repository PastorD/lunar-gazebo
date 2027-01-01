"""Finite rover illumination on an untextured, vertical test face."""

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from numpy.typing import ArrayLike

from lunar_sim.lights import beam
from lunar_sim.photometry import MODELS, shade
from lunar_sim.render import RaySensors, unit
from lunar_sim.rover import Rover, transform
from lunar_sim.terrain import Mesh
from lunar_sim.world import Config, Scene

EYE = np.array([2.0, 0.0, 0.0])
NIGHT = unit(np.array([1.0, 0.0, -0.1]))


def triangle(x: float, y: float, width: float) -> Mesh:
    """Build a vertical triangular face at a known position."""
    vertices = np.array([[x, y - width, -1.0], [x, y + width, -1.0], [x, y, 1.0]])
    return Mesh(vertices, np.array([[0, 1, 2]]), vertices[:, 1:], normal_groups=np.arange(3))


def wall(tmp_path: Path, sun: np.ndarray = NIGHT, moving: Mesh | None = None) -> RaySensors:
    """Aim a sensor at a wall with optional moving geometry and sunlight."""
    return RaySensors(
        SimpleNamespace(
            cfg=SimpleNamespace(yaw=0, out=tmp_path, backend="cpu"),
            spawn_z=0,
            rover=None,
            far=triangle(0, 0, 4.0),
            window=SimpleNamespace(tiles={}),
            sun=SimpleNamespace(direction=sun),
            loose_rocks={"blocker": SimpleNamespace(mesh=moving, pose=np.eye(4))} if moving else {},
        )
    )


def lamp(y: float) -> tuple[np.ndarray, np.ndarray, float]:
    """Point a unit-power lamp at the origin from the given lateral offset."""
    position = np.array([2.0, y, 0.0])
    return position, -unit(position), 1.0


def sample(
    sensor: RaySensors, *lamps: tuple[np.ndarray, np.ndarray, float], disk: int = 1
) -> np.ndarray:
    """Measure one wall hit under each reflectance model."""
    valid, depth, frames = sensor._samples(
        EYE, np.array([[-1.0, 0.0, 0.0]]), 64, MODELS, disk, lamps
    )
    assert valid[0] and depth[0] == pytest.approx(2)
    return np.array([frames[key][0] for key in MODELS])


def test_solar_and_lamp_terms_are_independent(tmp_path: Path) -> None:
    """Check that the two lamps and the Sun contribute additively."""
    # This wall faces the Sun even at night. No distant mesh hides it.
    night = wall(tmp_path)
    day = wall(tmp_path, sun=unit(np.array([1.0, 0.0, 0.2])))
    left, right = lamp(1), lamp(-1)
    assert not sample(night, disk=7).any()
    position, axis, strength = left
    assert not sample(night, (position, -axis, strength)).any()
    # Embree's single-precision hit coordinates can shift the midpoint by a few ulps.
    a, b = sample(night, left), sample(night, right)
    assert np.all(a > 0)
    np.testing.assert_allclose(a, b, rtol=1e-6)
    np.testing.assert_allclose(sample(night, left, right, disk=7), a + b)
    np.testing.assert_allclose(sample(day, left, right), sample(day) + a + b)


def test_sun_visible_above_depressed_horizon(tmp_path: Path) -> None:
    """Illuminate a face with a low Sun visible above the local skyline."""
    sensor = wall(tmp_path, sun=unit(np.array([1.0, 0.0, -0.02])))
    sensor.scene.visibility = 1.0
    assert np.all(sample(sensor) > 0)


def test_survey_uses_terrain_horizon_before_export(tmp_path: Path) -> None:
    """Use the DEM horizon even before a scene file exists."""

    class Ridge:
        """Supply a flat surface with a depressed horizon."""

        product = "ridge"
        site = None
        datum = 0.0
        sources = ()

        def __call__(self, x: ArrayLike, y: ArrayLike) -> np.ndarray:
            """Return the height of a flat foreground."""
            return np.zeros(np.broadcast(x, y).shape)

        def horizon(
            self, azimuth: ArrayLike, radius: float
        ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
            """Return a fully covered horizon below the tangent plane."""
            angles = np.full(np.atleast_1d(azimuth).shape, -7.0)
            return angles, np.full_like(angles, 300.0), np.ones_like(angles, dtype=bool)

    scene = Scene(Config(out=tmp_path, hour=0, season=90), dem=Ridge())
    assert -6.5 < scene.sun.elevation_deg < 0
    assert scene.visibility == 1
    assert not (tmp_path / "scene.json").exists()


@pytest.mark.parametrize("kind", ["distant", "rock", "moving"])
@pytest.mark.parametrize("x", [1.0, 3.0])
def test_only_obstacles_between_surface_and_lamp_cast_shadows(
    tmp_path: Path, kind: str, x: float
) -> None:
    """Limit shadow rays to the segment between a hit and the lamp."""
    # The emitter at (2, 1, 0) illuminates the origin. A narrow blocker
    # intersects the light path at (x, x/2, 0), clear of the camera ray.
    blocker = triangle(x, x / 2, 0.15)
    sensor = wall(tmp_path, moving=blocker if kind == "moving" else None)
    if kind != "moving":
        sensor.add(kind, blocker)
    assert np.all((sample(sensor, lamp(1)) > 0) == (x > 2))
    assert np.all(sample(sensor, lamp(-1)) > 0)
    if kind == "moving" and x < 2:
        pose = np.eye(4)
        pose[1, 3] = 1.0
        sensor.update_rocks({"blocker": pose})
        assert np.all(sample(sensor, lamp(1)) > 0)


def test_per_hit_angles_and_power_on_cpu_and_compute(tmp_path: Path) -> None:
    """Compare each backend to the analytic beam at three points on the wall."""
    sensor = wall(tmp_path)
    points = np.array([[0, -0.4, 0], [0, 0, 0], [0, 0.3, 0]])
    rays = unit(points - EYE)
    source = lamp(1)
    position, axis, strength = source
    light = unit(position - points)
    power = beam(np.linalg.norm(position - points, axis=1), -(light @ axis), strength)
    assert np.all(power > 0)
    try:
        for backend in ("cpu", "gl"):
            sensor.scene.cfg.backend = backend
            valid, _, frames = sensor._samples(EYE, rays, 64, MODELS, 1, [source])
            assert valid.all()
            for model in MODELS:
                target = power * shade([1, 0, 0], light, -rays, model)
                np.testing.assert_allclose(frames[model], target, atol=2e-5, rtol=1e-4)
    finally:
        sensor.close()


def test_headlights_and_front_cameras_follow_chassis_together(tmp_path: Path) -> None:
    """Preserve illuminated images when the rover turns on a uniform plane."""
    # A uniform horizontal surface must look identical after the vehicle
    # translates and turns. A light fixed in world coordinates would miss it.
    vertices = np.array([[-60, -60, 0], [60, -60, 0], [0, 60, 0]], dtype=float)
    cfg = Config(out=tmp_path, width=64)
    sensor = RaySensors(
        SimpleNamespace(
            cfg=cfg,
            spawn_z=0.91,
            rover=Rover(),
            far=Mesh(vertices, np.array([[0, 1, 2]]), vertices[:, :2]),
            window=SimpleNamespace(tiles={}),
            sun=SimpleNamespace(direction=NIGHT),
        )
    )
    base = transform([6, -8, 0.91], [0, 0, np.pi / 2])
    mast = base @ transform([0.56, 0, 1.2], [0, 0.5, 0.9])
    for camera in cfg.cameras:
        cfg.headlights = False
        dark, depth = sensor.camera(camera)
        assert not dark[cfg.model].any()
        cfg.headlights = True
        lit, same_depth = sensor.camera(camera)
        np.testing.assert_array_equal(depth, same_depth)
        assert np.count_nonzero(lit[cfg.model]) > 500
        moved, _ = sensor.camera(camera, head=mast, base=base)
        np.testing.assert_allclose(moved[cfg.model], lit[cfg.model], atol=2e-5, rtol=1e-4)
