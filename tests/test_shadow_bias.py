"""Grazing sunlight on a loose rock in the Mons Mouton reverse drive."""

from types import SimpleNamespace

import numpy as np
import pytest

from lunar_sim.cli import parser
from lunar_sim.photometry import MODELS
from lunar_sim.render import RaySensors
from lunar_sim.terrain import Mesh
from lunar_sim.world import Config


def test_neighboring_rock_facet_blocks_grazing_sunlight() -> None:
    """Detect a millimetre-scale obstruction beside the camera hit."""
    # Pixel (589, 134) in the 640 x 360 left camera at 7.248 s. Keep the
    # original ENU coordinates so float32 ray precision matches the drive.
    eye = np.array([-5.4205692136, -0.2434378981, 1.2258074932])
    ray = np.array([[0.8355735767, -0.4817344549, -0.2640998160]])
    sun = np.array([-0.4998189338, 0.8608001134, 0.0959385125])
    vertices = np.array(
        [
            [-1.58288774, -2.45933387, 0.02853412],
            [-1.58891321, -2.45002295, 0.01613519],
            [-1.58596017, -2.45986588, 0.00998863],
            [-1.59715544, -2.45439625, 0.00178491],
        ]
    )
    # Use the untextured path to isolate visibility from rock normal maps.
    scene = SimpleNamespace(
        cfg=SimpleNamespace(yaw=0),
        spawn_z=0,
        rover=None,
        far=Mesh(vertices, np.array([[0, 1, 2]]), vertices[:, :2]),
        window=SimpleNamespace(tiles={}),
        sun=SimpleNamespace(direction=sun),
    )

    def radiance(with_neighbor: bool) -> float:
        """Measure the original hit with or without the adjacent occluder."""
        sensor = RaySensors(scene)
        if with_neighbor:
            # The adjacent triangle intercepts sunlight just 1.05 mm from
            # the hit. A 0.2 mm normal offset jumps over this obstruction.
            sensor.add("distant", Mesh(vertices, np.array([[3, 2, 1]]), vertices[:, :2]))
        valid, distance, values = sensor._samples(eye, ray, 640, ["hapke"], 1)
        assert valid[0] and distance[0] == pytest.approx(4.586789)
        return values["hapke"][0]

    assert radiance(False) > 0
    assert radiance(True) == 0


def ridge_scene(height: float, moving: bool) -> RaySensors:
    """A low ridge 1 m sunward of a 10 cm high, flat rock face."""
    vertices = np.array(
        [
            [-3.0, -3.0, 0.0],
            [3.0, -3.0, 0.0],
            [0.0, 4.0, 0.0],
            [1.0, -1.0, 0.0],
            [1.0, 1.0, 0.0],
            [1.0, 1.0, height],
            [1.0, -1.0, height],
        ]
    )
    faces = np.array([[0, 1, 2], [3, 5, 4], [3, 6, 5]])
    surface = Mesh(vertices, faces, vertices[:, :2])
    v = np.array([[-0.06, -0.06, 0.1], [0.06, -0.06, 0.1], [0.0, 0.06, 0.1]])
    stone = Mesh(v, np.array([[0, 1, 2]]), v[:, :2], normal_groups=np.arange(3))
    return rock_sensor(surface, stone, moving)


def rock_sensor(surface: Mesh, stone: Mesh, moving: bool) -> RaySensors:
    """Build a sensor with the same stone as fixed or moving geometry."""
    scene = SimpleNamespace(
        cfg=SimpleNamespace(yaw=0, seed=42, rock_shadows="facet"),
        spawn_z=0,
        rover=None,
        far=surface,
        window=SimpleNamespace(tiles={}),
        sun=SimpleNamespace(direction=np.array([1.0, 0.0, 0.2]) / np.sqrt(1.04)),
        loose_rocks={"test": SimpleNamespace(mesh=stone, pose=np.eye(4))} if moving else {},
    )
    sensor = RaySensors(scene)
    if not moving:
        sensor.add("rock", stone)
    return sensor


@pytest.mark.parametrize("moving", [False, True])
def test_distant_ridge_splits_one_rock_triangle(moving: bool) -> None:
    """Test a sloping shadow line at multiple points on one facet."""
    # At x=40 m a solar ray has risen 8 m. The sloping crest therefore
    # projects a shadow up to z=0.15+0.5*y on the vertical face at x=0.
    ridge = np.array([[40, -1, 7.65], [40, 1, 8.65], [40, 0, 0]])
    face = np.array([[0, -0.3, 0], [0, 0.3, 0], [0, 0, 0.2]])
    tri = np.array([[0, 1, 2]])
    sensor = rock_sensor(
        Mesh(ridge, tri, ridge[:, 1:]),
        Mesh(face, tri, face[:, 1:], normal_groups=np.arange(3)),
        moving,
    )
    # Each camera ray intersects the same triangle. At 14.5 and 15.5 cm
    # samples at the same height straddle the projected shadow line.
    y, z = np.meshgrid([-0.02, 0, 0.02], [0.01, 0.05, 0.1, 0.135, 0.145, 0.155, 0.18])
    eye = np.array([1.0, 0.0, 0.1])
    rays = np.column_stack((np.zeros(y.size), y.ravel(), z.ravel())) - eye
    ranges = np.linalg.norm(rays, axis=1)
    valid, distance, values = sensor._samples(eye, rays / ranges[:, None], 640, MODELS, 1)
    assert valid.all()
    np.testing.assert_allclose(distance, ranges, rtol=1e-6)
    for model in MODELS:
        np.testing.assert_array_equal(values[model].reshape(y.shape) > 0, z > 0.15 + 0.5 * y)


def sample(sensor: RaySensors, mode: str, count: int = 1, x: float = 0) -> np.ndarray:
    """Measure all reflectance models at a specified point on the rock."""
    sensor.scene.cfg.rock_shadows = mode
    valid, distance, values = sensor._samples(
        np.array([x, 0.0, 1.0]), np.array([[0.0, 0.0, -1.0]]), 64, MODELS, count
    )
    assert valid[0] and distance[0] == pytest.approx(0.9)
    return np.array([values[key][0] for key in MODELS])


@pytest.mark.parametrize("moving", [False, True])
def test_shallow_shadow_exposed_tip_and_full_occlusion(moving: bool) -> None:
    """Distinguish exposed rock tips from shadows projected onto the ground."""
    # At x=1 the ground ray is 20 cm high, and the rock ray is 30 cm high.
    # No shadow, shallow shadow and full shadow exercise both visibility tests.
    clear = ridge_scene(0.15, moving)
    shallow = ridge_scene(0.25, moving)
    deep = ridge_scene(0.35, moving)
    reference = sample(clear, "facet")
    assert np.all(reference > 0)
    np.testing.assert_array_equal(sample(clear, "ground"), reference)
    np.testing.assert_array_equal(sample(shallow, "facet"), reference)
    assert np.all(sample(shallow, "ground") == 0)
    for mode in ("ground", "facet"):
        assert np.all(sample(deep, mode) == 0)
    if moving:
        pose = np.eye(4)
        pose[0, 3] = -0.5
        shallow.update_rocks({"test": pose})
        np.testing.assert_allclose(sample(shallow, "ground", x=-0.5), reference, rtol=1e-6)


def test_partial_disk_samples_are_occluded_individually() -> None:
    """Integrate partial occlusion across the solar disk."""
    sensor = ridge_scene(0.2, False)
    tip = sample(sensor, "facet", 61)
    projected = sample(sensor, "ground", 61)
    assert np.all((projected > 0.35 * tip) & (projected < 0.65 * tip))


def test_rock_shadow_selection() -> None:
    """Check CLI defaults and validation for the shadow projection mode."""
    assert parser().parse_args(["run"]).rock_shadows == Config.rock_shadows == "facet"
    assert parser().parse_args(["snapshot", "--rock-shadows", "ground"]).rock_shadows == "ground"
    with pytest.raises(ValueError, match="rock_shadows"):
        Config(rock_shadows="unrecognized")


@pytest.mark.parametrize("moving", [False, True])
def test_terrain_projection_is_independent_of_rock_self_shadow_offset(moving: bool) -> None:
    """Resolve a distant shadow boundary despite a large world-space offset."""
    # A translated, sloping face needs a larger numerical normal offset than
    # one near the origin. A ridge 10 m away should still split two samples
    # only 0.2 mm apart vertically. Its crest is 2.1 m and dz/dx = 0.2.
    ridge = np.array([[1010, -1, 2.1], [1010, 1, 2.1], [1010, 0, 0.0]])
    face = np.array([[1000.125, -0.3, -0.025], [1000.125, 0.3, -0.025], [999.875, 0, 0.225]])
    tri = np.array([[0, 1, 2]])
    sensor = rock_sensor(
        Mesh(ridge, tri, ridge[:, 1:]),
        Mesh(face, tri, face[:, 1:], normal_groups=np.arange(3)),
        moving,
    )
    eye = np.array([1001.0, 0.0, 0.1])
    rays = np.array([[-1.0, 0.0, -0.0001], [-1.0, 0.0, 0.0001]])
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)
    valid, _, values = sensor._samples(eye, rays, 640, MODELS, 1)
    assert valid.all()
    for model in MODELS:
        np.testing.assert_array_equal(values[model] > 0, [False, True])
