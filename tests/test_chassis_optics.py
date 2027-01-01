"""Verify the physical apertures, Gazebo sensor poses and ROS optical frames together."""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from lunar_sim.lights import INNER, OUTER, RANGE, beam, world_lamps
from lunar_sim.rover import CAMERAS, Rover, transform
from lunar_sim.world import Config


def test_spotlight_mount_and_beam(tmp_path: Path) -> None:
    """Match exported lamp poses and attenuation to the render model."""
    rover = Rover()
    xml = ET.parse(rover.write(tmp_path, "rigid", 0, CAMERAS, 640))
    assert not xml.findall(".//light")
    xml = ET.parse(rover.write(tmp_path, "rigid", 0, CAMERAS, 640, lamp_power=12))
    lamps = xml.findall("gazebo[@reference='base_link']/light[@type='spot']")
    assert [node.get("name") for node in lamps] == ["headlight_left", "headlight_right"]
    for node, (xyz, axis, power) in zip(lamps, world_lamps(np.eye(4), 12), strict=True):
        np.testing.assert_allclose(
            np.fromstring(node.findtext("pose", ""), sep=" "), [*xyz, 0, 0, 0]
        )
        np.testing.assert_allclose(np.fromstring(node.findtext("direction", ""), sep=" "), axis)
        assert float(node.findtext("intensity", "")) == power
        assert node.findtext("cast_shadows") == "true"
        assert float(node.findtext("attenuation/range", "")) == RANGE
        assert float(node.findtext("spot/inner_angle", "")) == INNER
        assert float(node.findtext("spot/outer_angle", "")) == OUTER
    assert beam(1, 1, 12) > beam(2, 1, 12) > beam(2, np.cos(OUTER / 3), 12) > 0
    assert beam(RANGE, 1, 12) == beam(1, 0, 12) == 0


@pytest.mark.parametrize("intensity", [0, -1, np.inf, np.nan])
def test_lamp_power_validation(intensity: float) -> None:
    """Reject nonpositive and nonfinite spotlight intensities."""
    with pytest.raises(ValueError, match="headlight intensity"):
        Config(headlights=True, headlight_intensity=intensity)


def origin(node: ET.Element) -> np.ndarray:
    """Convert a URDF origin to a homogeneous transform."""
    pose = node.find("origin")
    assert pose is not None
    return transform(*(np.fromstring(pose.attrib[key], sep=" ") for key in ("xyz", "rpy")))


@pytest.mark.parametrize("pair,baseline,down", [("stereo", 0.40, 12), ("dashcam", 0.29, 24)])
def test_front_deck_cameras(tmp_path: Path, pair: str, baseline: float, down: float) -> None:
    """Align each camera, physical lens and optical frame on the front deck."""
    rover = Rover()
    xml = ET.parse(rover.write(tmp_path, "rigid", 0, CAMERAS, 640, pitch=30))
    body = xml.find("link[@name='base_link']")
    assert body is not None
    lenses = []
    for visual in body.findall("visual"):
        material = visual.find("material")
        assert material is not None
        if material.get("name") == "glass":
            lenses.append(origin(visual))
    for side, sign in (("left", 1), ("right", -1)):
        name = f"{pair}_{side}"
        assert rover.sensor_parent(name) == "base_link"
        sensor = xml.find(f"gazebo[@reference='base_link']/sensor[@name='{name}']")
        assert sensor is not None
        coords = np.fromstring(sensor.findtext("pose", ""), sep=" ")
        mount = transform(coords[:3], coords[3:])
        np.testing.assert_allclose(mount, rover.sensor_offset(name))
        x, y, z = mount[:3, 3]
        assert x > 0.86 and z > 0.261 and y == pytest.approx(sign * baseline / 2)
        tilt = np.radians(down)
        np.testing.assert_allclose(mount[:3, 0], [np.cos(tilt), 0, -np.sin(tilt)])
        # The lens is centered on the axis and recessed behind the aperture.
        lens = min(lenses, key=lambda pose: np.linalg.norm(pose[:3, 3] - coords[:3]))
        relative = np.linalg.inv(mount) @ lens
        assert -0.01 < relative[0, 3] < 0
        np.testing.assert_allclose(relative[1:3, 3], 0, atol=1e-12)
        np.testing.assert_allclose(relative[:3, 2], [1, 0, 0], atol=1e-12)
        frame = sensor.findtext("frame_id")
        assert frame is not None
        joint = xml.find(f"joint[@name='{frame}_joint']")
        assert joint is not None
        assert joint.find("parent[@link='base_link']") is not None
        optical = origin(joint)
        np.testing.assert_allclose(optical, rover.frames[frame])
        np.testing.assert_allclose(optical[:3, 3], coords[:3])
        np.testing.assert_allclose(optical[:3, :3], mount[:3, [1, 2, 0]] * [-1, -1, 1], atol=1e-12)


def test_optional_head_mount_preserves_lidar(tmp_path: Path) -> None:
    """Keep the lidar pose and aperture fixed when relocating cameras."""
    mast = Rover(camera_mount="mast")
    xml = ET.parse(mast.write(tmp_path, "scm", 0, CAMERAS, 320))
    for name in (*CAMERAS, "os1_rev8"):
        assert mast.sensor_parent(name) == "head_pitch_link"
        assert xml.find(f"gazebo[@reference='head_pitch_link']/sensor[@name='{name}']") is not None
    np.testing.assert_allclose(mast.sensor_in_head("stereo_left")[:3, 3], [0.2, 0.2, 0.1])
    deck = Rover(camera_mount="chassis")
    assert deck.sensor_parent("os1_rev8") == "head_pitch_link"
    np.testing.assert_allclose(mast.sensor_in_head("os1_rev8"), deck.sensor_in_head("os1_rev8"))
    np.testing.assert_array_equal(mast.aperture(), deck.aperture())
    with pytest.raises(ValueError, match="chassis"):
        deck.sensor_in_head("stereo_left")
    with pytest.raises(ValueError, match="camera_mount"):
        Rover(camera_mount="unknown")
