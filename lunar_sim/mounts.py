"""Resolve URDF mounts against Gazebo model-relative link poses after fixed-joint reduction."""

import re
import warnings
import xml.etree.ElementTree as ET
from collections.abc import Mapping
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from .robot import Robot
from .rover import transform


@dataclass
class Mount:
    """A fixed offset from the model origin or a moving ancestor link."""

    link: str | None
    offset: NDArray[np.float64]

    def world(
        self, model: NDArray[np.float64], links: Mapping[str, NDArray[np.float64]]
    ) -> NDArray[np.float64] | None:
        """Resolve the world pose, or return None until the moving link is available."""
        if self.link is None:
            return model @ self.offset
        if self.link in links:
            return model @ links[self.link] @ self.offset
        return None


def mount_for(robot: Robot, name: str) -> Mount:
    """Use the nearest moving ancestor. Fixed descendants can disappear in URDF conversion."""
    if name not in robot.frames:
        raise ValueError(f"Unknown URDF mount link {name}")
    parents = {}
    for joint in robot.root.findall("joint"):
        child = joint.find("child")
        assert child is not None  # The URDF tree was validated by load_robot.
        parents[child.attrib["link"]] = joint
    ancestor = name
    while ancestor in parents:
        joint = parents[ancestor]
        if joint.get("type") != "fixed":
            return Mount(ancestor, np.linalg.inv(robot.frames[ancestor]) @ robot.frames[name])
        parent = joint.find("parent")
        assert parent is not None
        ancestor = parent.attrib["link"]
    return Mount(None, robot.frames[name].copy())


@dataclass
class Camera:
    """A native camera with a pinhole model for photometric rendering."""

    mount: Mount
    width: int
    height: int
    fov: float
    frame: str
    topic: str | None


def _camera(robot: Robot, link: str, sensor: ET.Element) -> Camera:
    mount = mount_for(robot, link)
    pose = sensor.find("pose")
    if pose is not None:
        if pose.get("relative_to") or pose.get("rotation_format", "euler_rpy") != "euler_rpy":
            raise ValueError("use a link-relative xyz rpy camera pose")
        coords = np.array((pose.text or "").split(), dtype=float)
        if coords.shape != (6,) or not np.isfinite(coords).all():
            raise ValueError("invalid xyz rpy camera pose")
        if pose.get("degrees", "false").lower() in ("true", "1"):
            coords[3:] = np.radians(coords[3:])
        mount.offset = mount.offset @ transform(coords[:3], coords[3:])
    width = int(sensor.findtext("camera/image/width", "320"))
    height = int(sensor.findtext("camera/image/height", "240"))
    fov = float(sensor.findtext("camera/horizontal_fov", "1.047"))
    if not (0 < fov < np.pi and width > 0 and height > 0):
        raise ValueError("invalid pinhole resolution or field of view")
    frame = sensor.findtext("frame_id") or sensor.findtext("gz_frame_id") or link
    return Camera(mount, width, height, fov, frame, sensor.findtext("topic"))


def cameras_for(robot: Robot) -> dict[str, Camera]:
    """Supplement native cameras with ideal pinhole views. Leave other Gazebo sensors intact."""
    result = {}
    for extension in robot.root.findall("gazebo[@reference]"):
        link = extension.attrib["reference"]
        for sensor in extension.findall("sensor[@type='camera']"):
            name = sensor.get("name", "")
            # Keys also form topic components and recording filenames.
            key = re.sub(r"[^a-zA-Z0-9_-]", "_", name)
            if key in result:
                key = re.sub(r"[^a-zA-Z0-9_-]", "_", f"{link}_{name}")
            try:
                if not key or key in result:
                    raise ValueError("use unique sensor names")
                result[key] = _camera(robot, link, sensor)
            except ValueError as exc:
                warnings.warn(f"Native camera only for {name!r}: {exc}", stacklevel=2)
    return result
