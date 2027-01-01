"""Chassis spotlights shared by Gazebo and the ray-traced camera model."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from math import cos, radians

import numpy as np

# Positions are fixed in the FLU base_link frame. Angles are full cone angles.
HEADLIGHT_INTENSITY = 15.0
SUN_INTENSITY = 5.0
RANGE = 24.0
LINEAR, QUADRATIC = 0.09, 0.64
INNER, OUTER = radians(28), radians(76)
FALLOFF = 1.5
PITCH = radians(16)
MOUNTS = (("left", (0.90, 0.46, 0.33)), ("right", (0.90, -0.46, 0.33)))


def beam(distance: np.ndarray | float, cosine: np.ndarray | float, intensity: float) -> np.ndarray:
    """Irradiance relative to the unobstructed Sun at normal incidence."""
    inner, outer = cos(INNER / 2), cos(OUTER / 2)
    fraction = np.clip((cosine - outer) / (inner - outer), 0, 1) ** FALLOFF
    attenuation = 1.0 + distance * (LINEAR + QUADRATIC * distance)
    return np.where(distance < RANGE, intensity / SUN_INTENSITY * fraction / attenuation, 0.0)


def world_lamps(
    base: np.ndarray, intensity: float
) -> tuple[tuple[np.ndarray, np.ndarray, float], ...]:
    """Return world-space source positions and axes at the exposure timestamp."""
    axis = base[:3, :3] @ np.array([cos(PITCH), 0, -np.sin(PITCH)])
    return tuple((base[:3, :3] @ xyz + base[:3, 3], axis, intensity) for _, xyz in MOUNTS)


def add_lights(robot: ET.Element, intensity: float) -> None:
    """Attach spotlights to base_link through Gazebo's URDF extension."""
    mount = ET.SubElement(robot, "gazebo", reference="base_link")
    for side, (x, y, z) in MOUNTS:
        lamp = ET.SubElement(mount, "light", name=f"headlight_{side}", type="spot")
        for key, value in {
            "pose": f"{x} {y} {z} 0 0 0",
            "direction": f"{cos(PITCH)} 0 {-np.sin(PITCH)}",
            "cast_shadows": "true",
            "visualize": "false",
            "diffuse": "1 1 1 1",
            "specular": "1 1 1 1",
            "intensity": intensity,
        }.items():
            ET.SubElement(lamp, key).text = str(value)
        attenuation = ET.SubElement(lamp, "attenuation")
        for key, value in (
            ("range", RANGE),
            ("constant", 1),
            ("linear", LINEAR),
            ("quadratic", QUADRATIC),
        ):
            ET.SubElement(attenuation, key).text = str(value)
        spot = ET.SubElement(lamp, "spot")
        for key, value in (("inner_angle", INNER), ("outer_angle", OUTER), ("falloff", FALLOFF)):
            ET.SubElement(spot, key).text = str(value)
