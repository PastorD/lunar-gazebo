"""Generate a self-contained six-wheel rover, sensor frames and Gazebo controllers."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Iterable, Sequence
from copy import deepcopy
from math import atan2, hypot, pi, radians
from pathlib import Path
from typing import TypedDict

import numpy as np
from numpy.typing import ArrayLike
from scipy.spatial.transform import Rotation

from . import lights

Vector = Sequence[float] | np.ndarray


class LidarProfile(TypedDict):
    """Beam grid, measurement range and physical OS1 mounting parameters."""

    frame: str
    channels: int
    columns: int
    rate_hz: float
    vertical_min_deg: float
    vertical_max_deg: float
    min_range_m: float
    max_range_m: float
    mount_pitch_down_deg: float


CAMERAS = ("stereo_left", "stereo_right", "dashcam_left", "dashcam_right")
Z = (0, 0, 0)
ROLL = (pi / 2, 0, 0)
PITCH = (0, pi / 2, 0)
LIDAR_ORIGIN = (0.095, 0, 0)
LIDAR_RPY = (0, pi / 8, 0)
# The lidar sees through a rectangular opening in the front plane of the head.
FRONT_X, HALF_WIDTH, SILL_Z, LINTEL_Z = 0.165, 0.10, -0.13, 0.06
COLORS = {
    "ivory": "0.87 0.84 0.76 1",
    "foil": "0.82 0.47 0.12 1",
    "frame": "0.42 0.47 0.51 1",
    "graphite": "0.12 0.14 0.16 1",
    "glass": "0.015 0.044 0.065 1",
    "marker": "0.95 0.25 0.04 1",
}


def transform(xyz: ArrayLike, rpy: ArrayLike) -> np.ndarray:
    """Construct a homogeneous transform from XYZ and roll, pitch and yaw."""
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    t[:3, 3] = xyz
    return t


def vec(seq: Iterable[object]) -> str:
    """Format space-separated coordinates for URDF or SDF."""
    return " ".join(map(str, seq))


def tag(parent: ET.Element, kind: str, value: object) -> None:
    """Append a child element with a scalar text value."""
    ET.SubElement(parent, kind).text = str(value)


def solid(
    link: ET.Element,
    color: str,
    xyz: Vector,
    dimensions: Sequence[float],
    rpy: Vector = Z,
    collision: bool = False,
) -> None:
    """Both visual and collision geometry are primitive shapes in link coordinates."""
    for name in ("visual", "collision") if collision else ("visual",):
        part = ET.SubElement(link, name)
        ET.SubElement(part, "origin", xyz=vec(xyz), rpy=vec(rpy))
        geom = ET.SubElement(part, "geometry")
        if len(dimensions) == 3:
            ET.SubElement(geom, "box", size=vec(dimensions))
        else:
            ET.SubElement(geom, "cylinder", radius=str(dimensions[0]), length=str(dimensions[1]))
        if name == "visual":
            ET.SubElement(part, "material", name=color)


def strut(link: ET.Element, a: Vector, b: Vector) -> None:
    """Add a suspension strut between two points in the link frame."""
    dx, dz = b[0] - a[0], b[2] - a[2]
    mid = tuple((x + y) / 2 for x, y in zip(a, b))
    solid(link, "frame", mid, (hypot(dx, dz), 0.076, 0.105), (0, atan2(-dz, dx), 0))


class Rover:
    """Reference six-wheel rover with articulated suspension, mast and sensor frames."""

    def __init__(self, camera_mount: str = "chassis") -> None:
        if camera_mount not in ("chassis", "mast"):
            raise ValueError("Choose chassis or mast for camera_mount")
        self.camera_mount = camera_mount
        self.description = ET.Element("robot", name="rover")
        for name, rgba in COLORS.items():
            ET.SubElement(
                ET.SubElement(self.description, "material", name=name), "color", rgba=rgba
            )
        self.frames = {"base_link": np.eye(4)}
        self.sensors = {}
        self._sensor_parents = {}
        self.wheels = {}
        self.profile: LidarProfile = {
            "frame": "os1_lidar_frame",
            "channels": 128,
            "columns": 1024,
            "rate_hz": 10,
            "vertical_min_deg": -22,
            "vertical_max_deg": 22,
            "min_range_m": 0.5,
            "max_range_m": 170,
            "mount_pitch_down_deg": 22.5,
        }
        body = self.link("base_link", 610, (1.65, 1.10, 0.45))
        solid(body, "ivory", Z, (1.65, 1.10, 0.45), collision=True)
        solid(body, "foil", (0, 0, 0.24), (1.72, 1.16, 0.042))
        for sign, side in ((1, "left"), (-1, "right")):
            solid(body, "graphite", (0, sign * 0.555, 0.04), (1.40, 0.015, 0.17))
            for x in (-0.62, -0.54, -0.46, 0.46, 0.54, 0.62):
                solid(body, "foil", (x, sign * 0.57, 0.04), (0.032, 0.025, 0.135))
            solid(body, "marker", (0.823, sign * 0.43, 0.02), (0.02, 0.065, 0.30))
            self.suspension(sign, side)
        for _, xyz in lights.MOUNTS:
            axis = transform(Z, (0, lights.PITCH, 0))[:3, 0]
            angle = (0, pi / 2 + lights.PITCH, 0)
            solid(body, "frame", (0.808, xyz[1], 0.30), (0.096, 0.12, 0.078))
            solid(body, "graphite", xyz - 0.06 * axis, (0.056, 0.09), angle)
            solid(body, "glass", xyz - 0.012 * axis, (0.046, 0.005), angle)
        self.instrumentation(body)

    def link(self, name: str, mass: float, dims: Sequence[float], com: Vector = Z) -> ET.Element:
        """Use a box mass proxy or a solid cylinder about the wheel's +Y axle."""
        link = ET.SubElement(self.description, "link", name=name)
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "mass", value=str(mass))
        ET.SubElement(inertial, "origin", xyz=vec(com))
        if len(dims) == 3:
            x, y, z = dims
            xx, yy, zz = (mass * (a * a + b * b) / 12 for a, b in ((y, z), (x, z), (x, y)))
        else:
            radius, width = dims
            yy = mass * radius**2 / 2
            xx = zz = mass * (3 * radius**2 + width**2) / 12
        ET.SubElement(
            inertial, "inertia", ixx=str(xx), iyy=str(yy), izz=str(zz), ixy="0", ixz="0", iyz="0"
        )
        return link

    def joint(
        self,
        parent: str,
        child: str,
        xyz: Vector,
        axis: Vector = (0, 1, 0),
        limit: float | None = 0.78,
        damping: float = 1.5,
    ) -> None:
        """Connect two links and store the neutral transform for the child."""
        kind = "continuous" if limit is None else "revolute"
        joint = ET.SubElement(
            self.description, "joint", name=child.removesuffix("_link") + "_joint", type=kind
        )
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=child)
        ET.SubElement(joint, "origin", xyz=vec(xyz))
        ET.SubElement(joint, "axis", xyz=vec(axis))
        ET.SubElement(joint, "dynamics", damping=str(damping))
        bounds = {} if limit is None else {"lower": str(-limit), "upper": str(limit)}
        ET.SubElement(joint, "limit", {"effort": "1500", "velocity": "8", **bounds})
        self.frames[child] = self.frames[parent] @ transform(xyz, Z)

    def suspension(self, sign: int, side: str) -> None:
        """Assemble the rocker, bogie, steering joints and wheels for one side."""
        rocker, bogie = "rocker_" + side, "bogie_" + side
        arm = self.link(rocker, 25, (1.58, 0.08, 0.32), (0.18, 0, -0.12))
        self.joint("base_link", rocker, (0, sign * 0.62, 0), damping=12)
        solid(arm, "graphite", Z, (0.14, 0.16), ROLL)
        strut(arm, Z, (1.05, 0, -0.44))
        strut(arm, Z, (-0.525, 0, -0.26))
        beam = self.link(bogie, 15, (1.05, 0.08, 0.30), (0, 0, -0.12))
        self.joint(rocker, bogie, (-0.525, 0, -0.26), damping=8)
        solid(beam, "foil", Z, (0.094, 0.12), ROLL)
        strut(beam, Z, (0.525, 0, -0.38))
        strut(beam, Z, (-0.525, 0, -0.18))
        for row, x, z in (
            ("front", 1.05, -0.44),
            ("middle", 0.525, -0.38),
            ("rear", -0.525, -0.18),
        ):
            base = row + "_" + side
            parent = rocker if row == "front" else bogie
            if row != "middle":
                knuckle = self.link(
                    base + "_steer", 8, (0.09, 0.28, 0.20), (0, -sign * 0.135, -0.11)
                )
                self.joint(
                    parent, base + "_steer", (x, sign * 0.27, z), axis=(0, 0, 1), limit=pi / 2
                )
                solid(
                    arm if row == "front" else beam,
                    "frame",
                    (x, sign * 0.135, z),
                    (0.078, 0.27),
                    ROLL,
                )
                solid(knuckle, "graphite", (0, 0, -0.10), (0.085, 0.20))
                parent = base + "_steer"
                offset = (0, 0, -0.20)
            else:
                solid(beam, "frame", (x, sign * 0.135, z), (0.078, 0.27), ROLL)
                offset = (x, sign * 0.27, z)
            name = base + "_wheel"
            wheel = self.link(name, 18, (0.26, 0.32))
            self.joint(parent, name, offset, limit=None, damping=0.1)
            solid(wheel, "graphite", Z, (0.26, 0.32), ROLL, True)
            solid(wheel, "frame", (0, sign * 0.166, 0), (0.192, 0.02), ROLL)
            solid(wheel, "foil", (0, sign * 0.18, 0), (0.096, 0.02), ROLL)
            for k in range(6):
                solid(
                    wheel, "ivory", (0, sign * 0.179, 0), (0.35, 0.008, 0.012), (0, k * pi / 6, 0)
                )
            self.wheels[name] = wheel.findall("collision/geometry/cylinder")[0].attrib
            params = ET.SubElement(self.description, "gazebo", reference=name)
            for key in ("mu1", "mu2"):
                tag(params, key, 1.0)

    def instrumentation(self, body: ET.Element) -> None:
        """Install the mast, stereo cameras and lidar on their configured mounts."""
        mast = self.link("mast_yaw_link", 20, (0.10, 0.10, 0.9), (0, 0, 0.45))
        self.joint("base_link", "mast_yaw_link", (0.56, 0, 0.275), axis=(0, 0, 1), limit=pi)
        solid(mast, "graphite", (0, 0, 0.045), (0.145, 0.115))
        solid(mast, "ivory", (0, 0, 0.465), (0.066, 0.84))
        solid(mast, "foil", (0, 0, 0.65), (0.072, 0.18))
        head = self.link("head_pitch_link", 15, (0.56, 0.30, 0.34))
        self.joint("mast_yaw_link", "head_pitch_link", (0, 0, 0.925), limit=0.65)
        solid(head, "ivory", (-0.06, 0, 0), (0.18, 0.56, 0.34))
        solid(head, "graphite", LIDAR_ORIGIN, (0.045, 0.074), LIDAR_RPY)
        for sign in (-1, 1):
            solid(
                head,
                "ivory",
                (0.0975, sign * (0.28 + HALF_WIDTH) / 2, 0),
                (0.135, 0.28 - HALF_WIDTH, 0.34),
            )
        for z0, z1 in ((-0.17, SILL_Z), (LINTEL_Z, 0.17)):
            solid(head, "ivory", (0.0975, 0, (z0 + z1) / 2), (0.135, 0.20, z1 - z0))
        if self.camera_mount == "chassis":
            # Two pods sit on the deck (z = 0.261), behind its front lip (x = 0.86).
            for side in (-1, 1):
                solid(body, "frame", (0.808, side * 0.173, 0.355), (0.10, 0.15, 0.188))
        for name in CAMERAS:
            stereo = name.startswith("stereo")
            y = (0.20 if stereo else 0.145) * (1 if name.endswith("left") else -1)
            if self.camera_mount == "chassis":
                parent = "base_link"
                xyz = (0.896, y, 0.400 if stereo else 0.322)
                tilt = radians(12 if stereo else 24)
                # Set each barrel and glass face back along its own viewing axis.
                forward = transform(Z, (0, tilt, 0))[:3, 0]
                barrel = (0, pi / 2 + tilt, 0)
                solid(body, "graphite", xyz - 0.035 * forward, (0.036, 0.052), barrel)
                solid(body, "glass", xyz - 0.0065 * forward, (0.028, 0.005), barrel)
            else:
                parent = "head_pitch_link"
                z = 0.10 if stereo else -0.065
                xyz, tilt = (0.2, y, z), 0
                solid(head, "graphite", (0.175, y, z), (0.041, 0.032), PITCH)
                solid(head, "glass", (0.193, y, z), (0.030, 0.005), PITCH)
            sensor = self.sensor(name, "camera", xyz, (0, tilt, 0), name + "_optical_frame", parent)
            camera = ET.SubElement(sensor, "camera")
            tag(camera, "horizontal_fov", radians(70))
            tag(camera, "camera_info_topic", "/rover/" + name + "/camera_info")
            image = ET.SubElement(camera, "image")
            tag(image, "width", 1280)
            tag(image, "height", 720)
            tag(image, "format", "R8G8B8")
            clip = ET.SubElement(camera, "clip")
            tag(clip, "near", 0.05)
            tag(clip, "far", 160000)
        p = self.profile
        sensor = self.sensor("os1_rev8", "gpu_lidar", LIDAR_ORIGIN, LIDAR_RPY, p["frame"])
        lidar = ET.SubElement(sensor, "lidar")
        scan = ET.SubElement(lidar, "scan")
        for key, n, lo, hi in (
            ("horizontal", p["columns"], 0, 2 * pi * (1 - 1 / p["columns"])),
            (
                "vertical",
                p["channels"],
                radians(p["vertical_min_deg"]),
                radians(p["vertical_max_deg"]),
            ),
        ):
            axis = ET.SubElement(scan, key)
            for field, value in {
                "samples": n,
                "resolution": 1,
                "min_angle": lo,
                "max_angle": hi,
            }.items():
                tag(axis, field, value)
        bounds = ET.SubElement(lidar, "range")
        tag(bounds, "min", p["min_range_m"])
        tag(bounds, "max", p["max_range_m"])
        tag(bounds, "resolution", 0.001)

    def sensor(
        self,
        name: str,
        kind: str,
        xyz: tuple[float, ...],
        rpy: tuple[float, ...],
        frame: str,
        parent: str = "head_pitch_link",
    ) -> ET.Element:
        """Create a sensor and link its measurement frame to the physical mount."""
        sensor = ET.Element("sensor", name=name, type=kind)
        tag(sensor, "pose", vec(xyz + rpy))
        tag(sensor, "topic", "/rover/" + ("os1" if name == "os1_rev8" else name))
        tag(sensor, "always_on", "true")
        tag(sensor, "update_rate", self.profile["rate_hz"])
        tag(sensor, "visualize", "false")
        tag(sensor, "frame_id", frame)
        # ROS optical frames point +Z forward and +Y down. Gazebo camera poses
        # and the geometric lidar use forward-left-up sensor coordinates.
        frame_rpy = rpy
        if kind == "camera":
            optical = Rotation.from_euler("xyz", (-pi / 2, 0, -pi / 2))
            rotation = Rotation.from_euler("xyz", rpy) * optical
            assert isinstance(rotation, Rotation)
            frame_rpy = rotation.as_euler("xyz")
        ET.SubElement(self.description, "link", name=frame)
        fixed = ET.SubElement(self.description, "joint", name=frame + "_joint", type="fixed")
        ET.SubElement(fixed, "parent", link=parent)
        ET.SubElement(fixed, "child", link=frame)
        ET.SubElement(fixed, "origin", xyz=vec(xyz), rpy=vec(frame_rpy))
        self.frames[frame] = self.frames[parent] @ transform(xyz, frame_rpy)
        self.sensors[name] = sensor
        self._sensor_parents[name] = parent
        return sensor

    def aperture(self) -> np.ndarray:
        """Ray/plane intersection in head coordinates. Reject beams behind the window."""
        p = self.profile
        az = 2 * pi * np.arange(p["columns"]) / p["columns"]
        el = np.radians(np.linspace(p["vertical_min_deg"], p["vertical_max_deg"], p["channels"]))[
            :, None
        ]
        local = np.stack(
            np.broadcast_arrays(np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)),
            axis=-1,
        )
        pose = self.sensor_in_head("os1_rev8")
        x, y, z = np.moveaxis(local @ pose[:3, :3].T, -1, 0)
        origin = pose[:3, 3]
        gap = FRONT_X - origin[0]
        return (
            (x > 0)
            & (np.abs(origin[1] * x + gap * y) < HALF_WIDTH * x)
            & (origin[2] * x + gap * z > SILL_Z * x)
            & (origin[2] * x + gap * z < LINTEL_Z * x)
        )

    def sensor_parent(self, name: str) -> str:
        """Return the link carrying the given sensor."""
        return self._sensor_parents[name]

    def sensor_offset(self, name: str) -> np.ndarray:
        """Gazebo sensor pose in the link to which the sensor is attached."""
        pose = np.fromstring(self.sensors[name].findtext("pose"), sep=" ")
        return transform(pose[:3], pose[3:])

    def sensor_in_head(self, name: str) -> np.ndarray:
        """Return a mast sensor pose in the moving head frame."""
        if self.sensor_parent(name) != "head_pitch_link":
            raise ValueError(f"{name} is mounted on the chassis")
        return self.sensor_offset(name)

    def write(
        self,
        out: Path,
        soil: str,
        speed: float,
        cameras: Sequence[str],
        width: int,
        sensors: bool = True,
        pitch: float = 0.0,
        *,
        lamp_power: float = 0,
    ) -> Path:
        """Write a standalone URDF with Gazebo sensors on their physical mounts."""
        root = deepcopy(self.description)
        if lamp_power:
            lights.add_lights(root, lamp_power)
        if sensors:
            for name, source in self.sensors.items():
                sensor = deepcopy(source)
                if name in CAMERAS:
                    if name not in cameras:
                        continue
                    image = sensor.find("camera/image")
                    image.find("width").text = str(width)
                    image.find("height").text = str(round(width * 9 / 16))
                ET.SubElement(root, "gazebo", reference=self.sensor_parent(name)).append(sensor)
        plugins = ET.SubElement(root, "gazebo")
        rocker = ET.SubElement(
            plugins, "plugin", filename="libLunarSoil.so", name="lunar::RockerCoupling"
        )
        ET.SubElement(rocker, "telemetry").text = str(out / "rocker.csv")
        if soil != "rigid":
            # Use full collision extension blocks so URDF conversion retains
            # the bitmask alongside the wheel friction parameters.
            for link in root.findall("link[collision]"):
                name = link.attrib["name"]
                params = root.find(f"gazebo[@reference='{name}']")
                if params is None:
                    params = ET.SubElement(root, "gazebo", reference=name)
                surface = ET.SubElement(ET.SubElement(params, "collision"), "surface")
                tag(ET.SubElement(surface, "contact"), "collide_bitmask", 1)
            sys = ET.SubElement(
                plugins, "plugin", filename="libLunarSoil.so", name="lunar::SoilSystem"
            )
            for key, value in {
                "mode": soil,
                "heightmap": out / "soil.bin",
                "telemetry": out / "forces.csv",
                "tracks": out / "tracks.csv",
                "cell": 0.02,
            }.items():
                ET.SubElement(sys, key).text = str(value)
            if soil == "scm":
                ET.SubElement(sys, "deformation").text = str(out / "deformation.bin")
            for name, cylinder in self.wheels.items():
                ET.SubElement(
                    sys, "wheel", radius=cylinder["radius"], width=cylinder["length"]
                ).text = name
        for j in root.findall("joint"):
            name = j.attrib["name"]
            link = j.findall("child")[0].attrib["link"]
            velocity = link in self.wheels
            if not velocity and not (
                "steer" in link or link in ("mast_yaw_link", "head_pitch_link")
            ):
                continue
            kind, cls = (
                ("joint-controller", "JointController")
                if velocity
                else ("joint-position-controller", "JointPositionController")
            )
            sys = ET.SubElement(
                plugins, "plugin", filename=f"gz-sim-{kind}-system", name=f"gz::sim::systems::{cls}"
            )
            ET.SubElement(sys, "joint_name").text = name
            if velocity:
                ET.SubElement(sys, "initial_velocity").text = str(
                    speed / float(self.wheels[link]["radius"])
                )
                ET.SubElement(sys, "topic").text = "/rover/wheel_speed"
            else:
                ET.SubElement(sys, "use_velocity_commands").text = "true"
                if link == "head_pitch_link" and pitch:
                    ET.SubElement(sys, "initial_position").text = str(radians(pitch))
                ET.SubElement(sys, "topic").text = "/rover/" + name + "/position"
        path = out / "rover.urdf"
        ET.indent(root)
        ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
        return path
