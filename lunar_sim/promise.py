"""Read the actual PROMISE source tree, including active sensor poses and aperture."""

import base64
import json
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

REVISION = "181ec50ed5e2011c8b79cd304f948502c4434f7c"
CAMERAS = ("stereo_left", "stereo_right", "dashcam_left", "dashcam_right")


def transform(xyz, rpy):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    t[:3, 3] = xyz
    return t


def at(element):
    return transform(*(np.fromstring(element.get(k, "0 0 0"), sep=" ") for k in ("xyz", "rpy")))


class Rover:
    def __init__(self, path):
        self.pkg = Path(path).resolve()
        if (self.pkg / "ros2").is_dir():
            self.pkg /= "ros2/promise_description"
        self.urdf = self.pkg / "urdf/promise.urdf"
        self.description = ET.parse(self.urdf).getroot()
        self.xacro = ET.parse(self.pkg / "urdf/promise.gazebo.urdf.xacro").getroot()
        self.profile = json.loads((self.pkg / "config/os1_rev8_profile.json").read_text())
        self.wheels = {
            link.get("name"): link.find("collision/geometry/cylinder").attrib
            for link in self.description.findall("link")
            if link.get("name").endswith("_wheel")
        }
        self.frames = {"base_link": np.eye(4)}
        for joint in self.description.findall("joint"):
            self.frames[joint.find("child").get("link")] = self.frames[
                joint.find("parent").get("link")
            ] @ at(joint.find("origin"))
        self.sensors = {s.get("name"): s for s in self.xacro.findall("gazebo/sensor")}
        if len(self.wheels) != 6 or not set(CAMERAS + ("os1_rev8",)).issubset(self.sensors):
            raise ValueError(f"Unrecognized PROMISE model. Use revision {REVISION}")

    def aperture(self):
        p = self.profile
        raw = zlib.decompress(base64.b64decode(p["head_visible_mask_b64"]))
        return (
            np.unpackbits(np.frombuffer(raw, np.uint8), bitorder="little")
            .astype(bool)
            .reshape(p["channels"], p["columns"])
        )

    def sensor_in_head(self, name):
        s = self.sensors[name]
        pose = np.fromstring(s.findtext("pose"), sep=" ")
        offset = transform(pose[:3], pose[3:])
        if name == "os1_rev8":
            return np.linalg.inv(self.frames["head_pitch_link"]) @ self.frames["os1_link"] @ offset
        return offset

    def write(self, out, soil, speed, cameras, width, sensors=True):
        """Keep URDF articulation, collisions and sensor tags. Replace ROS controllers."""
        root = ET.parse(self.urdf).getroot()
        for mesh in root.iter("mesh"):
            name = mesh.get("filename").removeprefix("package://promise_description/")
            src = self.pkg / name
            if not src.is_file():
                raise FileNotFoundError(src)
            mesh.set("filename", src.as_uri())
        for tag in ET.parse(self.pkg / "urdf/promise.gazebo.urdf.xacro").findall("gazebo"):
            if not tag.get("reference"):
                continue
            sensor = tag.find("sensor")
            if sensor is not None:
                frame = sensor.find("gz_frame_id")
                if frame is not None:
                    frame.tag = "frame_id"
                if not sensors:
                    continue
                if sensor.get("type") == "camera":
                    if sensor.get("name") not in cameras:
                        continue
                    ET.SubElement(sensor.find("camera"), "visibility_mask").text = "1073741823"
                    image = sensor.find("camera/image")
                    image.find("width").text = str(width)
                    image.find("height").text = str(round(width * 9 / 16))
                    sensor.find("camera/clip/far").text = "160000"
                    ET.SubElement(sensor.find("camera"), "camera_info_topic").text = (
                        sensor.findtext("topic") + "/camera_info"
                    )
            root.append(tag)
        plugins = ET.SubElement(root, "gazebo")
        # Gazebo Jetty's DART backend does not implement URDF mimic constraints.
        # Passive constraint reaction can exceed the URDF motor limit at rest.
        for side in ("left", "right"):
            root.find(f"joint[@name='rocker_{side}_joint']/limit").set("effort", "1500")
        right = root.find("joint[@name='rocker_right_joint']")
        mimic = right.find("mimic")
        if mimic is not None:
            right.remove(mimic)
        rocker = ET.SubElement(
            plugins, "plugin", filename="libLunarSoil.so", name="lunar::RockerCoupling"
        )
        ET.SubElement(rocker, "telemetry").text = str(out / "rocker.csv")
        if soil != "rigid":
            sys = ET.SubElement(
                plugins, "plugin", filename="libLunarSoil.so", name="lunar::SoilSystem"
            )
            for key, value in dict(
                mode=soil,
                heightmap=out / "soil.bin",
                telemetry=out / "forces.csv",
                tracks=out / "tracks.csv",
                cell=0.02,
            ).items():
                ET.SubElement(sys, key).text = str(value)
            for name, cylinder in self.wheels.items():
                ET.SubElement(
                    sys, "wheel", radius=cylinder["radius"], width=cylinder["length"]
                ).text = name
        for j in root.findall("joint"):
            name = j.get("name")
            link = j.find("child").get("link")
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
                ET.SubElement(sys, "topic").text = "/promise/wheel_speed"
            else:
                ET.SubElement(sys, "use_velocity_commands").text = "true"
                ET.SubElement(sys, "topic").text = "/promise/" + name + "/position"
        path = out / "promise.urdf"
        ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
        return path
