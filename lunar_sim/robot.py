"""Load a user's simulation-ready URDF and adapt wheel contact without changing the source."""

import os
import subprocess
import xml.etree.ElementTree as ET
from copy import deepcopy
from dataclasses import dataclass
from math import hypot
from pathlib import Path
from typing import Any
from urllib.parse import unquote, urlsplit

import numpy as np
import yaml
from numpy.typing import ArrayLike, NDArray
from scipy.spatial.transform import Rotation

Elements = dict[str, ET.Element]
Frames = dict[str, NDArray[np.float64]]
Wheels = dict[str, dict[str, str]]


def _description(path: Path, args: tuple[str, ...]) -> ET.Element:
    if path.suffix == ".xacro":
        if any(":=" not in arg or arg.startswith("-") for arg in args):
            raise ValueError("use key:=value for each Xacro argument")
        try:
            result = subprocess.run(["xacro", str(path), *args], capture_output=True, check=True)
        except FileNotFoundError as e:
            raise FileNotFoundError("Install xacro and source your ROS environment") from e
        except subprocess.CalledProcessError as e:
            raise ValueError(f"xacro failed for {path}: {e.stderr.decode(errors='replace')}") from e
        return ET.fromstring(result.stdout)
    if args:
        raise ValueError("Xacro arguments require a .xacro file")
    return ET.parse(path).getroot()


def _resource(uri: str, directory: Path) -> str:
    """Keep local asset paths valid after moving the description to the run directory."""
    url = urlsplit(uri)
    if url.scheme == "package":
        package = url.netloc
        for prefix in filter(None, os.getenv("AMENT_PREFIX_PATH", "").split(os.pathsep)):
            share = Path(prefix) / "share" / package
            if share.is_dir():
                break
        else:
            # A user may bring a standalone description package without building it first.
            for share in (directory, *directory.parents):
                manifest = share / "package.xml"
                if manifest.is_file() and ET.parse(manifest).findtext("name") == package:
                    break
            else:
                raise FileNotFoundError(f"Cannot resolve {uri}. Source the robot's ROS workspace")
        asset = share / unquote(url.path.lstrip("/"))
    elif url.scheme in ("", "file"):
        asset = directory / unquote(url.path)
    else:
        return uri
    if not asset.is_file():
        raise FileNotFoundError(f"Missing robot asset {uri} at {asset}")
    return asset.resolve().as_uri()


def _vector(text: ArrayLike | None) -> NDArray[np.float64]:
    v = np.asarray(text.split() if isinstance(text, str) else text, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError(f"Expected three finite coordinates, got {text}")
    return v


def _origin(node: ET.Element) -> NDArray[np.float64]:
    matrix = np.eye(4)
    origin = node.find("origin")
    if origin is not None:
        matrix[:3, 3] = _vector(origin.get("xyz", "0 0 0"))
        matrix[:3, :3] = Rotation.from_euler("xyz", _vector(origin.get("rpy", "0 0 0"))).as_matrix()
    return matrix


def _tree(root: ET.Element) -> tuple[Elements, Elements, Frames]:
    links = {link.get("name", ""): link for link in root.findall("link")}
    if not all(links) or len(links) != len(root.findall("link")):
        raise ValueError("URDF links must have unique, nonempty names")
    joints: Elements = {}
    children: dict[str, list[str]] = {name: [] for name in links}
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if (
            parent is None
            or child is None
            or parent.get("link", "") not in links
            or child.get("link", "") not in links
        ):
            raise ValueError(f"Invalid URDF joint references in {joint.get('name')}")
        name = child.attrib["link"]
        if name in joints:
            raise ValueError(f"URDF link {name} has multiple parents")
        joints[name] = joint
        children[parent.attrib["link"]].append(name)
    roots = links.keys() - joints.keys()
    if len(roots) != 1:
        raise ValueError("Expected one URDF root link")
    base = roots.pop()
    frames = {base: np.eye(4)}
    pending = [base]
    while pending:
        current = pending.pop()
        for name in children[current]:
            frames[name] = frames[current] @ _origin(joints[name])
            pending.append(name)
    if frames.keys() != links.keys():
        raise ValueError("Disconnected URDF joint tree")
    return links, joints, frames


def _clearance(links: Elements, frames: Frames) -> float | None:
    """Project collision bounds onto world Z at zero joint angles. Meshes need a user height."""
    heights = []
    for name, link in links.items():
        for collision in link.findall("collision"):
            z = (frames[name] @ _origin(collision))[2]
            geom = collision.find("geometry/*")
            if geom is None:
                raise ValueError(f"Missing collision geometry on {name}")
            if geom.tag == "box":
                extent = abs(z[:3]) @ _vector(geom.get("size")) / 2
            elif geom.tag == "sphere":
                extent = float(geom.attrib["radius"])
            elif geom.tag == "cylinder":
                extent = hypot(*z[:2]) * float(geom.attrib["radius"])
                extent += abs(z[2]) * float(geom.attrib["length"]) / 2
            else:
                return None
            if not np.isfinite(extent) or extent <= 0:
                raise ValueError(f"Invalid collision dimensions on {name}")
            heights.append(float(extent - z[3]))
    return max(heights, default=None)


def _unit(axis: ArrayLike | None) -> NDArray[np.float64]:
    v = _vector(axis)
    length = np.linalg.norm(v)
    if not np.isfinite(length) or length == 0:
        raise ValueError("Wheel axis must be nonzero")
    return v / length


def _axle(joint: ET.Element) -> NDArray[np.float64]:
    axis = joint.find("axis")
    return _unit(axis.get("xyz") if axis is not None else "1 0 0")


def _check_keys(mapping: object, section: str, allowed: set[str]) -> None:
    if not isinstance(mapping, dict):
        raise ValueError(f"{section} must be a YAML mapping")  # noqa: TRY004
    unknown = mapping.keys() - allowed
    if unknown:
        raise ValueError(f"Unknown {section} options: {', '.join(map(str, unknown))}")


def _settings(config: Path | None, soil: str) -> tuple[object, dict[str, Any]]:
    try:
        settings = yaml.safe_load(config.expanduser().read_text()) if config else {}
    except yaml.YAMLError as e:
        raise ValueError(f"Invalid robot config {config}: {e}") from e
    _check_keys(settings, "robot config", {"robot", "terramechanics"})
    robot = settings.get("robot", {})
    options = settings.get("terramechanics", {})
    _check_keys(robot, "robot", {"base_link"})
    _check_keys(options, "terramechanics", {"model", "soil", "wheel_defaults", "wheels"})
    if options.get("model", soil) != soil:
        raise ValueError(f"YAML terramechanics.model conflicts with --soil {soil}")
    if options.get("soil", "lunar_regolith") != "lunar_regolith":
        raise ValueError("The only supported terramechanics.soil is lunar_regolith")
    dimensions = {"radius", "width", "axis"}
    _check_keys(options.get("wheel_defaults", {}), "wheel_defaults", dimensions)
    if "wheels" in options:
        if not isinstance(options["wheels"], list) or not options["wheels"]:
            raise ValueError("Provide terramechanics.wheels as a nonempty list of wheel links")
        for entry in options["wheels"]:
            if not isinstance(entry, str):
                _check_keys(entry, "wheel", dimensions | {"link"})
    return robot.get("base_link"), options


def _wheel_candidate(link: ET.Element, joint: ET.Element, frame: NDArray[np.float64]) -> bool:
    """Distinguish a rolling cylinder from suspension rods and steering pivots."""
    if joint.get("type") not in ("continuous", "revolute"):
        return False
    axis = _axle(joint)
    if abs(frame[2, :3] @ axis) >= 0.1:
        return False
    # Named wheels can have compound or mesh collisions and need a dimension override.
    if "wheel" in link.attrib["name"].lower():
        return True
    collisions = link.findall("collision")
    if len(collisions) != 1 or collisions[0].find("geometry/cylinder") is None:
        return False
    pose = _origin(collisions[0])
    return bool(np.allclose(pose[:3, 3], 0) and abs(pose[:3, 2] @ axis) >= 0.999)


def _wheels(options: dict[str, Any], links: Elements, joints: Elements, frames: Frames) -> Wheels:
    defaults = options.get("wheel_defaults", {})
    entries = options.get("wheels")
    if entries is None:
        entries = [
            name
            for name, joint in joints.items()
            if _wheel_candidate(links[name], joint, frames[name])
        ]
    if not entries:
        raise ValueError(
            "No rotating wheels detected. Specify terramechanics.wheels or use --soil rigid"
        )
    wheels: Wheels = {}
    for entry in entries:
        if isinstance(entry, str):
            entry = {"link": entry}
        if not entry.get("link") or not isinstance(entry["link"], str):
            raise ValueError("Each wheel needs a link name")
        name = entry["link"]
        if (
            name in wheels
            or name not in joints
            or joints[name].get("type") not in ("continuous", "revolute")
        ):
            raise ValueError(f"Expected a unique rotating wheel link, got {name}")
        values = defaults | entry
        axis = _axle(joints[name])
        if "axis" in values:
            override = _unit(values["axis"])
            if abs(override @ axis) < 0.999:
                raise ValueError(f"Wheel axis on {name} must align with its joint")
            axis = override
        collisions = links[name].findall("collision")
        if not collisions:
            raise ValueError(f"Wheel {name} needs collision geometry for rock contact")
        cylinder = collisions[0].find("geometry/cylinder") if len(collisions) == 1 else None
        if cylinder is not None:
            pose = _origin(collisions[0])
            if not np.allclose(pose[:3, 3], 0) or abs(pose[:3, 2] @ axis) < 0.999:
                raise ValueError(
                    f"Center wheel {name} at its link origin and align it with the axle"
                )
            values.setdefault("radius", cylinder.attrib["radius"])
            values.setdefault("width", cylinder.attrib["length"])
        try:
            radius, width = float(values["radius"]), float(values["width"])
            if not (np.isfinite([radius, width]).all() and min(radius, width) > 0):
                raise ValueError
        except (KeyError, ValueError, TypeError) as e:
            raise ValueError(
                f"Set positive radius and width for wheel {name} in terramechanics.wheels"
            ) from e
        wheels[name] = {
            "radius": str(radius),
            "width": str(width),
            "axis": " ".join(map(str, axis)),
        }
    return wheels


def _attach_soil(root: ET.Element, out: Path, soil: str, wheels: Wheels) -> None:
    plugin = ET.SubElement(
        ET.SubElement(root, "gazebo"),
        "plugin",
        filename="libLunarSoil.so",
        name="lunar::SoilSystem",
    )
    fields = {"mode": soil, "heightmap": out / "soil.bin", "telemetry": out / "forces.csv"}
    if soil == "scm":
        fields.update(tracks=out / "tracks.csv", deformation=out / "deformation.bin")
    for key, value in fields.items():
        ET.SubElement(plugin, key).text = str(value)
    for name, wheel in wheels.items():
        ET.SubElement(plugin, "wheel", wheel).text = name
        # The soil solver supports the tire. Bit 1 still hits rocks, bit 2 is rigid ground.
        extension = root.find(f"gazebo[@reference='{name}']")
        if extension is None:
            extension = ET.SubElement(root, "gazebo", reference=name)
        for tag in ("collision", "surface", "contact", "collide_bitmask"):
            child = extension.find(tag)
            extension = child if child is not None else ET.SubElement(extension, tag)
        extension.text = "1"


@dataclass
class Robot:
    """Resolved URDF, link poses and optional wheel contact parameters."""

    source: Path
    root: ET.Element
    clearance: float | None
    base_link: str | None
    frames: Frames
    soil: str
    wheels: Wheels

    @property
    def name(self) -> str:
        """Return the robot name from the source URDF."""
        return self.root.attrib["name"]

    def write(self, out: Path) -> Path:
        """Write an independent URDF with the selected wheel contact configuration."""
        path = out.resolve() / "robot.urdf"
        if path.resolve() == self.source:
            raise ValueError("Use a separate output directory to avoid overwriting the input URDF")
        root = deepcopy(self.root)
        if self.wheels:
            _attach_soil(root, path.parent, self.soil, self.wheels)
        ET.indent(root)
        ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
        return path


def load_robot(
    path: Path,
    *,
    soil: str = "rigid",
    config: Path | None = None,
    xacro_args: tuple[str, ...] = (),
    sensors: bool = True,
) -> Robot:
    """Resolve assets and wheel contacts while leaving the robot's control stack intact."""
    if soil not in ("rigid", "scm", "bekker-wong"):
        raise ValueError(f"Unsupported soil model {soil}")
    path = path.expanduser().resolve(strict=True)
    try:
        root = _description(path, xacro_args)
    except ET.ParseError as e:
        raise ValueError(f"Invalid URDF {path}: {e}") from e
    if root.tag != "robot" or not root.get("name", "").strip():
        raise ValueError("Expected a URDF <robot> with a name")
    if root.find("gazebo/plugin[@name='lunar::SoilSystem']") is not None:
        raise ValueError("Remove embedded lunar::SoilSystem and select the model with --soil")
    if not sensors:
        for gazebo in root.findall("gazebo"):
            for sensor in gazebo.findall("sensor"):
                gazebo.remove(sensor)
    for node in root.findall(".//mesh[@filename]") + root.findall(".//texture[@filename]"):
        node.set("filename", _resource(node.attrib["filename"], path.parent))
    base, options = _settings(config, soil)
    links, joints, frames = _tree(root)
    if base is not None and (not isinstance(base, str) or base not in links):
        raise ValueError(f"Unknown robot.base_link {base}")
    try:
        wheels = _wheels(options, links, joints, frames) if soil != "rigid" else {}
        clearance = _clearance(links, frames)
    except (KeyError, TypeError) as e:
        raise ValueError(f"Invalid collision geometry for {path}: {e}") from e
    return Robot(path, root, clearance, base, frames, soil, wheels)
