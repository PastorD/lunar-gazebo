"""User descriptions must stay portable, independent of the built-in rover and unmodified."""

import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from lunar_sim.robot import load_robot

SCOUT = Path(__file__).parents[1] / "examples" / "scout.urdf"


def test_plain_robot_uses_its_own_sensors_and_controllers(tmp_path: Path) -> None:
    """Preserve the user controller and selectively disable camera export."""
    robot = load_robot(SCOUT)
    assert robot.name == "scout" and robot.base_link is None
    assert robot.clearance == pytest.approx(0.34)
    assert not robot.wheels
    model = ET.parse(robot.write(tmp_path))
    assert model.findtext("gazebo/sensor/topic") == "/scout/front/image"
    assert [p.get("name") for p in model.findall("gazebo/plugin")] == [
        "gz::sim::systems::DiffDrive"
    ]
    assert model.find(".//collide_bitmask") is None
    physics = ET.parse(load_robot(SCOUT, sensors=False).write(tmp_path))
    assert physics.find(".//sensor") is None
    assert physics.findtext("gazebo/plugin/topic") == "/scout/cmd_vel"


@pytest.mark.parametrize("soil", ["scm", "bekker-wong"])
def test_wheel_detection_and_explicit_mapping_agree(tmp_path: Path, soil: str) -> None:
    """Match inferred and configured wheel geometry and collision masks."""
    robot = load_robot(SCOUT, soil=soil)
    configured = load_robot(SCOUT, soil=soil, config=SCOUT.with_suffix(".yaml"))
    assert configured.base_link == "chassis"
    assert robot.wheels == configured.wheels
    model = ET.parse(robot.write(tmp_path))
    plugin = model.find("gazebo/plugin[@name='lunar::SoilSystem']")
    assert plugin is not None
    assert plugin.findtext("mode") == soil
    assert plugin.findtext("heightmap") == str(tmp_path / "soil.bin")
    assert (plugin.find("deformation") is not None) == (soil == "scm")
    assert {w.text for w in plugin.findall("wheel")} == {
        "wheel_fl",
        "wheel_fr",
        "wheel_rl",
        "wheel_rr",
    }
    assert model.find("gazebo[@reference='chassis']/collision") is None
    for wheel in plugin.findall("wheel"):
        mask = f"gazebo[@reference='{wheel.text}']/collision/surface/contact/collide_bitmask"
        assert model.findtext(mask) == "1"
        assert float(wheel.attrib["radius"]) == 0.21
        assert float(wheel.attrib["width"]) == 0.14
        np.testing.assert_array_equal(np.fromstring(wheel.attrib["axis"], sep=" "), [0, 1, 0])
    assert robot.root.find(".//collide_bitmask") is None


@pytest.mark.skipif(not shutil.which("gz"), reason="requires Gazebo's URDF converter")
def test_wheel_masks_survive_gazebo_conversion(tmp_path: Path) -> None:
    """Check wheel masks after conversion from URDF to SDF."""
    path = load_robot(SCOUT, soil="scm").write(tmp_path)
    sdf = ET.fromstring(subprocess.check_output(["gz", "sdf", "-p", path]))
    wheels = sdf.findall("model/plugin[@name='lunar::SoilSystem']/wheel")
    assert len(wheels) == 4
    for wheel in wheels:
        mask = f"model/link[@name='{wheel.text}']/collision/surface/contact/collide_bitmask"
        assert int(sdf.findtext(mask, ""), 0) == 1


def test_suspension_cylinders_are_not_wheels(tmp_path: Path) -> None:
    """Exclude compound suspension links when detecting tires."""
    source = tmp_path / "suspension.urdf"
    rods = """<link name="beam">
      <collision><origin xyz="0.2 0 0"/><geometry><cylinder radius=".04" length=".4"/></geometry></collision>
      <collision><origin xyz="-.2 0 0"/><geometry><cylinder radius=".04" length=".4"/></geometry></collision>
    </link>
    <joint name="pivot" type="revolute"><parent link="chassis"/><child link="beam"/>
      <axis xyz="0 1 0"/><limit lower="-.2" upper=".2" effort="50" velocity="1"/>
    </joint>"""
    source.write_text(
        SCOUT.read_text().replace("</robot>", rods + "</robot>").replace("wheel_", "tire_")
    )
    robot = load_robot(source, soil="scm")
    assert set(robot.wheels) == {"tire_fl", "tire_fr", "tire_rl", "tire_rr"}


def test_rotated_fixed_child_and_compound_collision_clearance(tmp_path: Path) -> None:
    """Derive spawn clearance from transformed child collision shapes."""
    path = tmp_path / "leg.urdf"
    path.write_text("""<robot name="leg"><link name="body"/>
    <link name="foot">
      <collision><origin xyz="0.1 0 0"/><geometry><box size=".3 .5 .1"/></geometry></collision>
      <collision><origin xyz="0.2 0 0"/><geometry><sphere radius=".1"/></geometry></collision>
    </link>
    <joint name="ankle" type="fixed"><parent link="body"/><child link="foot"/>
      <origin xyz="0 0 -0.5" rpy="0 1.570796327 0"/>
    </joint></robot>""")
    robot = load_robot(path)
    assert robot.clearance == pytest.approx(0.8)
    with pytest.raises(ValueError, match="terramechanics.wheels"):
        load_robot(path, soil="scm")


def test_mesh_resolution_and_source_protection(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Resolve local and package meshes without overwriting the input URDF."""
    pkg = tmp_path / "install" / "share" / "robot_description"
    pkg.mkdir(parents=True)
    (pkg / "wheel.stl").touch()
    (tmp_path / "local.stl").touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path / "install"))
    source = tmp_path / "robot.urdf"
    content = """<robot name="mesh"><link name="hull">
        <collision><geometry><mesh filename="package://robot_description/wheel.stl"/></geometry></collision>
        <visual><geometry><mesh filename="local.stl"/></geometry></visual>
        </link></robot>"""
    source.write_text(content)
    robot = load_robot(source)
    assert robot.clearance is None
    assert [m.get("filename") for m in robot.root.findall(".//mesh")] == [
        (pkg / "wheel.stl").as_uri(),
        (tmp_path / "local.stl").as_uri(),
    ]
    with pytest.raises(ValueError, match="overwriting"):
        robot.write(tmp_path)
    assert source.read_text() == content
    monkeypatch.delenv("AMENT_PREFIX_PATH")
    with pytest.raises(FileNotFoundError, match="workspace"):
        load_robot(source)


def test_xacro_arguments_are_passed_literally(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Forward xacro mappings as separate arguments without a shell."""
    path = tmp_path / "scout.urdf.xacro"
    path.touch()
    args = ("prefix:=a b", "use_lidar:=false")

    def expand(cmd: list[str], **kwargs: object) -> subprocess.CompletedProcess[bytes]:
        """Capture the exact xacro arguments and return a valid sample description."""
        assert cmd == ["xacro", str(path), *args]
        assert not kwargs.get("shell")
        return subprocess.CompletedProcess(cmd, 0, stdout=SCOUT.read_bytes())

    monkeypatch.setattr(subprocess, "run", expand)
    assert load_robot(path, xacro_args=args).clearance == pytest.approx(0.34)
    with pytest.raises(ValueError, match="key:=value"):
        load_robot(path, xacro_args=("--output",))


@pytest.mark.skipif(not shutil.which("xacro"), reason="requires the xacro executable")
def test_real_xacro_uses_supplied_dimensions(tmp_path: Path) -> None:
    """Use a real xacro expansion to compute clearance from a size mapping."""
    source = tmp_path / "sphere.urdf.xacro"
    source.write_text("""<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="sphere">
    <xacro:arg name="size" default="0.5"/>
    <link name="body"><collision><geometry>
      <sphere radius="$(arg size)"/>
    </geometry></collision></link></robot>""")
    robot = load_robot(source, xacro_args=("size:=0.35",))
    assert robot.clearance == pytest.approx(0.35)


def test_missing_xacro_or_invalid_urdf(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Report missing xacro tools and malformed robot descriptions."""
    source = tmp_path / "scout.xacro"
    source.touch()
    monkeypatch.setenv("PATH", str(tmp_path))
    with pytest.raises(FileNotFoundError, match="Install xacro"):
        load_robot(source)
    invalid = tmp_path / "bad.urdf"
    invalid.write_text('<robot name="bad"><link name="body"/>')
    with pytest.raises(ValueError, match="Invalid URDF"):
        load_robot(invalid)


def test_override_nonstandard_wheel(tmp_path: Path) -> None:
    """Apply wheel defaults and per-link geometry to noncylindrical tires."""
    urdf = tmp_path / "custom.urdf"
    urdf.write_text(
        SCOUT.read_text().replace(
            '<cylinder radius="0.21" length="0.14"/>', '<sphere radius="0.21"/>'
        )
    )
    with pytest.raises(ValueError, match="radius and width"):
        load_robot(urdf, soil="scm")
    config = tmp_path / "robot.yaml"
    config.write_text("""terramechanics:
  model: scm
  soil: lunar_regolith
  wheel_defaults: {radius: 0.20, width: 0.13}
  wheels: [wheel_fl, wheel_fr, wheel_rl, {link: wheel_rr, width: 0.15, axis: [0,-2,0]}]
""")
    robot = load_robot(urdf, soil="scm", config=config)
    assert robot.wheels["wheel_fr"]["width"] == "0.13"
    assert robot.wheels["wheel_rr"]["width"] == "0.15"
    assert robot.wheels["wheel_rr"]["axis"] == "0.0 -1.0 0.0"


@pytest.mark.parametrize(
    "config, error",
    [
        ("bad: [", "Invalid robot config"),
        ("robot: {base_lik: body}", "base_lik"),
        ("robot: {base_link: nonexistent}", "base_link"),
        ("terramechanics: {model: rigid}", "--soil"),
        ("terramechanics: {soil: sand}", "lunar_regolith"),
        ("terramechanics: {wheel_defaults: {diameter: 0.4}}", "diameter"),
        ("terramechanics: {wheels: [wheel_fr, wheel_fr]}", "rotating wheel"),
        ("terramechanics: {wheels: [chassis]}", "rotating wheel"),
        ("terramechanics: {wheel_defaults: {axis: [0,0,0]}}", "nonzero"),
        ("terramechanics: {wheel_defaults: {radius: .inf}}", "radius and width"),
    ],
)
def test_bad_configuration(tmp_path: Path, config: str, error: str) -> None:
    """Reject malformed YAML and inconsistent terramechanics settings."""
    path = tmp_path / "settings.yaml"
    path.write_text(config)
    with pytest.raises(ValueError, match=error):
        load_robot(SCOUT, config=path, soil="scm")
