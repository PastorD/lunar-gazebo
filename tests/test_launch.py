"""Check both launch argument sets against the real CLI without requiring ROS."""

import runpy
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import pytest

from lunar_sim import __version__, cli

ROOT = Path(__file__).parents[1]
bringup = runpy.run_path(str(ROOT / "launch/lunar_gazebo_bringup.py"))


def options(world_only=False, **overrides):
    schema = bringup["COMMON"] | bringup["WORLD" if world_only else "SIMULATION"]
    assert overrides.keys() <= schema.keys()
    values = {name: default for name, (default, _) in schema.items()}
    values.update(overrides)
    return cli.parser().parse_args(bringup["arguments"](values, world_only=world_only))


def test_manifest_and_defaults():
    manifest = ET.parse(ROOT / "package.xml")
    assert manifest.findtext("name") == "lunar_gazebo"
    assert manifest.findtext("version") == __version__
    assert manifest.findtext("export/build_type") == "ament_cmake"
    assert options() == cli.parser().parse_args(["run"])
    assert options(True) == cli.parser().parse_args(["run", "--world-only"])
    assert options(True, follow="scout").follow == "scout"


def test_custom_robot_arguments(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    args = options(
        robot="my rover/robot.urdf.xacro",
        robot_config="config/scout.yaml",
        spawn_height="0.52",
        xacro_args='wheel_radius=0.1 label:="test robot" tag="x;echo no"',
        headless="true",
        record="1",
        local_hour="9",
        photometry="lroc4",
        photo_hz="0.5",
        soil="scm",
        until="7",
    )
    assert args.robot == tmp_path / "my rover/robot.urdf.xacro"
    assert args.robot_config == tmp_path / "config/scout.yaml"
    assert args.xacro_arg == ["wheel_radius:=0.1", "label:=test robot", "tag:=x;echo no"]
    assert args.spawn_height == 0.52 and args.headless and args.record
    assert (args.hour, args.model, args.photo_hz, args.soil, args.until) == (
        9,
        "lroc4",
        0.5,
        "scm",
        7,
    )


def test_invalid_arguments_and_failed_process():
    with pytest.raises(ValueError, match="headless"):
        options(headless="typo")
    with pytest.raises(ValueError, match="xacro_args"):
        options(xacro_args="missing_mapping")
    failed = SimpleNamespace(returncode=2)
    with pytest.raises(RuntimeError, match="status 2"):
        bringup["_check_exit"](failed, SimpleNamespace(is_shutdown=False))
    bringup["_check_exit"](failed, SimpleNamespace(is_shutdown=True))
