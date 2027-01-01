"""Check both launch argument sets against the real CLI without requiring ROS."""

import runpy
import xml.etree.ElementTree as ET
from argparse import Namespace
from pathlib import Path
from types import SimpleNamespace

import pytest

from lunar_sim import __version__, cli

ROOT = Path(__file__).parents[1]
bringup = runpy.run_path(str(ROOT / "launch/lunar_gazebo_bringup.py"))


def options(world_only: bool = False, **overrides: str) -> Namespace:
    """Translate launch defaults and overrides with the real CLI parser."""
    schema = bringup["COMMON"] | bringup["WORLD" if world_only else "SIMULATION"]
    assert overrides.keys() <= schema.keys()
    values = {name: default for name, (default, _) in schema.items()}
    values.update(overrides)
    return cli.parser().parse_args(bringup["arguments"](values, world_only=world_only))


def test_night_launch() -> None:
    """Forward night lighting and chassis camera settings through launch."""
    args = options(
        local_hour="0",
        season="90",
        headlights="true",
        camera_mount="chassis",
        cameras="dash",
        headlight_intensity="12",
    )
    assert (args.hour, args.season) == (0, 90)
    assert args.headlights and args.headlight_intensity == 12
    assert args.camera_mount == "chassis" and args.cameras == "dash"


def test_manifest_and_defaults() -> None:
    """Match package metadata and both launch modes to CLI defaults."""
    manifest = ET.parse(ROOT / "package.xml")
    assert manifest.findtext("name") == "lunar_gazebo"
    assert manifest.findtext("version") == __version__
    assert manifest.findtext("export/build_type") == "ament_cmake"
    assert options() == cli.parser().parse_args(["run"])
    assert options(True) == cli.parser().parse_args(["run", "--world-only"])
    assert options(True, follow="scout").follow == "scout"


@pytest.mark.parametrize("world_only", [True, False])
def test_installed_launch_command(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, world_only: bool
) -> None:
    """Resolve the installed executable and allocate an output per launch."""
    prefix = tmp_path / "ROS overlay"
    executable = prefix / "lib/lunar_gazebo/lunar"
    values = {"out": "", "site": "pole"}
    monkeypatch.setenv("ROS_HOME", str(tmp_path / "ros"))
    monkeypatch.setenv("PATH", "")
    with pytest.raises(RuntimeError, match="Missing Lunar Gazebo executable"):
        bringup["command"](prefix, values, world_only=world_only)
    executable.parent.mkdir(parents=True)
    executable.touch(mode=0o755)
    outputs = []
    for _ in range(2):
        cmd = bringup["command"](prefix, values, world_only=world_only)
        assert cmd[:2] == [str(executable), "run"]
        args = cli.parser().parse_args(cmd[1:])
        assert args.site == "pole" and args.world_only == world_only
        assert args.out.is_dir() and args.out.parent == tmp_path / "ros/lunar_gazebo"
        outputs.append(args.out)
    assert outputs[0] != outputs[1]


def test_custom_robot_arguments(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Preserve relative paths, quoted xacro values and run settings."""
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


def test_invalid_arguments_and_failed_process() -> None:
    """Report malformed launch arguments and unexpected process exits."""
    with pytest.raises(ValueError, match="headless"):
        options(headless="typo")
    with pytest.raises(ValueError, match="xacro_args"):
        options(xacro_args="missing_mapping")
    failed = SimpleNamespace(returncode=2)
    with pytest.raises(RuntimeError, match="status 2"):
        bringup["_check_exit"](failed, SimpleNamespace(is_shutdown=False))
    bringup["_check_exit"](failed, SimpleNamespace(is_shutdown=True))
