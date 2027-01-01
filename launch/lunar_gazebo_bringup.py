"""ROS 2 launch entry points for the installed simulator."""

from __future__ import annotations

import os
import shlex
import tempfile
from collections.abc import Mapping
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from launch.events.process import ProcessExited

    from launch import LaunchContext, LaunchDescription

COMMON = {
    "site": ("mouton", "Lunar polar site preset"),
    "local_hour": ("14", "Local solar hour over a lunar day"),
    "season": ("270", "Solar longitude in degrees"),
    "quality": ("standard", "Mesh quality (fast, standard or fine)"),
    "seed": ("42", "Procedural terrain seed"),
    "clear_radius": ("2.4", "Level spawn pad radius in metres"),
    "cache": ("", "DEM cache directory (default ~/.cache/lunar-gazebo)"),
    "out": ("", "Output directory (default a new run under ROS_HOME/lunar_gazebo)"),
    "headless": ("false", "Run the EGL server without a GUI"),
    "physics_only": ("false", "Disable cameras and lidar"),
    "regional_only": ("false", "Use the 80 m grid without the local DEM"),
    "until": ("0", "Stop after this many simulated seconds (0 for continuous)"),
    "timeout": ("0", "Wall time limit in seconds (0 for no limit)"),
}
SIMULATION = {
    "robot": ("", "URDF or Xacro path (empty for the example rover)"),
    "robot_config": ("", "Optional YAML robot and wheel configuration"),
    "xacro_args": ("", "Space-separated Xacro parameters, e.g. prefix=left use_imu=true"),
    "spawn_height": ("", "Robot origin height above the ground in metres"),
    "yaw": ("0", "Initial yaw in degrees counterclockwise from east"),
    "cameras": ("stereo", "Reference rover camera set (left, stereo, dash, all)"),
    "camera_mount": ("chassis", "Reference cameras on the front chassis or mast"),
    "headlights": ("false", "Enable the two front chassis spotlights"),
    "headlight_intensity": ("15", "Relative power of each spotlight when enabled"),
    "soil": ("rigid", "Wheel contact (rigid, bekker-wong or scm)"),
    "photometry": ("hapke", "Photometric camera model"),
    "backend": ("cpu", "Photometry backend (cpu, gpu or gl)"),
    "photo_hz": ("1", "Photometric updates in simulated Hz (0 for Gazebo sensors only)"),
    "record": ("false", "Save the last native and photometric samples"),
}
WORLD = {"follow": ("", "Track this externally spawned model for terrain streaming")}
FLAGS = {"headless", "physics_only", "regional_only", "record", "headlights"}
PATHS = {"robot", "robot_config", "out", "cache"}
OPTIONS = {"local_hour": "hour", "photometry": "model"}


def arguments(values: Mapping[str, str], *, world_only: bool) -> list[str]:
    """Produce literal argv entries. ROS launch and Xacro both use := separators."""
    args = ["run"]
    if world_only:
        args.append("--world-only")
    for name, value in values.items():
        key = "--" + OPTIONS.get(name, name).replace("_", "-")
        if name in FLAGS:
            if value.lower() in ("true", "1"):
                args.append(key)
            elif value.lower() not in ("false", "0"):
                raise ValueError(f"{name} must be true or false")
        elif name == "xacro_args":
            for item in shlex.split(value):
                param, sep, data = item.partition("=")
                param = param.removesuffix(":")
                if not param or not sep:
                    raise ValueError("Use space-separated key=value mappings in xacro_args")
                args.extend(["--xacro-arg", f"{param}:={data}"])
        elif value:
            if name in PATHS:
                value = str(Path(value).expanduser().resolve())
            args.extend([key, value])
    return args


def _check_exit(event: ProcessExited, context: LaunchContext) -> None:
    if event.returncode and not context.is_shutdown:
        raise RuntimeError(f"Lunar simulation exited with status {event.returncode}")


def command(prefix: str | Path, values: Mapping[str, str], *, world_only: bool) -> list[str]:
    """Resolve the installed simulator and reserve a fresh output directory by default."""
    executable = Path(prefix) / "lib/lunar_gazebo/lunar"
    if not os.access(executable, os.X_OK):
        raise RuntimeError(f"Missing Lunar Gazebo executable at {executable}")
    if not values["out"]:
        root = Path(os.environ.get("ROS_HOME", "~/.ros")).expanduser() / "lunar_gazebo"
        root.mkdir(parents=True, exist_ok=True)
        values = {**values, "out": tempfile.mkdtemp(dir=root, prefix="run-")}
    return [str(executable), *arguments(values, world_only=world_only)]


def description(*, world_only: bool) -> LaunchDescription:
    """Declare the world or simulator arguments and launch the selected process."""
    from ament_index_python.packages import get_package_prefix
    from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
    from launch.substitutions import LaunchConfiguration

    from launch import LaunchDescription

    options = COMMON | (WORLD if world_only else SIMULATION)

    def start(context: LaunchContext) -> list[ExecuteProcess]:
        """Resolve launch arguments and start the simulator process."""
        values = {name: LaunchConfiguration(name).perform(context) for name in options}
        return [
            ExecuteProcess(
                cmd=command(get_package_prefix("lunar_gazebo"), values, world_only=world_only),
                output="screen",
                on_exit=_check_exit,
                # The simulator gives its Gazebo process group 15 s to shut down.
                sigterm_timeout="20",
            )
        ]

    declarations = [
        DeclareLaunchArgument(name, default_value=default, description=help_text)
        for name, (default, help_text) in options.items()
    ]
    return LaunchDescription([*declarations, OpaqueFunction(function=start)])
