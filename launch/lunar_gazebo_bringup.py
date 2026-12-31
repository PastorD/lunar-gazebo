"""ROS 2 launch entry points for the uv-managed simulator checkout."""

import os
import shlex
import shutil
import tempfile
from pathlib import Path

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
    "soil": ("rigid", "Wheel contact (rigid, bekker-wong or scm)"),
    "photometry": ("hapke", "Photometric camera model"),
    "backend": ("cpu", "Photometry backend (cpu, gpu or gl)"),
    "photo_hz": ("1", "Photometric updates in simulated Hz (0 for Gazebo sensors only)"),
    "record": ("false", "Save the last native and photometric samples"),
}
WORLD = {"follow": ("", "Track this externally spawned model for terrain streaming")}
FLAGS = {"headless", "physics_only", "regional_only", "record"}
PATHS = {"robot", "robot_config", "out", "cache"}
OPTIONS = {"local_hour": "hour", "photometry": "model"}


def arguments(values, *, world_only):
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


def _check_exit(event, context):
    if event.returncode and not context.is_shutdown:
        raise RuntimeError(f"Lunar simulation exited with status {event.returncode}")


def description(*, world_only):
    from ament_index_python.packages import get_package_prefix
    from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
    from launch.substitutions import LaunchConfiguration

    from launch import LaunchDescription

    options = COMMON | (WORLD if world_only else SIMULATION)

    def start(context):
        if not shutil.which("uv"):
            raise RuntimeError("Install uv and add it to PATH before launching Lunar Gazebo.")
        prefix = Path(get_package_prefix("lunar_gazebo"))
        source = Path((prefix / "share/lunar_gazebo/source-dir.txt").read_text().rstrip())
        if not (source / "uv.lock").is_file():
            raise RuntimeError(f"Missing Lunar Gazebo checkout at {source}. Rebuild with colcon.")
        values = {name: LaunchConfiguration(name).perform(context) for name in options}
        if not values["out"]:
            root = Path(os.environ.get("ROS_HOME", "~/.ros")).expanduser() / "lunar_gazebo"
            root.mkdir(parents=True, exist_ok=True)
            values["out"] = tempfile.mkdtemp(dir=root, prefix="run-")
        cmd = ["uv", "run", "--locked", "--project", str(source), "lunar"]
        cmd.extend(arguments(values, world_only=world_only))
        paths = [str(prefix / "lib"), os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")]
        return [
            ExecuteProcess(
                cmd=cmd,
                additional_env={"GZ_SIM_SYSTEM_PLUGIN_PATH": os.pathsep.join(filter(None, paths))},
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
