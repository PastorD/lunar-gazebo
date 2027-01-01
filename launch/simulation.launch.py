"""Start the lunar world with a supplied URDF, Xacro or the example rover."""

from __future__ import annotations

from typing import TYPE_CHECKING

from lunar_gazebo_bringup import description

if TYPE_CHECKING:
    from launch import LaunchDescription


def generate_launch_description() -> LaunchDescription:
    """Create the ROS 2 launch description for a world with a rover."""
    return description(world_only=False)
