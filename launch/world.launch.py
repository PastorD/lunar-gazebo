"""Start the lunar environment for a separately spawned robot."""

from __future__ import annotations

from typing import TYPE_CHECKING

from lunar_gazebo_bringup import description

if TYPE_CHECKING:
    from launch import LaunchDescription


def generate_launch_description() -> LaunchDescription:
    """Create the ROS 2 launch description for terrain alone."""
    return description(world_only=True)
