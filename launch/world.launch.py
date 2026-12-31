"""Start the lunar environment for a separately spawned robot."""

from lunar_gazebo_bringup import description


def generate_launch_description():
    return description(world_only=True)
