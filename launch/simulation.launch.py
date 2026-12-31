"""Start the lunar world with a supplied URDF, Xacro or the example rover."""

from lunar_gazebo_bringup import description


def generate_launch_description():
    return description(world_only=False)
