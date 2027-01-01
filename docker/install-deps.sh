#!/bin/bash
# The final stage needs the simulator and ROS CLI. Compilation stays in the builder.
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive
ros="ros-${ROS_DISTRO:?}"
apt-get update
case "$1" in
  runtime)
    packages=(ca-certificates tini libegl1 libgl1-mesa-dri libegl-mesa0 libgl1 libgomp1
      "$ros-ros2launch" "$ros-ros2pkg" "$ros-ros2run" "$ros-ros2topic" "$ros-xacro"
      "$ros-ros2bag" "$ros-rosbag2-storage-mcap" "$ros-tf2-msgs" "$ros-nav-msgs"
      "$ros-sensor-msgs" "$ros-geometry-msgs" "$ros-rosgraph-msgs" "$ros-builtin-interfaces"
      "$ros-std-msgs" "$ros-rclpy" "$ros-ament-index-python")
    case "$ROS_DISTRO" in
      lyrical)
        packages+=("$ros-gz-sim-vendor" "$ros-ros-gz-bridge" "$ros-ros-gz-sim")
        ;;
      jazzy)
        apt-get install -y --no-install-recommends curl ca-certificates
        curl --retry 4 -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/osrf.gpg
        echo 'deb [signed-by=/usr/share/keyrings/osrf.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable noble main' > /etc/apt/sources.list.d/gazebo.list
        apt-get update
        packages+=(gz-tools2 gz-sim10-cli gz-transport15-cli sdformat16-cli
          libgz-rendering10-ogre2 python3-gz-transport15 python3-gz-msgs12)
        ;;
      *) echo "Use ROS_DISTRO=lyrical or jazzy" >&2; exit 2 ;;
    esac
    ;;
  build)
    packages=(build-essential cmake python3-dev python3-setuptools python3-colcon-common-extensions
      "$ros-ament-cmake" "$ros-ament-cmake-python")
    if [[ "$ROS_DISTRO" == jazzy ]]; then
        packages+=(libgz-sim10-dev libgz-common7-dev libgz-plugin4-dev)
    fi
    ;;
  *) exit 2 ;;
esac
apt-get install -y --no-install-recommends "${packages[@]}"
rm -rf /var/lib/apt/lists/*
