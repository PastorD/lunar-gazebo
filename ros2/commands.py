"""Relay ROS 2 Float64 commands to Gazebo Jetty with a wheel-speed watchdog."""

import argparse
import sys
import time
from math import isfinite
from pathlib import Path

import yaml

WHEEL_TIMEOUT_S = 0.75


def bindings() -> list[dict[str, str]]:
    """Load the ROS-to-Gazebo command mappings from the source or installed package."""
    path = Path(__file__).with_name("bridge.yaml")
    if not path.is_file():
        from ament_index_python.packages import get_package_share_path

        path = get_package_share_path("lunar_gazebo") / "ros2/bridge.yaml"
    entries = yaml.safe_load(path.read_text())
    return [e for e in entries if e["direction"] == "ROS_TO_GZ"]


def main() -> None:
    """Relay commands and stop the wheels when the ROS publisher falls silent."""
    # Keep ROS arguments in sys.argv for rclpy.init.
    argparse.ArgumentParser(description=__doc__, allow_abbrev=False).parse_known_args()
    if Path("/usr/lib/python3/dist-packages/gz").is_dir():
        sys.path.append("/usr/lib/python3/dist-packages")
    import rclpy
    from gz.msgs.double_pb2 import Double
    from gz.transport import Node
    from std_msgs.msg import Float64

    rclpy.init()
    node = rclpy.create_node("lunar_commands")
    transport = Node()
    pubs = {
        e["ros_topic_name"]: transport.advertise(e["gz_topic_name"], Double) for e in bindings()
    }
    wheel = "/rover/wheel_speed"
    last_drive: float | None = None

    def forward(msg: Float64, topic: str) -> None:
        """Relay finite control targets and reset the drive watchdog."""
        nonlocal last_drive
        if not isfinite(msg.data):
            node.get_logger().warning("Ignored a non-finite target")
            return
        if topic == wheel:
            last_drive = time.monotonic()
        pubs[topic].publish(Double(data=msg.data))

    def stop_if_idle() -> None:
        """Stop the wheels after a gap in speed commands."""
        nonlocal last_drive
        if last_drive is not None and time.monotonic() - last_drive > WHEEL_TIMEOUT_S:
            pubs[wheel].publish(Double(data=0.0))
            last_drive = None

    for topic in pubs:
        node.create_subscription(Float64, topic, lambda msg, t=topic: forward(msg, t), 1)
    node.create_timer(0.1, stop_if_idle)
    node.get_logger().info(
        f"Lunar command bridge ready. Wheel watchdog is {WHEEL_TIMEOUT_S} seconds."
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        pubs[wheel].publish(Double(data=0.0))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
