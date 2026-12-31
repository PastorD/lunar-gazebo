"""Relay ROS 2 Float64 commands to Gazebo Jetty with a wheel-speed watchdog."""

import sys
import time
from math import isfinite
from pathlib import Path

import yaml

WHEEL_TIMEOUT_S = 0.75


def bindings():
    entries = yaml.safe_load(Path(__file__).with_name("bridge.yaml").read_text())
    return [e for e in entries if e["direction"] == "ROS_TO_GZ"]


def main():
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
    last_drive = None

    def forward(msg, topic):
        nonlocal last_drive
        if not isfinite(msg.data):
            node.get_logger().warning("Ignored a non-finite target")
            return
        if topic == wheel:
            last_drive = time.monotonic()
        pubs[topic].publish(Double(data=msg.data))

    def stop_if_idle():
        nonlocal last_drive
        if last_drive is not None and time.monotonic() - last_drive > WHEEL_TIMEOUT_S:
            pubs[wheel].publish(Double(data=0.0))
            last_drive = None

    for topic in pubs:
        node.create_subscription(Float64, topic, lambda msg, t=topic: forward(msg, t), 1)
    node.create_timer(0.1, stop_if_idle)
    node.get_logger().info(f"Lunar command bridge ready. Wheel watchdog is {WHEEL_TIMEOUT_S} seconds.")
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
