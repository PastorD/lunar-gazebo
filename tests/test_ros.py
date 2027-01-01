"""Verify every command target against the generated Gazebo controllers."""

import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from lunar_sim.rover import CAMERAS, Rover
from ros2.commands import bindings


def test_bridge_matches_controllers(tmp_path: Path) -> None:
    """Match each ROS command and sensor topic to the generated rover."""
    root = ET.parse(Rover().write(tmp_path, "scm", 0, CAMERAS, 320))
    config = yaml.safe_load((Path(__file__).parents[1] / "ros2" / "bridge.yaml").read_text())
    assert len(set(m["ros_topic_name"] for m in config)) == len(config)
    assert len(bindings()) == 7
    targets = [e.text for e in root.findall(".//plugin/topic")]
    assert targets.count("/rover/wheel_speed") == 6
    assert {e["gz_topic_name"] for e in bindings()} == set(targets)
    for e in bindings():
        assert e["ros_type_name"] == "std_msgs/msg/Float64"
        assert e["gz_type_name"] == "gz.msgs.Double"
    outputs = {e["gz_topic_name"] for e in config if e["direction"] == "GZ_TO_ROS"}
    for name in CAMERAS:
        assert {f"/rover/{name}", f"/lunar/{name}/image", f"/rover/{name}/camera_info"} <= outputs
    assert {"/clock", "/rover/os1/points_masked", "/lunar/os1/points"} <= outputs
