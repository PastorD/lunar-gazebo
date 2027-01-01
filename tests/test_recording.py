"""Read back a multi-chunk trajectory, including the actual CDR payloads."""

import os
import subprocess
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation

from lunar_sim.rover import Rover, transform

pytest.importorskip("rclpy")
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from lunar_sim.recording import record


def quaternion(q: Any) -> np.ndarray:
    """Convert the ROS field order to a rotation matrix."""
    return Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()


def test_mcap_replay(tmp_path: Path) -> None:
    """Read back DDS messages recorded by the ROS CLI and check payloads and frames."""
    rover = Rover()
    path = tmp_path / "drive"
    names = {
        j.attrib["name"]: 0.0
        for j in rover.description.findall("joint")
        if j.get("type") != "fixed"
    }
    names["head_pitch_joint"] = 0.2
    rates = dict.fromkeys(names, 0.0)
    rates["front_left_wheel_joint"] = 1.25
    pose = transform([2, -3, 0.9], [0.1, 0.2, 0.3])
    image = np.arange(36 * 64, dtype=np.uint8).reshape(36, 64)
    # A full OS1 scan forces the writer to close a chunk and build a seek index.
    cloud = np.full((128, 1024, 3), np.nan, dtype="f")
    cloud[1, 200] = [1.25, 2, 3.5]
    with record(path, rover, 64, int(os.environ.get("ROS_DOMAIN_ID", "0"))) as bag:
        for t in (0.0, 1.125):
            bag.motion(
                t,
                pose,
                np.array([1, 0, 0]),
                np.array([0, 0, 0.3]),
                np.array([0, 0, 1.62]),
                names,
                rates,
            )
            bag.camera(image)
            bag.lidar(cloud)

    meta = yaml.safe_load((path / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    assert meta["storage_identifier"] == "mcap"
    assert meta["message_count"] == 17
    assert (path / meta["relative_file_paths"][0]).read_bytes().startswith(b"\x89MCAP0\r\n")
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    messages: dict[str, Any] = {}
    stamps = []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        messages[topic] = deserialize_message(data, types[topic])
        stamps.append(stamp)
    assert len(stamps) == 17
    assert min(stamps) == 1
    assert max(stamps) == 1_125_000_000
    assert len(types) == 9
    static = next(
        t["topic_metadata"]
        for t in meta["topics_with_message_count"]
        if t["topic_metadata"]["name"] == "/tf_static"
    )
    assert static["offered_qos_profiles"][0]["durability"] == "transient_local"

    stamp = messages["/clock"].clock
    assert (stamp.sec, stamp.nanosec) == (1, 125_000_000)
    odom = messages["/odom"]
    assert (odom.header.frame_id, odom.child_frame_id) == ("odom", "base_link")
    assert odom.twist.twist.linear.x == 1 and odom.pose.pose.position.y == -3
    imu = messages["/imu/data"]
    assert imu.linear_acceleration.z == 1.62 and imu.angular_velocity.z == 0.3
    np.testing.assert_allclose(quaternion(imu.orientation), pose[:3, :3])
    joints = messages["/joint_states"]
    assert dict(zip(joints.name, joints.position, strict=True)) == names
    assert dict(zip(joints.name, joints.velocity, strict=True)) == rates
    frames = messages["/tf"].transforms + messages["/tf_static"].transforms
    tf = {frame.child_frame_id: frame for frame in frames}
    assert len(tf) == len(frames) and set(tf) == set(rover.frames) | {"imu_link", "odom"}
    assert tf[imu.header.frame_id].header.frame_id == "base_link"
    np.testing.assert_allclose(
        quaternion(tf["head_pitch_link"].transform.rotation),
        Rotation.from_euler("y", 0.2).as_matrix(),
    )

    camera = messages["/rover/stereo_left/image_raw"]
    assert camera.encoding == "mono8" and camera.step == 64
    np.testing.assert_array_equal(np.asarray(camera.data).reshape(36, 64), image)
    info = messages["/rover/stereo_left/camera_info"]
    assert info.header == camera.header
    np.testing.assert_allclose(info.k[[0, 2, 5]], [32 / np.tan(np.deg2rad(35)), 31.5, 17.5])
    assert tf[camera.header.frame_id].header.frame_id == "base_link"
    np.testing.assert_allclose(
        quaternion(tf[camera.header.frame_id].transform.rotation)[:, 2],
        rover.sensor_offset("stereo_left")[:3, 0],
        atol=1e-12,
    )
    scan = messages["/rover/os1/points_masked"]
    assert [field.name for field in scan.fields] == list("xyz")
    assert (scan.height, scan.width, scan.row_step, scan.point_step) == (128, 1024, 12288, 12)
    assert not scan.is_dense and not scan.is_bigendian
    np.testing.assert_equal(np.frombuffer(scan.data, dtype="<f4").reshape(cloud.shape), cloud)
    np.testing.assert_allclose(
        quaternion(tf[scan.header.frame_id].transform.rotation),
        rover.sensor_in_head("os1_rev8")[:3, :3],
    )
    subprocess.run(["ros2", "bag", "info", str(path)], check=True, timeout=30)
    subprocess.run(
        ["ros2", "bag", "play", str(path), "--rate", "5", "--disable-keyboard-controls"],
        check=True,
        timeout=30,
    )
