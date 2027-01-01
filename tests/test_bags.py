"""Read back a multi-chunk trajectory, including the actual CDR payloads."""

import shutil
import subprocess

import numpy as np
import pytest
import yaml
from rosbags.interfaces import QosDurability
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
from scipy.spatial.transform import Rotation

from lunar_sim.bags import Bag
from lunar_sim.rover import Rover, transform


def quaternion(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()


def test_mcap_replay(tmp_path):
    rover = Rover()
    path = tmp_path / "drive"
    names = {
        j.get("name"): 0.0 for j in rover.description.findall("joint") if j.get("type") != "fixed"
    }
    names["head_pitch_joint"] = 0.2
    rates = dict.fromkeys(names, 0.0)
    rates["front_left_wheel_joint"] = 1.25
    pose = transform([2, -3, 0.9], [0.1, 0.2, 0.3])
    image = np.arange(36 * 64, dtype=np.uint8).reshape(36, 64)
    # A full OS1 scan forces the writer to close a chunk and build a seek index.
    cloud = np.full((128, 1024, 3), np.nan, dtype="f")
    cloud[1, 200] = [1.25, 2, 3.5]
    with Bag(path, rover, 64) as bag:
        for t in (0.0, 1.125):
            bag.motion(t, pose, [1, 0, 0], [0, 0, 0.3], [0, 0, 1.62], names, rates)
            bag.camera(t, image)
            bag.lidar(t, cloud)

    meta = yaml.safe_load((path / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    assert meta["storage_identifier"] == "mcap"
    assert meta["message_count"] == 17
    assert meta["duration"]["nanoseconds"] == 1_125_000_000
    assert (path / meta["relative_file_paths"][0]).read_bytes().startswith(b"\x89MCAP0\r\n")
    types = get_typestore(Stores.ROS2_JAZZY)
    with Reader(path) as reader:
        assert reader.message_count == 17
        static = next(c for c in reader.connections if c.topic == "/tf_static")
        assert static.ext.offered_qos_profiles[0].durability == QosDurability.TRANSIENT_LOCAL
        messages = {}
        for conn, t, data in reader.messages():
            assert conn.ext.serialization_format == "cdr"
            msg = types.deserialize_cdr(data, conn.msgtype)
            messages[conn.topic] = msg
            if hasattr(msg, "header"):
                stamp = msg.header.stamp
                assert stamp.sec * 10**9 + stamp.nanosec == t
        assert len(list(reader.messages(start=1_000_000_000))) == 8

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
    np.testing.assert_array_equal(camera.data.reshape(36, 64), image)
    info = messages["/rover/stereo_left/camera_info"]
    assert info.header == camera.header
    np.testing.assert_allclose(info.k[[0, 2, 5]], [32 / np.tan(np.deg2rad(35)), 31.5, 17.5])
    assert tf[camera.header.frame_id].header.frame_id == "base_link"
    np.testing.assert_allclose(
        quaternion(tf[camera.header.frame_id].transform.rotation)[:, 2],
        rover.sensor_offset("stereo_left")[:3, 0], atol=1e-12
    )
    scan = messages["/rover/os1/points_masked"]
    assert [field.name for field in scan.fields] == list("xyz")
    assert (scan.height, scan.width, scan.row_step, scan.point_step) == (128, 1024, 12288, 12)
    assert not scan.is_dense and not scan.is_bigendian
    np.testing.assert_equal(scan.data.view("<f4").reshape(cloud.shape), cloud)
    np.testing.assert_allclose(
        quaternion(tf[scan.header.frame_id].transform.rotation),
        rover.sensor_in_head("os1_rev8")[:3, :3],
    )
    if shutil.which("ros2"):
        subprocess.run(["ros2", "bag", "info", str(path)], check=True, timeout=30)


def test_failed_capture_does_not_finalize(tmp_path):
    path = tmp_path / "bad"
    with pytest.raises(ValueError, match="uint8"), Bag(path, Rover(), 64) as bag:
        bag.camera(0, np.zeros((36, 64)))
    assert not (path / "metadata.yaml").exists()
