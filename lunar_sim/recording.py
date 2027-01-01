"""Publish planned sensor samples to ROS 2 and supervise the standard MCAP recorder."""

from __future__ import annotations

import os
import signal
import subprocess
import time
from collections import Counter
from collections.abc import Generator
from contextlib import contextmanager
from pathlib import Path

import numpy as np
import yaml
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion, TransformStamped, Vector3
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

from .rover import Rover

_CLOCK_SETTLE = 0.005
_TOPICS = {
    "/clock": Clock,
    "/tf": TFMessage,
    "/tf_static": TFMessage,
    "/odom": Odometry,
    "/imu/data": Imu,
    "/joint_states": JointState,
    "/rover/stereo_left/image_raw": Image,
    "/rover/stereo_left/camera_info": CameraInfo,
    "/rover/os1/points_masked": PointCloud2,
}


def _quaternion(values: np.ndarray) -> Quaternion:
    x, y, z, w = map(float, values)
    return Quaternion(x=x, y=y, z=z, w=w)


def _vector(values: np.ndarray) -> Vector3:
    x, y, z = map(float, values)
    return Vector3(x=x, y=y, z=z)


def _tf(
    stamp: Time, parent: str, child: str, xyz: np.ndarray, rotation: Quaternion
) -> TransformStamped:
    tf = TransformStamped(header=Header(stamp=stamp, frame_id=parent), child_frame_id=child)
    tf.transform.translation = _vector(xyz)
    tf.transform.rotation = rotation
    return tf


class Samples:
    """ROS publishers for one kinematic trajectory, including static sensor mounts."""

    def __init__(self, node: Node, rover: Rover, width: int) -> None:
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publishers = {
            topic: node.create_publisher(
                kind,
                topic,
                latched if topic == "/tf_static" else (16 if topic.startswith("/rover/") else 256),
            )
            for topic, kind in _TOPICS.items()
        }
        self.counts: Counter[str] = Counter()
        self._previous_time = 0.0
        self.lidar_frame = rover.profile["frame"]
        camera = rover.sensors["stereo_left"]
        self.camera_frame = camera.findtext("frame_id")
        self.width = width
        self.focal = float(
            width / (2 * np.tan(float(camera.findtext("camera/horizontal_fov", "0")) / 2))
        )
        self.static = [
            _tf(Time(), "map", "odom", np.zeros(3), Quaternion(w=1.0)),
            _tf(Time(), "base_link", "imu_link", np.zeros(3), Quaternion(w=1.0)),
        ]
        self.joints: dict[str, tuple[str, str, np.ndarray]] = {}
        axes = []
        for joint in rover.description.findall("joint"):
            parent = joint.findall("parent")[0].attrib["link"]
            child = joint.findall("child")[0].attrib["link"]
            origin = joint.findall("origin")[0]
            xyz = np.fromstring(origin.attrib["xyz"], sep=" ")
            if joint.get("type") == "fixed":
                rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
                quat = _quaternion(Rotation.from_euler("xyz", rpy).as_quat())
                self.static.append(_tf(Time(), parent, child, xyz, quat))
            else:
                axes.append(np.fromstring(joint.findall("axis")[0].attrib["xyz"], sep=" "))
                self.joints[joint.attrib["name"]] = (parent, child, xyz)
        self.axes = np.asarray(axes)

    def _publish(self, topic: str, msg: object) -> None:
        self.publishers[topic].publish(msg)
        self.counts[topic] += 1
        # A retransmission of an image or scan can span several /clock ticks.
        # Keep simulation time fixed until DDS has delivered the sensor sample.
        if topic.startswith("/rover/"):
            self._wait_for_ack(topic)

    def _wait_for_ack(self, topic: str) -> None:
        if not self.publishers[topic].wait_for_all_acked(Duration(seconds=5)):
            raise RuntimeError(f"Unacknowledged data on {topic}")

    def motion(
        self,
        t: float,
        pose: np.ndarray,
        velocity: np.ndarray,
        angular: np.ndarray,
        acceleration: np.ndarray,
        joints: dict[str, float],
        rates: dict[str, float],
    ) -> None:
        """Publish the simulation clock, articulated TF, odometry and ideal IMU."""
        # Pace the stream at the requested motion rate. Never burst through
        # subsequent samples to catch up after rendering a large camera or scan.
        if t < self._previous_time:
            raise ValueError("Simulation time cannot run backwards")
        if t > self._previous_time:
            time.sleep(max(0.0, t - self._previous_time - _CLOCK_SETTLE))
        self._previous_time = t
        # Zero is uninitialized ROS time. Start the first sample at one nanosecond.
        sec, nanosec = divmod(max(1, round(t * 1e9)), 10**9)
        self.stamp = stamp = Time(sec=sec, nanosec=nanosec)
        self._publish("/clock", Clock(clock=stamp))
        # The recorder updates its ROS clock and consumes sensor data on separate
        # callbacks. Give it a scheduling interval before sending this time step.
        time.sleep(_CLOCK_SETTLE)
        if self.counts["/clock"] == 1:
            self._publish("/tf_static", TFMessage(transforms=self.static))
        xyz = pose[:3, 3]
        quat = _quaternion(Rotation.from_matrix(pose[:3, :3]).as_quat())
        odom = Odometry(header=Header(stamp=stamp, frame_id="odom"), child_frame_id="base_link")
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = map(
            float, xyz
        )
        odom.pose.pose.orientation = quat
        odom.twist.twist.linear = _vector(velocity)
        odom.twist.twist.angular = _vector(angular)
        imu = Imu(
            header=Header(stamp=stamp, frame_id="imu_link"),
            orientation=quat,
            angular_velocity=odom.twist.twist.angular,
            linear_acceleration=_vector(acceleration),
        )
        position = [joints[name] for name in self.joints]
        state = JointState(
            header=Header(stamp=stamp),
            name=list(self.joints),
            position=position,
            velocity=[rates[name] for name in self.joints],
        )
        rotations = Rotation.from_rotvec(self.axes * np.asarray(position)[:, None]).as_quat()
        transforms = [_tf(stamp, "odom", "base_link", xyz, quat)]
        transforms.extend(
            _tf(stamp, *link, _quaternion(rotation))
            for link, rotation in zip(self.joints.values(), rotations, strict=True)
        )
        self._publish("/tf", TFMessage(transforms=transforms))
        self._publish("/odom", odom)
        self._publish("/imu/data", imu)
        self._publish("/joint_states", state)

    def camera(self, gray: np.ndarray) -> None:
        """Publish a mono8 image and its matching pinhole calibration."""
        h, w = gray.shape
        if w != self.width or gray.dtype != np.uint8:
            raise ValueError("expected uint8 image at configured width")
        header = Header(stamp=self.stamp, frame_id=self.camera_frame)
        image = Image(header=header, height=h, width=w, encoding="mono8", step=w)
        image.data.frombytes(gray.tobytes())
        f = self.focal
        k = np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1]])
        info = CameraInfo(
            header=header,
            height=h,
            width=w,
            distortion_model="plumb_bob",
            d=[0.0] * 5,
            k=k.ravel(),
            r=np.eye(3).ravel(),
            p=np.column_stack((k, np.zeros(3))).ravel(),
        )
        self._publish("/rover/stereo_left/camera_info", info)
        self._publish("/rover/stereo_left/image_raw", image)

    def lidar(self, xyz: np.ndarray) -> None:
        """Publish an organized XYZ scan preserving NaNs outside the mast window."""
        h, w, channels = xyz.shape
        if channels != 3:
            raise ValueError("expected H x W x 3 points")
        fields = [
            PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
            for i, name in enumerate("xyz")
        ]
        cloud = PointCloud2(
            header=Header(stamp=self.stamp, frame_id=self.lidar_frame),
            height=h,
            width=w,
            fields=fields,
            point_step=12,
            row_step=12 * w,
        )
        cloud.data.frombytes(np.asarray(xyz, dtype="<f4").tobytes())
        self._publish("/rover/os1/points_masked", cloud)


def _stop(process: subprocess.Popen[bytes]) -> None:
    if process.poll() is not None:
        raise RuntimeError(f"ros2 bag record exited early ({process.returncode})")
    process.send_signal(signal.SIGINT)
    try:
        status = process.wait(timeout=30)
    except subprocess.TimeoutExpired as error:
        process.kill()
        process.wait()
        raise RuntimeError("ros2 bag record did not finalize the bag") from error
    if status:
        raise RuntimeError(f"ros2 bag record exited with status {status}")


@contextmanager
def record(path: Path, rover: Rover, width: int, domain: int) -> Generator[Samples, None, None]:
    """Record only the survey topics and verify delivery before committing a route."""
    context = Context()
    context.init(args=[], domain_id=domain)
    try:
        node = Node("lunar_survey", context=context)
        samples = Samples(node, rover, width)
        process = subprocess.Popen(
            [
                "ros2",
                "bag",
                "record",
                "-s",
                "mcap",
                "--storage-preset-profile",
                "zstd_fast",
                "--node-name",
                "lunar_recorder",
                "--disable-keyboard-controls",
                "--qos-profile-overrides-path",
                str(Path(__file__).with_name("recording.yaml")),
                "--use-sim-time",
                "-o",
                str(path),
                "--topics",
                *_TOPICS,
            ],
            env={**os.environ, "ROS_DOMAIN_ID": str(domain)},
            start_new_session=True,
        )
        try:
            deadline = time.monotonic() + 20
            # rosbag2 first subscribes to initialize its ROS clock. Only then
            # does it subscribe a second time to record /clock itself.
            while True:
                subscriptions = Counter(
                    topic
                    for topic in _TOPICS
                    for endpoint in node.get_subscriptions_info_by_topic(topic)
                    if endpoint.node_name == "lunar_recorder"
                )
                missing = [
                    topic
                    for topic in _TOPICS
                    if subscriptions[topic] < (2 if topic == "/clock" else 1)
                    or not samples.publishers[topic].get_subscription_count()
                ]
                if not missing:
                    break
                if process.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f"Recorder failed to subscribe to {missing}")
                if subscriptions["/clock"] == 1 and not subscriptions["/tf"]:
                    samples.publishers["/clock"].publish(Clock(clock=Time(nanosec=1)))
                time.sleep(0.2)
            yield samples
            for topic in samples.publishers:
                samples._wait_for_ack(topic)
            # A DDS acknowledgement precedes the subscriber callback.
            time.sleep(0.05)
        finally:
            _stop(process)
    finally:
        context.try_shutdown()

    meta = yaml.safe_load((path / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    counts = {
        t["topic_metadata"]["name"]: t["message_count"] for t in meta["topics_with_message_count"]
    }
    end_stamp = samples.stamp.sec * 10**9 + samples.stamp.nanosec
    recorded_end = (
        meta["starting_time"]["nanoseconds_since_epoch"] + meta["duration"]["nanoseconds"]
    )
    if recorded_end != end_stamp:
        raise RuntimeError(f"ROS recording ended at {recorded_end} ns, expected {end_stamp} ns")
    if (
        meta["storage_identifier"] != "mcap"
        or counts != dict(samples.counts)
        or counts.keys() != _TOPICS.keys()
    ):
        raise RuntimeError(f"Recorded {counts}, expected {dict(samples.counts)}")
