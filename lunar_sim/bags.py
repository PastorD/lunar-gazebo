"""Write indexed rosbag2 MCAP files from timestamped rover and ray-cast samples."""

from functools import lru_cache

import numpy as np
from rosbags.interfaces import (
    Qos,
    QosDurability,
    QosHistory,
    QosLiveliness,
    QosReliability,
    QosTime,
)
from rosbags.rosbag2 import CompressionFormat, CompressionMode, StoragePlugin, Writer
from rosbags.typesys import Stores, get_typestore
from rosbags.typesys.stores.ros2_jazzy import builtin_interfaces__msg__Time as Time
from rosbags.typesys.stores.ros2_jazzy import geometry_msgs__msg__Point as Point
from rosbags.typesys.stores.ros2_jazzy import geometry_msgs__msg__Pose as Pose
from rosbags.typesys.stores.ros2_jazzy import (
    geometry_msgs__msg__PoseWithCovariance as PoseWithCovariance,
)
from rosbags.typesys.stores.ros2_jazzy import (
    geometry_msgs__msg__Quaternion as Quaternion,
)
from rosbags.typesys.stores.ros2_jazzy import geometry_msgs__msg__Transform as Transform
from rosbags.typesys.stores.ros2_jazzy import (
    geometry_msgs__msg__TransformStamped as TransformStamped,
)
from rosbags.typesys.stores.ros2_jazzy import geometry_msgs__msg__Twist as Twist
from rosbags.typesys.stores.ros2_jazzy import (
    geometry_msgs__msg__TwistWithCovariance as TwistWithCovariance,
)
from rosbags.typesys.stores.ros2_jazzy import geometry_msgs__msg__Vector3 as Vector3
from rosbags.typesys.stores.ros2_jazzy import nav_msgs__msg__Odometry as Odometry
from rosbags.typesys.stores.ros2_jazzy import rosgraph_msgs__msg__Clock as Clock
from rosbags.typesys.stores.ros2_jazzy import sensor_msgs__msg__CameraInfo as CameraInfo
from rosbags.typesys.stores.ros2_jazzy import sensor_msgs__msg__Image as Image
from rosbags.typesys.stores.ros2_jazzy import sensor_msgs__msg__Imu as Imu
from rosbags.typesys.stores.ros2_jazzy import sensor_msgs__msg__JointState as JointState
from rosbags.typesys.stores.ros2_jazzy import (
    sensor_msgs__msg__PointCloud2 as PointCloud2,
)
from rosbags.typesys.stores.ros2_jazzy import sensor_msgs__msg__PointField as PointField
from rosbags.typesys.stores.ros2_jazzy import (
    sensor_msgs__msg__RegionOfInterest as RegionOfInterest,
)
from rosbags.typesys.stores.ros2_jazzy import std_msgs__msg__Header as Header
from rosbags.typesys.stores.ros2_jazzy import tf2_msgs__msg__TFMessage as TFMessage
from scipy.spatial.transform import Rotation

# Late-joining TF consumers request transient local durability on /tf_static.
_STATIC_QOS = Qos(
    QosHistory.KEEP_LAST,
    1,
    QosReliability.RELIABLE,
    QosDurability.TRANSIENT_LOCAL,
    QosTime(0, 0),
    QosTime(0, 0),
    QosLiveliness.AUTOMATIC,
    QosTime(0, 0),
    False,
)
_XYZ = [PointField(name, i * 4, PointField.FLOAT32, 1) for i, name in enumerate("xyz")]


@lru_cache(maxsize=1)
def _types():
    return get_typestore(Stores.ROS2_JAZZY)


def _time(t):
    if t < 0:
        raise ValueError("simulation time must be nonnegative")
    return Time(*divmod(round(float(t) * 1_000_000_000), 1_000_000_000))


def _tf(stamp, parent, child, xyz, quat):
    return TransformStamped(Header(stamp, parent), child, Transform(Vector3(*xyz), quat))


class Bag:
    """One new directory per trajectory. Timestamps use elapsed simulation seconds."""

    def __init__(self, path, rover, width):
        self.writer = Writer(path, version=9, storage_plugin=StoragePlugin.MCAP)
        # Native chunk compression preserves the MCAP indexes for seeking.
        self.writer.set_compression(CompressionMode.STORAGE, CompressionFormat.ZSTD)
        self.connections = {}
        self.lidar_frame = rover.profile["frame"]
        camera = rover.sensors["stereo_left"]
        self.camera_frame = camera.findtext("frame_id")
        self.width = width
        self.focal = width / (2 * np.tan(float(camera.findtext("camera/horizontal_fov")) / 2))
        self.static = [
            _tf(_time(0), "map", "odom", (0, 0, 0), Quaternion(0, 0, 0, 1)),
            _tf(_time(0), "base_link", "imu_link", (0, 0, 0), Quaternion(0, 0, 0, 1)),
        ]
        self.joints = {}
        axes = []
        # The generated rover uses translating joint origins, with a fixed
        # orientation only for the sensor mounts (including ROS optical axes).
        for joint in rover.description.findall("joint"):
            parent = joint.find("parent").get("link")
            child = joint.find("child").get("link")
            origin = joint.find("origin")
            xyz = np.fromstring(origin.get("xyz"), sep=" ")
            if joint.get("type") == "fixed":
                rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
                quat = Quaternion(*Rotation.from_euler("xyz", rpy).as_quat())
                self.static.append(_tf(_time(0), parent, child, xyz, quat))
            else:
                axes.append(np.fromstring(joint.find("axis").get("xyz"), sep=" "))
                self.joints[joint.get("name")] = (parent, child, xyz)
        self.axes = np.asarray(axes)

    def __enter__(self):
        self.writer.open()
        try:
            self._write("/tf_static", _time(0), TFMessage(self.static))
        except BaseException:
            self.writer.abort()
            raise
        return self

    def __exit__(self, *exc):
        return self.writer.__exit__(*exc)

    def _write(self, topic, stamp, msg):
        store = _types()
        if topic not in self.connections:
            self.connections[topic] = self.writer.add_connection(
                topic,
                msg.__msgtype__,
                typestore=store,
                offered_qos_profiles=[_STATIC_QOS] if topic == "/tf_static" else [],
            )
        data = store.serialize_cdr(msg, msg.__msgtype__)
        self.writer.write(self.connections[topic], stamp.sec * 1_000_000_000 + stamp.nanosec, data)

    def motion(self, t, pose, velocity, angular, acceleration, joints, rates):
        """pose is odom_from_base. Twist and IMU specific force are in base axes."""
        stamp = _time(t)
        xyz = pose[:3, 3]
        quat = Quaternion(*Rotation.from_matrix(pose[:3, :3]).as_quat())
        twist = Twist(Vector3(*velocity), Vector3(*angular))
        odom = Odometry(
            Header(stamp, "odom"),
            "base_link",
            PoseWithCovariance(Pose(Point(*xyz), quat), np.zeros(36)),
            TwistWithCovariance(twist, np.zeros(36)),
        )
        imu = Imu(
            Header(stamp, "imu_link"),
            quat,
            np.zeros(9),
            twist.angular,
            np.zeros(9),
            Vector3(*acceleration),
            np.zeros(9),
        )
        position = np.array([joints[name] for name in self.joints], dtype=float)
        speed = np.array([rates[name] for name in self.joints], dtype=float)
        state = JointState(Header(stamp, ""), list(self.joints), position, speed, np.empty(0))
        rotations = Rotation.from_rotvec(self.axes * position[:, None]).as_quat()
        transforms = [_tf(stamp, "odom", "base_link", xyz, quat)]
        transforms.extend(
            _tf(stamp, *link, Quaternion(*rotation))
            for link, rotation in zip(self.joints.values(), rotations, strict=True)
        )
        self._write("/clock", stamp, Clock(stamp))
        self._write("/tf", stamp, TFMessage(transforms))
        self._write("/odom", stamp, odom)
        self._write("/imu/data", stamp, imu)
        self._write("/joint_states", stamp, state)

    def camera(self, t, gray):
        """Record rectilinear mono8 and the matching pinhole calibration."""
        h, w = gray.shape
        if w != self.width or gray.dtype != np.uint8:
            raise ValueError("expected uint8 image at configured width")
        stamp = _time(t)
        header = Header(stamp, self.camera_frame)
        image = Image(header, h, w, "mono8", 0, w, gray.ravel())
        # render.camera_rays samples pixel centres at x + 0.5 and y + 0.5.
        f = self.focal
        k = np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1]])
        info = CameraInfo(
            header,
            h,
            w,
            "plumb_bob",
            np.zeros(5),
            k.ravel(),
            np.eye(3).ravel(),
            np.column_stack((k, np.zeros(3))).ravel(),
            0,
            0,
            RegionOfInterest(0, 0, 0, 0, False),
        )
        self._write("/rover/stereo_left/camera_info", stamp, info)
        self._write("/rover/stereo_left/image_raw", stamp, image)

    def lidar(self, t, xyz):
        """Preserve beam order and NaNs outside the mast window in an organized cloud."""
        h, w, channels = xyz.shape
        if channels != 3:
            raise ValueError("expected H x W x 3 points")
        stamp = _time(t)
        data = np.ascontiguousarray(xyz, dtype="<f4").view(np.uint8).ravel()
        msg = PointCloud2(
            Header(stamp, self.lidar_frame), h, w, _XYZ, False, 12, 12 * w, data, False
        )
        self._write("/rover/os1/points_masked", stamp, msg)
