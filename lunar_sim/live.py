"""Gazebo Jetty transport adapter. Imported only in live sessions."""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from pathlib import Path
from typing import TYPE_CHECKING, NotRequired, Protocol, TypedDict

import numpy as np

# Supply Ubuntu's binary Jetty bindings after uv-managed project packages.
# Do not shadow the project's pinned NumPy and protobuf with system versions.
if Path("/usr/lib/python3/dist-packages/gz").is_dir():
    sys.path.append("/usr/lib/python3/dist-packages")
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.entity_factory_v_pb2 import EntityFactory_V
from gz.msgs.entity_pb2 import Entity
from gz.msgs.image_pb2 import L_INT8, R_FLOAT32, Image
from gz.msgs.laserscan_pb2 import LaserScan
from gz.msgs.pointcloud_packed_pb2 import PointCloudPacked
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.world_control_pb2 import WorldControl
from gz.transport import Node
from PIL import Image as Bitmap
from scipy.spatial.transform import Rotation

from .render import RaySensors, display, scan_rays

if TYPE_CHECKING:
    from gz.msgs.header_pb2 import Header
    from gz.msgs.pose_pb2 import Pose
    from gz.msgs.world_stats_pb2 import WorldStatistics

    from .timing import DriveWindow
    from .world import Scene


class _ImagePublisher(Protocol):
    def publish(self, msg: Image, /) -> bool:
        """Publish a Gazebo image on the advertised topic."""
        ...


class RunReport(TypedDict):
    """Native sensor metadata and optional lidar statistics saved in run.json."""

    rolls: int
    surface_updates: int
    photometric_pairs: int
    photometric_stamp_s: float | None
    images: dict[str, dict[str, float]]
    lidar_stamp_s: NotRequired[float]
    pose_time_error_s: NotRequired[float]
    grid: NotRequired[list[int]]
    valid: NotRequired[int]
    median_range_m: NotRequired[float]


# A built-in rover reports one mast pose. Custom cameras can have separate moving mounts.
HeadPose = np.ndarray | dict[str, np.ndarray | None]
RockPoses = dict[str, np.ndarray]


def matrix(p: Pose) -> np.ndarray:
    """Convert a Gazebo pose quaternion and translation to a homogeneous transform."""
    t = np.eye(4)
    q = p.orientation
    t[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    t[:3, 3] = [p.position.x, p.position.y, p.position.z]
    return t


def point_message(xyz: np.ndarray, header: Header) -> PointCloudPacked:
    """Pack an organized XYZ scan as little-endian float32 with its original header."""
    rows, cols, _ = xyz.shape
    msg = PointCloudPacked(
        height=rows,
        width=cols,
        point_step=12,
        row_step=cols * 12,
        is_dense=False,
        is_bigendian=False,
        data=xyz.astype("<f4", copy=False).tobytes(),
    )
    msg.header.CopyFrom(header)
    for i, k in enumerate("xyz"):
        msg.field.add(name=k, offset=4 * i, datatype=PointCloudPacked.Field.FLOAT32, count=1)
    return msg


class Bridge:
    """Coordinate Gazebo transport callbacks, rolling terrain and camera rendering."""

    def __init__(
        self,
        scene: Scene,
        photometric: bool = True,
        record: bool = False,
        timing: DriveWindow | None = None,
    ) -> None:
        self.timing = timing
        self.span = timing.span if timing else nullcontext
        self.scene = scene
        self.node = Node()
        self.latest: tuple[Header, np.ndarray, HeadPose, RockPoses] | None = None
        self.history: deque[tuple[float, np.ndarray, np.ndarray, RockPoses]] = deque(maxlen=1500)
        self.images: dict[str, Image] = {}
        self.scan: tuple[np.ndarray, np.ndarray, float, bytes] | None = None
        self.rolling = 0
        self.retired: deque[tuple[float, str]] = deque()
        self.surface_updates = 0
        self.committed_surface = b""
        self.captures = 0
        self.last_photo_s: float | None = None
        self.record = record
        self.publishers: dict[str, tuple[_ImagePublisher, _ImagePublisher]] = {}
        self.ray: RaySensors | None = None
        self.failure: Exception | None = None
        self.sim_time: float | None = None
        self.photometric_names: set[str] = set()
        self.mount_links = {
            camera.mount.link for camera in scene.cameras.values() if camera.mount.link is not None
        }
        if scene.base_mount and scene.base_mount.link is not None:
            self.mount_links.add(scene.base_mount.link)
        if scene.cfg.world_only:
            from gz.msgs.world_stats_pb2 import WorldStatistics

            if not self.node.subscribe(WorldStatistics, "/world/lunar/stats", self.stats):
                raise RuntimeError("Could not subscribe to Gazebo world statistics")
        if scene.tracked_model:
            if not self.node.subscribe(Pose_V, "/world/lunar/dynamic_pose/info", self.pose):
                raise RuntimeError("Could not subscribe to Gazebo world poses")
        if scene.cfg.sensors:
            if scene.rover is not None:
                self.aperture = scene.rover.aperture()
                self.directions = scan_rays(scene.rover.profile).astype("f")
                if photometric:
                    self.ray_cloud = self.node.advertise("/lunar/os1/points", PointCloudPacked)
                self.cloud = self.node.advertise("/rover/os1/points_masked", PointCloudPacked)
                self.node.subscribe(LaserScan, "/rover/os1", self.on_scan)
            for name in scene.cfg.cameras:
                topic = scene.cameras[name].topic if scene.robot else "/rover/" + name
                if topic and (record or timing):
                    self.node.subscribe(Image, topic, lambda msg, k=name: self.on_image(k, msg))
                if photometric:
                    self.publishers[name] = (
                        self.node.advertise("/lunar/" + name + "/radiance_factor", Image),
                        self.node.advertise("/lunar/" + name + "/image", Image),
                    )
        self.log = (scene.cfg.out / "motion.csv").open("w", buffering=1)
        self.log.write("time_s,x_m,y_m,z_m,window_updates\n")

    def on_image(self, name: str, msg: Image) -> None:
        """Count native camera events and retain the latest requested frame."""
        if self.timing and msg.data:
            self.timing.event("native." + name)
        if self.record:
            self.images[name] = msg

    def stats(self, msg: WorldStatistics) -> None:
        """Update simulation time even in worlds without a tracked robot."""
        self.sim_time = msg.sim_time.sec + msg.sim_time.nsec * 1.0e-9

    def pose(self, msg: Pose_V) -> None:
        """Resolve the chassis, camera mounts and loose rocks from one pose batch."""
        arrival = time.perf_counter() if self.timing else 0.0
        scene = self.scene
        poses = {p.name: p for p in msg.pose}
        if scene.tracked_model is None or scene.tracked_model not in poses:
            return
        base = matrix(poses[scene.tracked_model])
        head: HeadPose
        if scene.rover is not None:
            if "head_pitch_link" not in poses:
                return
            head = base @ matrix(poses["head_pitch_link"])
        else:
            links = {k: matrix(poses[k]) for k in self.mount_links if k in poses}
            head = {k: cam.mount.world(base, links) for k, cam in scene.cameras.items()}
            if scene.base_mount:
                base = scene.base_mount.world(base, links)
                if base is None:
                    return
        rocks = {k: matrix(p) for k, p in poses.items() if k.startswith("loose_")}
        self.latest = (msg.header, base, head, rocks)
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nsec * 1.0e-9
        if isinstance(head, np.ndarray):
            self.history.append((t, head, base, rocks))
        if self.timing:
            self.timing.pose(t, arrival, base[:3, 3])

    def on_scan(self, msg: LaserScan) -> None:
        """Measure the time to mask and publish a native lidar scan."""
        with self.span("lidar.mask"):
            self.mask_scan(msg)

    def mask_scan(self, msg: LaserScan) -> None:
        """Filter invalid and obstructed beams and publish the resulting point cloud."""
        try:
            if (msg.vertical_count, msg.count) != self.aperture.shape:
                raise ValueError("Gazebo scan and OS1 profile shapes differ")
            r = np.fromiter(msg.ranges, dtype="f", count=len(msg.ranges)).reshape(
                self.aperture.shape
            )
            r[~(self.aperture & np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max))] = (
                np.nan
            )
            xyz = r[..., None] * self.directions
            self.cloud.publish(point_message(xyz, msg.header))
            stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1.0e-9
            self.scan = (r, xyz, stamp, self.committed_surface)
            if self.timing:
                self.timing.event("native.os1")
        except Exception as exc:
            self.failure = exc

    def request(self, name: str, message: WorldControl | EntityFactory_V | Entity) -> None:
        """Send a blocking world command and require a positive response."""
        ok, resp = self.node.request("/world/lunar/" + name, message, type(message), Boolean, 20000)
        if not (ok and resp.data):
            raise RuntimeError("Gazebo rejected or timed out on " + name)

    def refresh(self, x: float, y: float) -> None:
        """Refresh terrain at the tracked position when tiles or track depths change."""
        if not self.scene.needs_update(x, y):
            return
        with self.span("terrain.refresh"):
            self._refresh(x, y)

    def _refresh(self, x: float, y: float) -> None:
        # Keep the rover supported during the swap. Create incoming tiles
        # before retiring outgoing ones and resume only on success.
        rolling = self.scene.window.needs_update(x, y)
        self.request("control", WorldControl(pause=True))
        with self.span("terrain.build"):
            added, removed = self.scene.update(x, y)
        batch = EntityFactory_V()
        for model in added:
            root = ET.Element("sdf", version="1.12")
            root.append(model)
            batch.data.add(sdf=ET.tostring(root, encoding="unicode"))
        if added:
            self.request("create_multiple/blocking", batch)
        for name in removed:
            self.request("remove/blocking", Entity(name=name, type=Entity.MODEL))
        if rolling:
            self.rolling += 1
            if self.timing:
                self.timing.event("terrain.roll")
        if self.scene.tracks:
            self.committed_surface = self.scene.tracks.raw
            if any(m.attrib["name"].startswith("surface_") for m in added):
                self.surface_updates += 1
                if self.timing:
                    self.timing.event("terrain.surface")
        # The GUI can open an OBJ asynchronously. Give retired, revision-specific
        # mesh files a grace period. Never remove the original support geometry.
        now = time.monotonic()
        for name in removed:
            if name.startswith("surface_"):
                self.retired.append((now, name))
        while self.retired and now - self.retired[0][0] > 15:
            _, name = self.retired.popleft()
            for file in self.scene.cfg.out.glob(f"{name}_regolith*.obj"):
                file.unlink(missing_ok=True)
        if added or removed:
            self.ray = None
        self.request("control", WorldControl(pause=False))
        if rolling:
            print(
                f"Rolled to {x:.1f}, {y:.1f} m. Loaded {len(added)}, removed {len(removed)}.",
                flush=True,
            )

    def render_os1(self, ray: RaySensors, header: Header, head: np.ndarray) -> None:
        """Publish a ray-traced OS1 cloud at the supplied mast pose and simulation time."""
        with self.span("photo.lidar"):
            ranges, xyz = ray.scan(head)
        msg = point_message(xyz, header)
        msg.header.ClearField("data")
        assert self.scene.rover is not None
        msg.header.data.add(key="frame_id", value=[self.scene.rover.profile["frame"]])
        self.ray_cloud.publish(msg)
        if self.timing:
            self.timing.event("photo.os1")
        if self.record:
            np.savez_compressed(
                self.scene.cfg.out / "os1_live.npz",
                ranges_m=ranges,
                xyz_sensor_m=xyz,
                world_from_lidar=ray.pose("os1_rev8", head),
                world_from_head=head,
                stamp=header.stamp.sec + header.stamp.nsec * 1e-9,
            )

    def render(
        self,
        ray: RaySensors,
        header: Header,
        base: np.ndarray,
        head: HeadPose,
        rocks: RockPoses,
        samples: int,
    ) -> None:
        """Publish all photometric sensors using one set of poses and terrain meshes."""
        with self.span("photo.rocks"):
            ray.update_rocks(rocks)
        if isinstance(head, np.ndarray):
            self.render_os1(ray, header, head)
        for name, (linear_pub, display_pub) in self.publishers.items():
            camera = self.scene.cameras.get(name)
            if isinstance(head, dict) and head[name] is None:
                continue
            with self.span("photo.camera." + name):
                if isinstance(head, dict):
                    frames, _ = ray.camera(name, world_pose=head[name], disc_samples=samples)
                else:
                    frames, _ = ray.camera(name, head, base=base, disc_samples=samples)
            value = frames[self.scene.cfg.model]
            with self.span("photo.publish"):
                gray = display(value)
                for pub, im, fmt in [
                    (linear_pub, value.astype("<f4"), R_FLOAT32),
                    (display_pub, gray, L_INT8),
                ]:
                    msg = Image(
                        height=im.shape[0],
                        width=im.shape[1],
                        step=im.strides[0],
                        pixel_format_type=fmt,
                        data=im.tobytes(),
                    )
                    msg.header.stamp.CopyFrom(header.stamp)
                    frame = camera.frame if camera else name + "_optical_frame"
                    msg.header.data.add(key="frame_id", value=[frame])
                    pub.publish(msg)
            if self.timing:
                self.timing.event("photo." + name)
            if self.record:
                Bitmap.fromarray(gray).save(self.scene.cfg.out / f"{name}_live.png")
                np.save(self.scene.cfg.out / f"{name}_if.npy", value)
                self.photometric_names.add(name)
        self.last_photo_s = header.stamp.sec + header.stamp.nsec * 1e-9
        self.captures += 1

    def save(self) -> RunReport:
        """Save native frames, the nearest scan pose and a summary of the live session."""
        out = self.scene.cfg.out
        results = RunReport(
            rolls=self.rolling,
            surface_updates=self.surface_updates,
            photometric_pairs=self.captures,
            photometric_stamp_s=self.last_photo_s,
            images={},
        )
        for name, msg in self.images.copy().items():
            data = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
            if data.shape[2] not in (1, 3, 4):
                raise ValueError(f"Unsupported recording pixel format for {name}")
            nonzero = int(np.count_nonzero(data.max(axis=2)))
            if data.shape[2] == 1:
                data = data[:, :, 0]
            Bitmap.fromarray(data).save(out / f"{name}_ogre.png")
            results["images"][name] = dict(
                width=msg.width,
                height=msg.height,
                stamp_s=msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9,
                nonzero_pixels=nonzero,
            )
        if self.scan is not None and self.history:
            assert self.scene.rover is not None
            r, xyz, t, surface = self.scan
            # Jetty LaserScan.world_pose can be parent-relative. Match simulation timestamps.
            time_s, head, base, rocks = min(list(self.history), key=lambda q: abs(q[0] - t))
            rocks = self.scene.observed_rock_poses(rocks)
            np.savez_compressed(
                out / "os1_gazebo.npz",
                ranges_m=r,
                deformation=np.frombuffer(surface, dtype="u1"),
                xyz_sensor_m=xyz,
                world_from_lidar=head @ self.scene.rover.sensor_in_head("os1_rev8"),
                stamp=t,
                pose_stamp=time_s,
                world_from_head=head,
                world_from_base=base,
                rock_names=np.asarray(list(rocks), dtype=str),
                rock_poses=np.asarray(list(rocks.values())).reshape(-1, 4, 4),
            )
            results["lidar_stamp_s"] = t
            results["pose_time_error_s"] = abs(time_s - t)
            results.update(
                grid=list(r.shape),
                valid=int(np.isfinite(r).sum()),
                median_range_m=float(np.nanmedian(r)),
            )
        (out / "run.json").write_text(json.dumps(results, indent=2) + "\n")
        return results

    def loop(
        self,
        process: subprocess.Popen[bytes],
        pool: ThreadPoolExecutor,
        rate: float,
        samples: int,
        until: float,
        timeout: float,
    ) -> None:
        """Follow live poses, stream terrain and schedule at most one exposure at a time."""
        rendering = None
        start = time.monotonic()
        last = last_render = -1.0e9
        while process.poll() is None:
            if rendering is not None and rendering.done():
                rendering.result()
                rendering = None
            if self.failure:
                raise self.failure
            if (timeout and time.monotonic() - start > timeout) or (
                self.latest is None and self.sim_time is None and time.monotonic() - start > 90
            ):
                raise TimeoutError(
                    "Gazebo live timeout. Check the server log and transport partition"
                )
            if self.timing and self.timing.done:
                self.request("control", WorldControl(pause=True))
                if rendering is not None:
                    rendering.result()
                return
            if self.sim_time is not None and until and self.sim_time >= until:
                if self.scene.tracked_model and self.latest is None:
                    raise RuntimeError(f"No poses received for {self.scene.tracked_model!r}")
                return
            if self.latest is None:
                time.sleep(0.02)
                continue
            header, base, head, rocks = self.latest
            t = header.stamp.sec + 1.0e-9 * header.stamp.nsec
            if t == last:
                time.sleep(0.005)
                continue
            x, y, z = base[:3, 3]
            if t < last:
                last_render = -1.0e9
            last = t
            self.log.write(f"{t},{x},{y},{z},{self.rolling}\n")
            previous = self.ray
            with self.span("terrain.sync"):
                self.scene.sync_rock_poses(rocks)
            self.refresh(x, y)
            if previous is not None and previous is not self.ray:
                pool.submit(previous.close)
            if self.publishers and rendering is None and (t - last_render >= 1 / rate):
                if self.ray is None:
                    with self.span("photo.scene"):
                        self.ray = RaySensors(self.scene, timing=self.timing)
                # Back pressure drops obsolete poses instead of queuing unbounded images.
                rendering = pool.submit(self.render, self.ray, header, base, head, rocks, samples)
                last_render = t
            if until and t >= until:
                # The last exposure can be expensive. Stop motion before draining the worker.
                self.request("control", WorldControl(pause=True))
                if rendering is not None:
                    rendering.result()
                return
        if rendering is not None:
            rendering.result()
        if process.returncode or (until and last < until):
            raise RuntimeError(f"Gazebo stopped early (exit {process.returncode})")


def launch(
    scene: Scene,
    world: Path,
    *,
    headless: bool,
    rate: float,
    disc_samples: int,
    until: float,
    timeout: float,
    record: bool,
    timing: DriveWindow | None = None,
) -> None:
    """Run Jetty and its sensor bridge, then drain the renderer and stop the server."""
    # Leave ordinary Jetty transport settings untouched. Optional server command
    # supports the standalone Jetty executable alongside the 'gz sim' wrapper.
    env = os.environ.copy()
    if timing:
        env["LUNAR_BENCHMARK_DIR"] = str(timing.directory.resolve())
    plugins = [
        *map(Path, filter(None, env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "").split(":"))),
        Path("build/soil").resolve(),
    ]
    needs_plugin = scene.rover is not None or scene.cfg.soil != "rigid" or timing
    if needs_plugin and not any((d / "libLunarSoil.so").is_file() for d in plugins):
        raise FileNotFoundError(
            "Build libLunarSoil.so with CMake or set GZ_SIM_SYSTEM_PLUGIN_PATH."
        )
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = ":".join(str(p) for p in plugins)
    cmd = ["gz", "sim"]
    if headless and env.get("LUNAR_GZ_SERVER"):
        cmd = [env["LUNAR_GZ_SERVER"]]
    if headless:
        cmd.extend(["-s", "--headless-rendering"])
    if "LUNAR_SERVER_ZENOH" in env:
        env["GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE"] = env["LUNAR_SERVER_ZENOH"]
    process = subprocess.Popen([*cmd, "-r", str(world)], env=env, start_new_session=True)
    bridge = None
    results = None
    try:
        bridge = Bridge(scene, rate > 0, record, timing)
        with ThreadPoolExecutor(max_workers=1, thread_name_prefix="lunar-sensors") as pool:
            try:
                bridge.loop(process, pool, rate, disc_samples, until, timeout)
            finally:
                if bridge.ray is not None:
                    pool.submit(bridge.ray.close).result()
    finally:
        if process.poll() is None:
            # The gz sim launcher can own both a GUI and a server child.
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait()
        if bridge is not None:
            bridge.log.close()
            if record or not timing:
                results = bridge.save()
                print(json.dumps(results))
    if not record:
        return
    assert bridge is not None and results is not None
    if scene.robot:
        for name, camera in scene.cameras.items():
            if camera.topic and name not in results["images"]:
                raise RuntimeError(
                    f"No Gazebo image on {camera.topic}. Check the topic and --until"
                )
            if rate and name not in bridge.photometric_names:
                raise RuntimeError(f"Missing photometric camera pose for {name}")
            if not rate and not camera.topic:
                raise RuntimeError(f"Set <topic> on {name} to record native images")
    elif scene.cfg.sensors:
        if not all(name in results["images"] for name in scene.cfg.cameras) or not results.get(
            "valid"
        ):
            raise RuntimeError(
                "Missing native Gazebo frames or masked lidar returns. Increase --until"
            )
