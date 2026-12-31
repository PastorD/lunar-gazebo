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
from contextlib import nullcontext
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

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


def matrix(p):
    t = np.eye(4)
    q = p.orientation
    t[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    t[:3, 3] = [p.position.x, p.position.y, p.position.z]
    return t


def point_message(xyz, header):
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
    def __init__(self, scene, photometric=True, record=False, timing=None):
        self.timing = timing
        self.span = timing.span if timing else lambda name: nullcontext()
        self.scene = scene
        self.node = Node()
        self.latest = None
        self.history = deque(maxlen=1500)
        self.images = {}
        self.scan = None
        self.rolling = 0
        self.retired = deque()
        self.surface_updates = 0
        self.committed_surface = b""
        self.captures = 0
        self.last_photo_s = None
        self.record = record
        self.publishers = {}
        self.ray = None
        self.failure = None
        self.aperture = scene.rover.aperture()
        self.directions = scan_rays(scene.rover.profile).astype("f")
        if not self.node.subscribe(Pose_V, "/world/lunar/dynamic_pose/info", self.pose):
            raise RuntimeError("Could not subscribe to Gazebo world poses")
        if scene.cfg.sensors:
            if photometric:
                self.ray_cloud = self.node.advertise("/lunar/os1/points", PointCloudPacked)
            self.cloud = self.node.advertise("/rover/os1/points_masked", PointCloudPacked)
            self.node.subscribe(LaserScan, "/rover/os1", self.on_scan)
            for name in scene.cfg.cameras:
                if record or timing:
                    self.node.subscribe(
                        Image, "/rover/" + name, lambda msg, k=name: self.on_image(k, msg)
                    )
                if photometric:
                    self.publishers[name] = (
                        self.node.advertise("/lunar/" + name + "/radiance_factor", Image),
                        self.node.advertise("/lunar/" + name + "/image", Image),
                    )
        self.log = (scene.cfg.out / "motion.csv").open("w", buffering=1)
        self.log.write("time_s,x_m,y_m,z_m,window_updates\n")

    def on_image(self, name, msg):
        if self.timing and msg.data:
            self.timing.event("native." + name)
        if self.record:
            self.images[name] = msg

    def pose(self, msg):
        if self.timing:
            arrival = time.perf_counter()
        poses = {p.name: p for p in msg.pose if p.name in ("rover", "head_pitch_link")}
        if len(poses) == 2:
            base = matrix(poses["rover"])
            head = base @ matrix(poses["head_pitch_link"])
            rocks = {p.name: matrix(p) for p in msg.pose if p.name.startswith("loose_")}
            self.latest = (msg.header, base, head, rocks)
            stamp = msg.header.stamp
            t = stamp.sec + stamp.nsec * 1.0e-9
            self.history.append((t, head, base, rocks))
            if self.timing:
                self.timing.pose(t, arrival, base[:3, 3])

    def on_scan(self, msg):
        with self.span("lidar.mask"):
            self.mask_scan(msg)

    def mask_scan(self, msg):
        try:
            if (msg.vertical_count, msg.count) != self.aperture.shape:
                raise ValueError("Gazebo scan and OS1 profile shapes differ")
            r = np.asarray(msg.ranges, dtype="f").reshape(self.aperture.shape)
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

    def request(self, name, message):
        ok, resp = self.node.request("/world/lunar/" + name, message, type(message), Boolean, 20000)
        if not (ok and resp.data):
            raise RuntimeError("Gazebo rejected or timed out on " + name)

    def refresh(self, x, y):
        if not self.scene.needs_update(x, y):
            return
        with self.span("terrain.refresh"):
            self._refresh(x, y)

    def _refresh(self, x, y):
        # The old window still surrounds the robot. Pause at the boundary, create
        # the new tiles before unloading old ones and resume only on success.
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
            if any(m.get("name").startswith("surface_") for m in added):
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

    def render(self, ray, header, head, rocks, samples):
        # Use the same frozen scene and pose for the photometry and geometric lidar.
        # This worker holds its own reference to the old meshes if the rover rolls.
        with self.span("photo.rocks"):
            ray.update_rocks(rocks)
        with self.span("photo.lidar"):
            ranges, xyz = ray.scan(head)
        msg = point_message(xyz, header)
        msg.header.ClearField("data")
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
        for name, (linear_pub, display_pub) in self.publishers.items():
            with self.span("photo.camera." + name):
                frames, _ = ray.camera(name, head, disc_samples=samples)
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
                    msg.header.data.add(key="frame_id", value=[name + "_optical_frame"])
                    pub.publish(msg)
            if self.timing:
                self.timing.event("photo." + name)
            if self.record:
                Bitmap.fromarray(gray).save(self.scene.cfg.out / f"{name}_live.png")
                np.save(self.scene.cfg.out / f"{name}_if.npy", value)
        self.last_photo_s = header.stamp.sec + header.stamp.nsec * 1e-9
        self.captures += 1

    def save(self):
        out = self.scene.cfg.out
        results = dict(
            rolls=self.rolling,
            surface_updates=self.surface_updates,
            photometric_pairs=self.captures,
            photometric_stamp_s=self.last_photo_s,
            images={},
        )
        for name, msg in self.images.copy().items():
            data = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            Bitmap.fromarray(data).save(out / f"{name}_ogre.png")
            results["images"][name] = dict(
                width=msg.width,
                height=msg.height,
                stamp_s=msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9,
                nonzero_pixels=int(np.count_nonzero(data.max(axis=2))),
            )
        if self.scan is not None and self.history:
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

    def loop(self, process, pool, rate, samples, until, timeout):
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
                self.latest is None and time.monotonic() - start > 90
            ):
                raise TimeoutError(
                    "Gazebo live timeout. Check the server log and transport partition"
                )
            if self.timing and self.timing.done:
                self.request("control", WorldControl(pause=True))
                if rendering is not None:
                    rendering.result()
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
                rendering = pool.submit(self.render, self.ray, header, head, rocks, samples)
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


def launch(scene, world, *, headless, rate, disc_samples, until, timeout, record, timing=None):
    # Leave ordinary Jetty transport settings untouched. Optional server command
    # supports the standalone Jetty executable alongside the 'gz sim' wrapper.
    env = os.environ.copy()
    if timing:
        env["LUNAR_BENCHMARK_DIR"] = str(timing.directory.resolve())
    plugins = [
        Path("build/soil").resolve(),
        *map(Path, filter(None, env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "").split(":"))),
    ]
    if not any((d / "libLunarSoil.so").is_file() for d in plugins):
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
    if record and scene.cfg.sensors:
        if not all(name in results["images"] for name in scene.cfg.cameras) or not results.get(
            "valid"
        ):
            raise RuntimeError(
                "Missing native Gazebo frames or masked lidar returns. Increase --until"
            )
