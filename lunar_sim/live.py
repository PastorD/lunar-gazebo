"""Gazebo Jetty transport adapter. Imported only in live sessions."""

from __future__ import annotations

import json
import os
import subprocess
import time
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

import numpy as np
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
    def __init__(self, scene, photometric=True, record=False):
        self.scene = scene
        self.node = Node()
        self.latest = None
        self.history = deque(maxlen=1500)
        self.images = {}
        self.scan = None
        self.rolling = 0
        self.captures = 0
        self.record = record
        self.publishers = {}
        self.ray = None
        self.failure = None
        self.aperture = scene.rover.aperture()
        self.directions = scan_rays(scene.rover.profile).astype("f")
        if not self.node.subscribe(Pose_V, "/world/lunar/dynamic_pose/info", self.pose):
            raise RuntimeError("Could not subscribe to Gazebo world poses")
        if scene.cfg.sensors:
            self.cloud = self.node.advertise("/promise/os1/points_masked", PointCloudPacked)
            self.node.subscribe(LaserScan, "/promise/os1", self.on_scan)
            for name in scene.cfg.cameras:
                if record:
                    self.node.subscribe(
                        Image, "/promise/" + name, lambda msg, k=name: self.images.update({k: msg})
                    )
                if photometric:
                    self.publishers[name] = (
                        self.node.advertise("/lunar/" + name + "/radiance_factor", Image),
                        self.node.advertise("/lunar/" + name + "/image", Image),
                    )
        self.log = (scene.cfg.out / "motion.csv").open("w", buffering=1)
        self.log.write("time_s,x_m,y_m,z_m,window_updates\n")

    def pose(self, msg):
        poses = {p.name: p for p in msg.pose if p.name in ("promise", "head_pitch_link")}
        if len(poses) == 2:
            base = matrix(poses["promise"])
            head = base @ matrix(poses["head_pitch_link"])
            self.latest = (msg.header, base, head)
            stamp = msg.header.stamp
            self.history.append((stamp.sec + stamp.nsec * 1.0e-9, head))

    def on_scan(self, msg):
        try:
            if (msg.vertical_count, msg.count) != self.aperture.shape:
                raise ValueError("Gazebo scan and OS1 profile shapes differ")
            r = np.asarray(msg.ranges, dtype="f").reshape(self.aperture.shape)
            r[~(self.aperture & np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max))] = (
                np.nan
            )
            xyz = r[..., None] * self.directions
            self.cloud.publish(point_message(xyz, msg.header))
            self.scan = (r, xyz, msg.header.stamp.sec + msg.header.stamp.nsec * 1.0e-9)
        except Exception as exc:
            self.failure = exc

    def request(self, name, message):
        ok, resp = self.node.request("/world/lunar/" + name, message, type(message), Boolean, 20000)
        if not (ok and resp.data):
            raise RuntimeError("Gazebo rejected or timed out on " + name)

    def refresh(self, x, y):
        w = self.scene.window
        if not w.needs_update(x, y):
            return
        # The old window still surrounds the robot. Pause at the boundary, create
        # the new tiles before unloading old ones and resume only on success.
        self.request("control", WorldControl(pause=True))
        added, removed = self.scene.update(x, y)
        batch = EntityFactory_V()
        for model in added:
            root = ET.Element("sdf", version="1.12")
            root.append(model)
            batch.data.add(sdf=ET.tostring(root, encoding="unicode"))
        self.request("create_multiple/blocking", batch)
        for name in removed:
            self.request("remove/blocking", Entity(name=name, type=Entity.MODEL))
        self.rolling += 1
        self.ray = None
        self.request("control", WorldControl(pause=False))
        print(
            f"Rolled to {x:.1f}, {y:.1f} m. Loaded {len(added)}, removed {len(removed)}.",
            flush=True,
        )

    def render(self, header, head, samples):
        if self.ray is None:
            self.ray = RaySensors(self.scene)
        for name, (linear_pub, display_pub) in self.publishers.items():
            frames, _ = self.ray.camera(name, head, disc_samples=samples)
            value = frames[self.scene.cfg.model]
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
            if self.record:
                Bitmap.fromarray(gray).save(self.scene.cfg.out / f"{name}_live.png")
                np.save(self.scene.cfg.out / f"{name}_if.npy", value)
        self.captures += 1

    def save(self):
        out = self.scene.cfg.out
        results = dict(rolls=self.rolling, photometric_pairs=self.captures, images={})
        for name, msg in self.images.copy().items():
            data = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            Bitmap.fromarray(data).save(out / f"{name}_ogre.png")
            results["images"][name] = dict(
                width=msg.width,
                height=msg.height,
                nonzero_pixels=int(np.count_nonzero(data.max(axis=2))),
            )
        if self.scan is not None:
            r, xyz, t = self.scan
            # Jetty LaserScan.world_pose can be parent-relative. Match simulation timestamps.
            time_s, head = min(list(self.history), key=lambda q: abs(q[0] - t))
            np.savez_compressed(
                out / "os1_gazebo.npz",
                ranges_m=r,
                xyz_sensor_m=xyz,
                world_from_lidar=head @ self.scene.rover.sensor_in_head("os1_rev8"),
                stamp=t,
                pose_stamp=time_s,
                world_from_head=head,
            )
            results["pose_time_error_s"] = abs(time_s - t)
            results.update(
                grid=list(r.shape),
                valid=int(np.isfinite(r).sum()),
                median_range_m=float(np.nanmedian(r)),
            )
        (out / "run.json").write_text(json.dumps(results, indent=2) + "\n")
        return results

    def loop(self, process, rate, samples, until, timeout):
        start = time.monotonic()
        last = last_render = -1.0e9
        while process.poll() is None:
            if self.failure:
                raise self.failure
            if (timeout and time.monotonic() - start > timeout) or (
                self.latest is None and time.monotonic() - start > 90
            ):
                raise TimeoutError(
                    "Gazebo live timeout. Check the server log and transport partition"
                )
            if self.latest is None:
                time.sleep(0.02)
                continue
            header, base, head = self.latest
            t = header.stamp.sec + 1.0e-9 * header.stamp.nsec
            if t == last:
                time.sleep(0.005)
                continue
            x, y, z = base[:3, 3]
            if t < last:
                last_render = -1.0e9
            last = t
            self.log.write(f"{t},{x},{y},{z},{self.rolling}\n")
            self.refresh(x, y)
            if self.publishers and (t - last_render >= 1 / rate):
                self.render(header, head, samples)
                last_render = t
            if until and t >= until:
                return
        if process.returncode or (until and last < until):
            raise RuntimeError(f"Gazebo stopped early (exit {process.returncode})")


def launch(scene, world, *, headless, rate, disc_samples, until, timeout, record):
    # Leave ordinary Jetty transport settings untouched. Optional server command
    # supports the standalone Jetty executable alongside the 'gz sim' wrapper.
    env = os.environ.copy()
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
    process = subprocess.Popen([*cmd, "-r", str(world)], env=env)
    bridge = None
    try:
        bridge = Bridge(scene, rate > 0, record)
        bridge.loop(process, rate, disc_samples, until, timeout)
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        if bridge is not None:
            bridge.log.close()
            results = bridge.save()
            print(json.dumps(results))
    if record and scene.cfg.sensors:
        if not all(name in results["images"] for name in scene.cfg.cameras) or not results.get(
            "valid"
        ):
            raise RuntimeError(
                "Missing native Gazebo frames or masked lidar returns. Increase --until"
            )
