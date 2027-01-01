"""Jetty contact fixture for loose rocks, an embedded boulder and a bare patch."""

import json
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from lunar_sim.terrain import Level, RollingWindow, Terrain
from lunar_sim.world import Config, Scene


class ContactField(Terrain):
    """Replace only the landscape and candidate distribution for this experiment."""

    def __init__(self) -> None:
        super().__init__(
            lambda x, y: np.zeros(np.broadcast(x, y).shape), roughness=0, crater_density=0
        )

    def _background(self, i: int, j: int) -> tuple[tuple[float, float, float, int, None], ...]:
        if i == j == 0:
            return (
                (1.75, 1.0, 0.22, 7, None),  # struck off centre
                (0.70, 1.7, 0.22, 6, None),  # undisturbed control
                (1.75, 2.4, 1.00, 4, None),  # fixed boulder
            )
        return ()


def field(scene: Scene) -> Scene:
    """Replace terrain with the fixed test field and populate the first window."""
    scene.terrain = ContactField()
    scene.window = RollingWindow(scene.terrain, levels=(Level(8, 64, 1),))
    scene.update(0, 0)
    return scene


def drop_world(scene: Scene) -> Path:
    """Guide three wheel-sized cylinders vertically under lunar gravity."""
    root = ET.fromstring(f"""<sdf version="1.12"><world name="drop_{scene.cfg.soil}">
      <gravity>0 0 -1.62</gravity>
      <physics name="physics" type="dart">
        <max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor>
      </physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    </world></sdf>""")
    world = root.find("world")
    assert world is not None
    world.extend(m for k, m in scene.models.items() if k != scene.far_name)
    for name, x, y in (("strike", 1.47, 1.0), ("fixed", 1.75, 2.4), ("bare", 0.70, 0.6)):
        world.append(
            ET.fromstring(f"""
          <model name="{name}"><pose>{x} {y} 1.5 0 0 0</pose>
            <link name="wheel">
              <inertial><mass>18</mass>
                <inertia><ixx>0.4578</ixx><iyy>0.6084</iyy><izz>0.4578</izz></inertia>
              </inertial>
              <collision name="tire">
                <pose>0 0 0 1.570796327 0 0</pose>
                <geometry><cylinder><radius>0.26</radius><length>0.32</length></cylinder></geometry>
                <surface><contact><collide_bitmask>1</collide_bitmask></contact></surface>
              </collision>
            </link>
            <joint name="guide" type="prismatic">
              <parent>world</parent><child>wheel</child><axis><xyz>0 0 1</xyz></axis>
            </joint>
          </model>""")
        )
    path = scene.cfg.out / "drop.sdf"
    ET.indent(root)
    ET.ElementTree(root).write(path)
    return path


def run(out: Path, cache: Path) -> None:
    """Compare probe drops on loose rocks, embedded rock and bare terrain."""
    from lunar_sim.live import Node, Pose_V

    Sample = tuple[float, float, float, float, float, float]
    node = Node()
    for mode in ("rigid", "scm"):
        cfg = Config(out=out / mode, cache=cache, sensors=False, quality="fast", soil=mode)
        scene = field(Scene(cfg))
        path = drop_world(scene)
        rows: list[Sample] = []

        def capture(msg: Pose_V, rows: list[Sample] = rows) -> None:
            """Record the positions of all test bodies from a single pose message."""
            poses = {p.name: p.position for p in msg.pose}
            if {"loose_7", "loose_6", "fixed", "strike", "bare"} <= poses.keys():
                t = msg.header.stamp
                rows.append(
                    (
                        t.sec + 1e-9 * t.nsec,
                        poses["loose_7"].x,
                        poses["loose_6"].z,
                        poses["fixed"].z,
                        poses["strike"].z,
                        poses["bare"].z,
                    )
                )

        topic = f"/world/drop_{mode}/dynamic_pose/info"
        if not node.subscribe(Pose_V, topic, capture):
            raise RuntimeError(f"Cannot subscribe to {topic}")
        try:
            subprocess.run(
                ["gz", "sim", "-s", "-r", "--iterations", "3000", str(path)], timeout=45, check=True
            )
        finally:
            node.unsubscribe(topic)
        assert rows and rows[-1][0] > 2.5, (mode, len(rows), rows[-1:])
        t, x, control, fixed, strike, bare = np.asarray(rows).T
        dx = x - scene.loose_rocks["loose_7"].pose[0, 3]
        dz = control - scene.loose_rocks["loose_6"].pose[2, 3]
        result = dict(
            soil=mode,
            samples=len(rows),
            end_s=t[-1],
            rock_max_dx_m=dx.max(),
            control_max_abs_dz_m=np.max(np.abs(dz)),
            fixed_wheel_min_z_m=fixed.min(),
            strike_wheel_min_z_m=strike.min(),
            bare_wheel_end_z_m=bare[-1],
        )
        print(result, flush=True)
        (out / f"{mode}.json").write_text(json.dumps(result, indent=2) + "\n")
        # No soil plugin here. Only the uncovered rigid probe should stop at one radius.
        assert dx.max() > 0.015 and strike.min() < 0.45, result
        assert np.max(np.abs(dz)) < 0.02 and 0.5 < fixed.min() < 1.2, result
        assert abs(bare[-1] - 0.26) < 0.02 if mode == "rigid" else bare[-1] < 0, result
