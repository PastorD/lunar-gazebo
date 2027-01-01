# Using Lunar Gazebo with ROS 2

## Launch your own robot

The ROS 2 package installs the simulator, Jetty plugins, launch files, bridge map, examples and trajectory configuration into one workspace. Choose the [Docker image](../README.md#run-with-docker) for a headless run or build a native overlay for a local desktop. This is a source release for colcon. It has no ROS build farm Debian package.

### Build a native overlay

Install [uv](https://docs.astral.sh/uv/getting-started/installation/) and ROS 2 from the ROS apt repository. On Ubuntu 26.04 with ROS 2 Lyrical, use the matching Jetty vendor packages.

```bash
source /opt/ros/lyrical/setup.bash
sudo apt update
sudo apt install ros-lyrical-gz-sim-vendor ros-lyrical-ros-gz-bridge ros-lyrical-ros-gz-sim
```

On Ubuntu 24.04 with ROS 2 Jazzy, enable the [Gazebo Jetty apt repository](https://gazebosim.org/docs/jetty/install_ubuntu/) and use standalone Jetty. Avoid sourcing a Harmonic workspace in this shell.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install gz-jetty
```

Then run the same steps on either host. Use the system Python so the ROS and Gazebo extension modules match.

```bash
sudo apt install build-essential cmake git python3-dev python3-setuptools \
  libegl1 libegl-mesa0 libgl1-mesa-dri python3-colcon-common-extensions \
  ros-$ROS_DISTRO-{ament-cmake,ament-cmake-python,ros2launch,ros2run,ros2pkg,ros2topic,xacro,std-msgs,rclpy} \
  ros-$ROS_DISTRO-{ros2bag,rosbag2-storage-mcap,geometry-msgs,sensor-msgs,nav-msgs,tf2-msgs,rosgraph-msgs}
mkdir -p "$HOME/lunar_ws/src"
cd "$HOME/lunar_ws"
git clone https://github.com/PastorD/lunar-gazebo.git src/lunar_gazebo
colcon build --packages-select lunar_gazebo --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DLUNAR_BUILD_ROS=ON -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

The build uses uv to install hash-checked wheels from `uv.lock` into a private directory under the install prefix. The executables add that directory to their own Python search path. Other ROS nodes keep their original dependencies. An administrator providing all runtime dependencies from `pyproject.toml` can set `-DLUNAR_VENDOR_PYTHON=OFF` at configure time. Use a normal copy install to run independently of the source and build directories. A developer build with `--symlink-install` still needs those directories.

### Collect a ROS 2 trajectory

Run this short survey in a free ROS domain from the sourced overlay. The command starts the publishers and the standard recorder. A running Gazebo instance and a sensor bridge are unnecessary for this kinematic survey.

```bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run lunar_gazebo lunar-collect --area-m -20 -20 20 20 \
  --min-distance-m 8 --max-distance-m 8 --count 1 --out output/survey
ros2 bag info output/survey/route_001/bag
ros2 bag play output/survey/route_001/bag
```

The recorder subscribes to `/clock`, `/tf`, `/tf_static`, `/odom`, `/imu/data`, `/joint_states`, `/rover/stereo_left/image_raw`, `/rover/stereo_left/camera_info` and `/rover/os1/points_masked`. Each route gets a fresh simulation clock. Keep other publishers off these topics in the chosen domains. See [campaign settings and recovery](../README.md#collect-random-trajectories-and-ros-2-bags).

### Run from any directory

In each new terminal, source `~/lunar_ws/install/setup.bash`. The Docker entrypoint sources its overlay automatically. Find the installed resources and launch Scout with the GUI.

```bash
share="$(ros2 pkg prefix --share lunar_gazebo)"
ros2 run lunar_gazebo lunar --version
ros2 run lunar_gazebo lunar-collect --help
ros2 launch lunar_gazebo simulation.launch.py --show-args
ros2 launch lunar_gazebo simulation.launch.py robot:="$share/examples/scout.urdf" \
    quality:=fast site:=mouton soil:=scm photometry:=hapke local_hour:=14
```

To use your own file, change `robot` to an absolute path and start with `soil:=rigid`. Source any workspace providing your meshes or controllers. The simulator expands Xacro and includes the resulting robot directly in the generated world. A second spawner would duplicate it. Launch your usual controller manager, state publisher and ROS bridges as appropriate for your description. A plain visual model has no drivetrain.

The supplied Xacro adds an optional IMU to the [four-wheel Scout](https://github.com/PastorD/lunar-gazebo/tree/main/examples). From the same sourced shell, try a short run that captures its camera. Set `share="$(ros2 pkg prefix --share lunar_gazebo)"` again in a new shell.

```bash
ros2 launch lunar_gazebo simulation.launch.py \
    robot:="$share/examples/scout.urdf.xacro" xacro_args:="use_imu=true" \
    robot_config:="$share/examples/scout.yaml" soil:=bekker-wong \
    quality:=fast headless:=true record:=true until:=5 out:="$HOME/scout-test"
```

Launch passes space-separated `key=value` arguments to Xacro. The standalone CLI takes one `--xacro-arg key:=value` per argument. Use a fresh output directory for each run. ROS launch defaults to a unique directory under `$ROS_HOME/lunar_gazebo` or `~/.ros/lunar_gazebo`. Headless native cameras need EGL. Use `physics_only:=true` for motion alone.

### Verify the installation

Run the probe from a sourced terminal outside the checkout. The first command works offline. The second runs the empty world and the Scout Xacro, checks load on all four wheels and inspects native and photometric camera frames. It needs EGL and either cached elevation grids or access to NASA. Use a fresh output directory.

```bash
probe="$HOME/lunar_ws/src/lunar_gazebo/tools/check_install.py"
cd /tmp
/usr/bin/python3 "$probe"
/usr/bin/python3 "$probe" --cache "$HOME/.cache/lunar-gazebo" --out "$(mktemp -d)"
```

CI builds the Jazzy overlay from the source archive, removes the source and build paths, and repeats these checks without uv on the executable path. Both Docker builds run the same probe as unprivileged users. Only images that pass are staged for release.

## Robot description and wheel contact

| Setting | Behavior |
|---|---|
| `robot` | URDF or Xacro. Empty selects the reference rover. Relative mesh and texture paths resolve from the input file's directory. `package://` uses sourced ament prefixes or a local package manifest. |
| `spawn_height` | Root height above the center of the spawn pad in metres. The automatic estimate uses the lowest box, cylinder or sphere at zero joint angles plus 1 cm. Specify it for collision meshes and unusual rest poses. |
| `yaw`, `clear_radius` | Degrees counterclockwise from east and level pad radius in metres. Size the pad for the whole vehicle. |
| `soil:=rigid` | Default Gazebo contact for any robot, including legs and skids. No wheel map needed. |
| `soil:=bekker-wong` or `soil:=scm` | Apply lunar wheel forces to selected links. SCM also updates permanent ruts. Wheels retain contact with rocks. Other links keep rigid ground support. |
| `robot_config` | Optional YAML to specify the tracked link and override wheel detection. Use link names after Xacro expansion. |

For a centered cylinder on a rotating horizontal axle, the loader reads the radius, length and joint axis. Check the generated `robot.urdf` and `forces.csv` before using the results. List wheels explicitly when other rotating cylinders are present. A mesh wheel needs a radius and width. Its link origin must be at the wheel center. Axes are expressed in the wheel link frame. For example, Scout can use the following mapping.

```yaml
robot:
  base_link: chassis
terramechanics:
  wheel_defaults:
    radius: 0.21
    width: 0.14
    axis: [0, 1, 0]
  wheels: [wheel_fl, wheel_fr, wheel_rl, wheel_rr]
```

A list entry can also be a mapping such as `{link: wheel_rr, width: 0.15}`. The command-line soil selection controls the simulation. The simulator writes a copy of the robot description with wheel contact masks and the soil plugin. Keep the source free of preconfigured LunarSoil plugins. Supply your own controller for custom robots. The `--speed` and `--pitch` flags control only the reference rover.

## Cameras, lidar and commands

The native Gazebo sensors keep their own topics. The simulator also discovers `<sensor type="camera">` under `<gazebo reference="link">`. Each photometric view uses the camera's resolution, horizontal field of view and link-relative pose with Gazebo's positive X forward. The ideal pinhole model omits distortion and robot self-occlusion. Use unique sensor names and explicit image topics for recording. Camera names are sanitized for output files. Set `photo_hz:=0` for native sensors alone.

| Scout topic | Data |
|---|---|
| `/scout/cmd_vel` | Differential-drive velocity command |
| `/scout/front/image` | Native RGB camera |
| `/lunar/bow_camera/image` | Photometric display image |
| `/lunar/bow_camera/radiance_factor` | Linear I/F |
| `/scout/imu` | IMU with the Xacro option enabled |

The OS1 aperture correction and terrain lidar recast are specific to the reference rover. Use the native lidar topic for other robots. The `record` option saves the latest camera samples. Use `ros2 bag record` for full streams after bridging.

With a Jetty-compatible `ros_gz_bridge`, bridge Scout's velocity and image topics in a separate terminal. The Jazzy scalar relay below is specific to the six-wheel rover.

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/scout/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
  '/scout/front/image@sensor_msgs/msg/Image[gz.msgs.Image' \
  '/lunar/bow_camera/image@sensor_msgs/msg/Image[gz.msgs.Image'
```

In a third terminal, drive for five seconds and send an explicit stop.

```bash
ros2 topic pub -r 10 --times 50 /scout/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.4}, angular: {z: 0.08}}'
ros2 topic pub --once /scout/cmd_vel geometry_msgs/msg/Twist '{}'
```

## Spawn from an existing launch stack

```bash
ros2 launch lunar_gazebo world.launch.py site:=mouton follow:=scout
```

Wait for `/world/lunar/create` and spawn the robot into world `lunar` with your own launch stack. For example, with matching `ros_gz_sim` and the Scout path configured in a second terminal, run

```bash
ros2 run ros_gz_sim create -world lunar -name scout -file "$share/examples/scout.urdf" -z 0.35
```

Set `follow` to the exact Gazebo model name for rolling terrain and nearby moving rocks. With no target, the window stays fixed and simulates every loose stone in it, which costs more physics time. External spawning supplies rigid contact and native sensors. Use `simulation.launch.py` for advanced soil and photometric cameras, which require the robot description at world generation time.

## Six-wheel reference rover

The rover exposes seven scalar controls. One command drives all six wheels, four position targets steer the corners and two move the instrument head. Each ROS command uses `std_msgs/msg/Float64` and maps to `gz.msgs.Double` on a Gazebo Transport topic with the same name.

| Environment | Use | Functions |
|---|---|---|
| Ubuntu 24.04 Noble with ROS 2 Jazzy and standalone Gazebo Jetty | [Python command relay](../ros2/commands.py) | Drive, steering and head commands. A watchdog stops stale wheel commands. |
| ROS 2 Lyrical with Jetty-compatible `ros_gz_bridge` | [YAML configuration](../ros2/bridge.yaml) | All commands plus simulation clock, camera streams and point clouds. Explicit stop required. |

The [official Gazebo compatibility table](https://gazebosim.org/docs/jetty/ros_installation/) pairs Jazzy with Harmonic and Lyrical with Jetty. The lightweight relay uses the native Jetty Python bindings directly on Noble. Run only one command bridge at a time to avoid competing targets.

### Rover lighting

After building and sourcing the overlay from this checkout, start a [lunar midnight run](validation.md#front-cameras-at-lunar-midnight) with the reference rover.

```bash
ros2 launch lunar_gazebo simulation.launch.py site:=mouton seed:=43 yaw:=68 \
  quality:=fast local_hour:=0 season:=90 camera_mount:=chassis cameras:=stereo \
  headlights:=true headlight_intensity:=15 headless:=true record:=true \
  until:=2 out:="$PWD/output/night"
```

`headlights` is a startup switch, off by default. Omit `until` for a continuous drive and set `headless:=false` for the GUI. Select `cameras:=all` to include the closer looking dash pair. The left native and Hapke preview images are saved as `stereo_left_ogre.png` and `stereo_left_live.png`.

For **your own URDF or Xacro**, attach each Gazebo spotlight to the actual chassis link. This example uses a forward-left-up `base_link`. Set the position in metres just in front of the housing. Duplicate it with a unique name and negative Y for the right side.

```xml
<gazebo reference="base_link">
  <light name="headlight_left" type="spot">
    <pose>0.90 0.46 0.33 0 0 0</pose>
    <direction>0.961262 0 -0.275637</direction>
    <cast_shadows>true</cast_shadows>
    <diffuse>1 1 1 1</diffuse>
    <specular>1 1 1 1</specular>
    <intensity>15</intensity>
    <attenuation>
      <range>24</range><constant>1</constant>
      <linear>0.09</linear><quadratic>0.64</quadratic>
    </attenuation>
    <spot>
      <inner_angle>0.488692</inner_angle><outer_angle>1.326450</outer_angle>
      <falloff>1.5</falloff>
    </spot>
  </light>
</gazebo>
```

Check the result with `gz sdf -p rover.urdf`. The two lights should appear under the chassis link. Custom URDF lights illuminate native Gazebo cameras and the viewport. The separate photometry pass currently models only the [reference rover lights](photometry.md#rover-spotlights). Leave the reference rover options at their defaults when using `robot:=...`.

## 1. Start the simulation

Open three terminals and source the [installed ROS workspace](#build-a-native-overlay) in each. Keep the simulator and bridge on the same Gazebo partition, and the bridge and ROS clients on the same ROS domain. Leave `GZ_PARTITION` and `ROS_DOMAIN_ID` unset for a single local installation with default networking.

**Terminal A** starts the rover at rest. Run Gazebo from a shell with the Jetty environment.

```bash
ros2 run lunar_gazebo lunar run --site mouton --quality fast --soil scm \
  --cameras stereo --width 640 --photo-hz 1 --speed 0 --out output/ros-drive
```

Append `--headless` to run the EGL server without a window. For a drive-only test on a machine without rendering, append `--headless --physics-only`. That mode skips both cameras and lidar. Wait for the simulator to load the terrain and create the rover before publishing commands.

## 2. Choose one bridge

### Jazzy on Noble

In **terminal B**, use an installation of ROS 2 Jazzy with `rclpy`, `std_msgs` and the ROS 2 CLI. Jetty supplies `python3-gz-transport15` and `python3-gz-msgs12`. Use the system interpreter selected at build time.

```bash
ros2 run lunar_gazebo commands
```

The relay reads the seven `ROS_TO_GZ` entries from the shared YAML and ignores nonfinite values. It subscribes at depth one. Publish driving commands continuously above 2 Hz. The examples use 10 Hz. After 0.75 seconds without a wheel command, a timer checked every 0.1 seconds issues zero speed. The timeout uses wall time, so it can also expire during a simulation pause. The relay sends another stop on orderly shutdown. Steering and head positions hold their last targets.

The Jazzy relay forwards commands only. Monitor the simulation through the GUI, `output/ros-drive/motion.csv` or `gz topic`. Keep ROS clients on wall time unless another bridge provides simulation time.

### Lyrical with ros_gz_bridge

Use **terminal B** in a Lyrical installation with the matching Jetty bridge. If needed, install `ros-lyrical-ros-gz-bridge` from your configured ROS packages. The bridge can run separately from the simulator as long as both Gazebo nodes can discover each other.

```bash
share="$(ros2 pkg prefix --share lunar_gazebo)"
ros2 run ros_gz_bridge parameter_bridge \
  --ros-args -p config_file:="$share/ros2/bridge.yaml"
```

The [standard parameter bridge](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge) forwards the seven commands and the sensor outputs below. **It has no wheel watchdog.** Terminating `ros2 topic pub` can leave the last velocity active. Send zero before disconnecting.

## 3. Issue commands

In **terminal C**, source the same ROS installation as terminal B. For Jazzy, run the following. Substitute `lyrical` for `jazzy` when using the standard bridge.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic info /rover/wheel_speed
ros2 topic list | grep '^/rover/'
```

Check for a subscription on the wheel topic. The following commands drive forward at a nominal rim speed of 0.26 m/s for 30 messages at 10 Hz and then issue an explicit stop.

```bash
ros2 topic pub --rate 10 --times 30 /rover/wheel_speed std_msgs/msg/Float64 '{data: 1.0}'
ros2 topic pub --once /rover/wheel_speed std_msgs/msg/Float64 '{data: 0.0}'
```

The requested wheel velocity is in **rad/s**. Multiply by 0.26 m for the ideal rim speed. The simulator's `--speed` startup argument takes **m/s**. Slip, steering and the ratio of simulation time to wall time affect measured displacement. Use a negative wheel target to reverse. Omit `--times 30` for continuous driving, then interrupt the publisher and send zero.

### Look down and pan left

By default the mast moves the OS1 alone. Set `camera_mount:=mast` to pan and tilt the cameras with it. Headlights stay on the chassis in both cases. Positive pitch points down around +Y. Positive yaw rotates left around +Z. Position targets are in radians. A pitch of 0.20 rad adds about 11.5° of downward tilt to the lidar's fixed 22.5° mount in the forward direction.

```bash
ros2 topic pub --once /rover/head_pitch_joint/position std_msgs/msg/Float64 '{data: 0.20}'
ros2 topic pub --once /rover/mast_yaw_joint/position std_msgs/msg/Float64 '{data: 0.35}'
```

### Crab-steering test

Set all four steerable wheels to 0.15 rad, about 8.6° left. Wait for the joints to settle before starting the drive. The two middle wheels are fixed, so expect lateral scrub. This experiment cannot produce ideal sideways translation. The shared speed command also limits independent wheel-speed compensation in turns.

```bash
for corner in front_left front_right rear_left rear_right; do
  ros2 topic pub --once "/rover/${corner}_steer_joint/position" \
    std_msgs/msg/Float64 '{data: 0.15}'
done
ros2 topic pub --rate 10 --times 30 /rover/wheel_speed std_msgs/msg/Float64 '{data: 0.6}'
ros2 topic pub --once /rover/wheel_speed std_msgs/msg/Float64 '{data: 0.0}'
```

To return to straight steering and a centered mast, keep the wheels stopped and send zero to all six position targets.

```bash
for joint in front_left_steer front_right_steer rear_left_steer rear_right_steer mast_yaw head_pitch; do
  ros2 topic pub --once "/rover/${joint}_joint/position" \
    std_msgs/msg/Float64 '{data: 0.0}'
done
```

The [generated URDF](../lunar_sim/rover.py) limits each steering angle to ±π/2, mast yaw to ±π and head pitch to ±0.65 rad. The simulator does not convert `/cmd_vel` into wheel targets. A path follower must supply its own steering and speed mapping.

## 4. Inspect the bridged sensors

These commands require the Lyrical bridge and a sensor-enabled simulation. Replace `stereo_left` with `stereo_right`, `dashcam_left` or `dashcam_right` for other selected cameras. Add `--cameras all` in terminal A to activate the dash cameras.

| ROS output | Type | Interpretation |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo simulation time, one-way from Gazebo |
| `/rover/stereo_left` | `sensor_msgs/msg/Image` | Native RGB camera with the complete Gazebo scene |
| `/rover/stereo_left/camera_info` | `sensor_msgs/msg/CameraInfo` | Native pinhole calibration |
| `/lunar/stereo_left/image` | `sensor_msgs/msg/Image` | Grayscale display of the selected lunar photometry |
| `/rover/os1/points_masked` | `sensor_msgs/msg/PointCloud2` | GPU lidar with the head opening and range mask applied |
| `/lunar/os1/points` | `sensor_msgs/msg/PointCloud2` | Terrain ray intersections at the photometric camera timestamp |

```bash
ros2 topic echo --once /clock
ros2 topic echo --once /rover/stereo_left/camera_info
ros2 topic echo --once /rover/os1/points_masked --field header
ros2 topic hz /lunar/stereo_left/image
```

The native cameras and lidar target 10 Hz in simulation time. The photometric cameras and their corresponding geometric cloud use `--photo-hz`. A value of zero disables the extra streams. The bridge exports 8-bit photometric previews. Use Gazebo Transport `/lunar/stereo_left/radiance_factor` or the `--record` float arrays for quantitative [photometry](photometry.md).

Only one simulator should publish the active clock. If Gazebo detects another clock publisher at startup, it can expose only `/world/lunar/clock`. Check with `gz topic -l | grep clock`. In that case select `/world/lunar/clock` as the **Gazebo** topic in the clock entry of a copy of `bridge.yaml`. Keep the ROS topic `/clock`, preserve `GZ_TO_ROS` and restart the bridge with the adjusted file. Enable `use_sim_time` on consumer nodes only after the ROS clock advances.

The rover URDF contains fixed optical and lidar frames. Viewing a cloud directly in RViz works with `os1_lidar_frame` as the fixed frame. A moving world-frame visualization additionally requires dynamic joint and base transforms. The YAML contains no TF broadcaster or joint-state publisher.

## Verification

Run the following offline check to compare the YAML command targets against the generated Gazebo controllers.

```bash
uv run --locked python -m pytest -q tests/test_ros.py
```

The offline check covers topic names, directions, command types and the expected sensor mappings. The [CI workflow](../.github/workflows/ci.yml) runs a separate live test in `ros:jazzy-ros-base` with Jetty from OSRF. The [smoke test](../tools/ci_smoke.py) starts at rest, publishes 1.1 rad/s through ROS at 10 Hz, runs eight simulated seconds on Bekker–Wong soil and requires more than 0.5 m of forward displacement. See the [measured rover position](validation.md#ros-2-command-check) for one run. This exercises the Jazzy command relay. It does not check the Lyrical sensor bridge or the watchdog. To reproduce it on a ROS-equipped machine after building the plugin, stop other simulations on the same partition and run the following commands.

```bash
source /opt/ros/jazzy/setup.bash
uv run --locked python -m tools.ci_smoke ros
```

For a manual end-to-end check, run `gz topic -e -t /rover/wheel_speed` in another Jetty terminal while publishing the ROS commands. Confirm that the target becomes zero after the explicit stop. With the Jazzy relay, also stop a continuous wheel publisher without sending zero and observe the watchdog. Use `motion.csv` to distinguish a received command from actual displacement.
