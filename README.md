# Lunar Gazebo

[![Lunar simulator CI](https://github.com/PastorD/lunar-gazebo/actions/workflows/ci.yml/badge.svg?branch=main&event=push)](https://github.com/PastorD/lunar-gazebo/actions/workflows/ci.yml)
[![Field guide and Pages](https://github.com/PastorD/lunar-gazebo/actions/workflows/pages.yml/badge.svg?branch=main&event=push)](https://github.com/PastorD/lunar-gazebo/actions/workflows/pages.yml)
[![Python line coverage](https://raw.githubusercontent.com/PastorD/lunar-gazebo/badges/coverage.svg)](https://github.com/PastorD/lunar-gazebo/blob/badges/coverage.md)
[![Apache License 2.0](https://img.shields.io/badge/license-Apache_2.0-blue)](LICENSE)
[![Gazebo Jetty](https://img.shields.io/badge/Gazebo-Jetty-f58113)](https://gazebosim.org/docs/jetty/)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314e)](docs/ros2.md)
[![ROS 2 Lyrical](https://img.shields.io/badge/ROS_2-Lyrical-22314e)](docs/ros2.md)

Explore the lunar south pole in **Gazebo Jetty** with [your own URDF or Xacro](#bring-your-own-robot) or the built-in six-wheel rover, four cameras and an OS1 lidar. Set the site, season and local hour. The simulator uses [NASA PGDA Product 104](https://pgda.gsfc.nasa.gov/products/104) for local relief where available and the 80 m LOLA grid for regional ridges. It streams finer terrain as the rover moves and generates its rover, sensor mounts, rock meshes and PBR materials locally.

![Simulated left camera at Mons Mouton](docs/images/mouton-hapke.png)

*Hapke at Mons Mouton with the Sun 5.51° above horizontal. Product 104 supplies the 5 m relief beneath the synthetic rocks and craters. [Reproduce this frame](docs/validation.md#reproduce-the-cover-image).*

[Live gallery and field guide](https://pastord.github.io/lunar-gazebo/) · [Interactive craters and rocks](https://pastord.github.io/lunar-gazebo/lab.html) · [ROS 2 commands](docs/ros2.md) · [Model benchmarks](docs/photometry.md#measured-shading-cost) · [Simulator comparison](docs/comparison.md) · [Terrain and DEMs](docs/terrain.md) · [Wheel–soil methods](docs/soil.md) · [Validation](docs/validation.md)

## Simulator overview

[![Lunar Gazebo architecture. Elevation grids feed the moving terrain mesh. Gazebo runs the rover, supplies the scene to the lunar camera and exchanges wheel motion and contact forces with the soil model.](docs/images/lunar-gazebo.svg)](docs/images/lunar-gazebo.svg)

Gold dots mark the defaults for `lunar run`. Select the diagram to see it at full size. The [trajectory collector](#collect-random-trajectories-and-ros-2-bags) has its own settings.

### Module diagrams

| Open the SVG | Explore the implementation |
|---|---|
| [01 · DEM loading](docs/images/module-dem.svg) | [Select a south polar grid, blend its edges and trace the horizon](docs/terrain.md#site-selection-and-measured-elevation) |
| [02 · Terrain augmentation](docs/images/module-terrain.svg) | [Follow the moving mesh and see how craters and rocks form](docs/terrain.md#terrain-generation-and-streaming) |
| [03 · Gazebo core](docs/images/module-core.svg) | [Drive the rover and compare the two sensor paths](#run) |
| [04 · Lunar photometry](docs/images/module-photometry.svg) | [Trace a light ray and compare six reflectance laws](docs/photometry.md#choosing-a-model) |
| [05 · Terramechanics](docs/images/module-soil.svg) | [Compare wheel support and rut formation across three contact models](docs/soil.md) |
| [06 · ROS 2 trajectory collection](docs/images/module-collector.svg) | [Plan around hazards and record an MCAP bag for each path](#collect-random-trajectories-and-ros-2-bags) |

## Choose a starting point

| Goal | Terrain and contact | Imaging |
|---|---|---|
| Quick navigation and native cameras | `--quality fast --soil rigid` | `--photo-hz 0` keeps native PBR and GPU lidar |
| Run a traction study | `--quality standard --soil bekker-wong` | `--physics-only` skips all sensors |
| Drive in existing wheel tracks | `--quality standard --soil scm` | [See and measure the ruts](docs/soil.md#visible-tire-tracks) |
| Check backscatter at low Sun | `--quality fine` | `snapshot --model hapke --disc-samples 7 --aa 2` |
| [Measure real-time factor and stage costs](#benchmark-a-moving-simulation) | Repeat a moving drive with one or all soils | Compare lidar, native cameras and photometry |
| Compare all six reflectance laws | Hold pose, time, seed and terrain fixed | `snapshot --compare` shares surface intersections |

[Compare three 18-second drives at Mons Mouton](https://pastord.github.io/lunar-gazebo/soil.html#mons-mouton-traverse). Explore eastward progress, lateral drift, wheel loads and permanent rut depths, or [download the Gazebo logs](docs/results/soil-traverse.zip).

The Gazebo viewport and native cameras use **OGRE 2 PBR**. The photometric cameras use Embree for CPU ray tracing at each simulated camera pose. Choose the reflectance law with `--model` and CPU or GPU shading with `--backend`. Linear I/F, display images and a matching geometric OS1 cloud are available over Gazebo Transport. No ROS installation is required.

## Run with Docker

Run a five-second headless simulation with a [published image](https://github.com/PastorD/lunar-gazebo/pkgs/container/lunar-gazebo). Docker supplies ROS 2, Jetty and the installed simulator. A writable mount keeps the downloaded DEMs and output on the host. The first run needs network access for the elevation grids.

| Linux x86-64 image tag | ROS 2 and Gazebo |
|---|---|
| `v0.3.0`, `v0.3.0-lyrical` | Lyrical with Jetty vendor packages and `ros_gz_bridge` |
| `v0.3.0-jazzy` | Jazzy with standalone Jetty and the command relay |

```bash
image=ghcr.io/pastord/lunar-gazebo:v0.3.0
mkdir -p runs
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD/runs:/work" "$image" \
  ros2 launch lunar_gazebo simulation.launch.py headless:=true quality:=fast \
  cache:=/work/dem out:=/work/first until:=5 record:=true
```

To bring your own robot, mount a trusted description directory containing the URDF and its meshes. Use a fresh output directory for each run. Include any custom controllers and external ROS packages in a derived image.

```bash
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD/runs:/work" \
  -v "$PWD/robot_description:/robot:ro" "$image" \
  ros2 launch lunar_gazebo simulation.launch.py robot:=/robot/robot.urdf \
  headless:=true quality:=fast soil:=rigid cache:=/work/dem out:=/work/robot until:=5
```

For a local build run `docker build --build-arg ROS_DISTRO=lyrical -t lunar:lyrical .` from the repository root. Substitute `jazzy` for the other variant. For desktop use, [install the native ROS 2 package with colcon](docs/ros2.md#build-a-native-overlay). The installed commands work without a checkout or uv at runtime. The standalone development instructions below use uv directly.

## Install on Ubuntu 24.04 x86-64

Install [uv](https://docs.astral.sh/uv/getting-started/installation/) and enable the [Gazebo Jetty apt repository](https://gazebosim.org/docs/jetty/install_ubuntu/). Clone the current sources with `git clone https://github.com/PastorD/lunar-gazebo.git`. Run the following commands from the repository root. Ubuntu's Python 3.12 matches the Jetty and ROS 2 Jazzy binary bindings. The project includes a lockfile and uses uv for dependencies, scripts and tests.

```bash
sudo apt update
sudo apt install gz-jetty build-essential cmake python3-dev libegl1 libgl1-mesa-dri
uv sync --locked --python /usr/bin/python3
uv run --locked lunar --version
uv run --locked python -c 'import lunar_sim.live'
uv run --locked cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE="$(uv run --locked python -c 'import sys; print(sys.executable)')"
cmake --build build --parallel
uv run --locked ctest --test-dir build --output-on-failure
uv run --locked python -m pytest -q
```

For terrain snapshots alone use `uv sync --locked` and skip the Gazebo and CMake steps. Native sensors need EGL for headless rendering. The default NumPy photometry backend works without an OpenGL context. The shader tests require OpenGL 4.3 through EGL, available through a compatible physical GPU or software Mesa.

## Bring your own robot

Use a **simulation-ready URDF or Xacro** with inertias, collision geometry and any Gazebo sensors and controllers your robot needs. The simulator preserves those plugins and computes the starting height from primitive collisions. Mesh collisions require an explicit root height, for example `--spawn-height 0.42`. Use a trusted description because Xacro and Gazebo plugins can execute code.

```bash
uv run --locked lunar run --robot examples/scout.urdf --quality fast --soil scm \
  --site mouton --out output/scout
```

In another terminal, send a velocity to the example's four-wheel differential drive, then stop it.

```bash
gz topic -t /scout/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.4} angular: {z: 0.08}'
gz topic -t /scout/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0}'
```

With the [ROS 2 launch package built and sourced](docs/ros2.md#launch-your-own-robot), the equivalent entry point is

```bash
ros2 launch lunar_gazebo simulation.launch.py robot:="$(ros2 pkg prefix --share lunar_gazebo)/examples/scout.urdf" \
  site:=mouton soil:=scm quality:=fast photometry:=hapke local_hour:=14
```

For an existing robot launch stack, use `ros2 launch lunar_gazebo world.launch.py follow:=scout` or `uv run --locked lunar run --world-only --follow scout`, then spawn your model in world `lunar`. Without a follow target the terrain stays centered at the origin. World-only mode uses rigid ground. See the [integration guide](docs/ros2.md#robot-description-and-wheel-contact) for Xacro arguments, wheel overrides, camera outputs and ROS commands.

Omit `--robot` and `--world-only` for the six-wheel reference rover. The snapshot, benchmark, trajectory collection and rover-specific examples below use its camera, OS1 and drivetrain layout.

## Collect random trajectories and ROS 2 bags

[![The route planner avoids five obstacles on a 100 m chord, then replays motion to record sensors and a ROS 2 bag.](docs/images/module-collector.svg)](docs/images/module-collector.svg)

The diagram uses a level test field with fixed obstacles to isolate the planner. Its 100 m waypoint separation yields a 105.23 m path. The default campaign samples random pairs on lunar terrain.

Use the [installed ROS 2 command](docs/ros2.md#collect-a-ros-2-trajectory) or run from the checkout with uv and the same Python version as ROS. Recording requires a sourced ROS 2 environment with `ros2bag`, the MCAP storage plugin and message packages. Planning alone works without ROS. The default [configuration](https://github.com/PastorD/lunar-gazebo/blob/main/configs/trajectories.toml) requests 30 independent traverses within 240 × 240 m at Mons Mouton. The first run downloads and checks the elevation grids. Recording follows the simulated sample cadence. Rendering can add wall time. Each worker builds its own ray scene and uses a separate DDS domain starting at `ROS_DOMAIN_ID` (default 0). Pick unused consecutive domains. Start with one worker on memory-limited machines.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
uv run --locked --python /usr/bin/python3 lunar-collect --config configs/trajectories.toml --out output/survey
# Preview a different area and range of waypoint distances without recording
uv run --locked lunar-collect --area-m -90 -80 90 80 --min-distance-m 40 \
  --max-distance-m 85 --count 10 --waypoint-seed 7 --out output/example --plan-only
```

Open `output/survey/report.html` in a browser. Select any line or table entry for its endpoints, clearance and a camera sample. The self-contained report includes a DEM hillshade, a hazard overlay and a CSV download. The output also contains a static `overview.svg`, `waypoints.csv`, full paths and hazard circles in `paths.npz`, the reproducible `plan.json` and per-route counts, distances and MCAP checksums in `summary.json`. To finish a preview or recover after interruption, repeat the same command with `--resume` and omit `--plan-only`. Completed bags are checksummed before reuse. Choose a new output directory after changing the settings.

- Set `area_m` to west, south, east and north in local metres relative to `site`. `min_distance_m` and `max_distance_m` bound straight-line separation. Set both to 100 for exactly 100 m between waypoints. The actual path can be longer. The report sums horizontal lengths and excludes transfers between independent runs.
- The planner draws a distance and bearing, then samples a start that fits both endpoints. It searches lateral offsets with steering and grade penalties, fits a cubic spline and rechecks it at intervals of at most 2.5 cm. It rejects invalid pairs up to `max_attempts`. A 1.94 m radius footprint must clear fixed rocks ≥ 0.25 m and craters ≥ 2.5 m in diameter by another 0.15 m. The minimum turning radius is 6 m. The default 25° slope limit uses smoothed terrain at the centreline. These geometric checks cannot establish traction or stability.
- The collector runs `ros2 bag record --use-sim-time -s mcap --storage-preset-profile zstd_fast` with an explicit topic list. It verifies all nine topic counts and the final simulation time before accepting each `route_NNN/bag`. Motion, joint states, ideal lunar IMU, odometry, TF and clock run at 20 Hz. Static TF is latched. The Hapke left camera (224 × 126 mono8 with CameraInfo) and masked OS1 (128 × 1024 organized XYZ) sample at 1 Hz each. Set `camera_hz` and `lidar_hz` to divisors of `motion_hz` for higher rates.
- For night recordings at Mons Mouton, set `hour = 0`, `season_deg = 90` and `headlights = true` in the TOML file. The default `camera_mount = "chassis"` records the front left view with its matching optical transform.
- The kinematic publisher fits the articulated rover to the terrain along each accepted path and ray traces both sensors in the generated scene. It prescribes motion, keeps rocks stationary and omits slip, impacts, soil forces and sensor noise. Use a Gazebo drive for contact dynamics.

Inspect and replay one route at a time. Each episode starts at 1 ns so ROS time is initialized. The bag includes `/clock`. Use message headers for exact sampling times because the recorder timestamps messages on receipt. Set consumers to `use_sim_time:=true` and leave the player's extra clock disabled.

```bash
ros2 bag info output/survey/route_001/bag
ros2 bag play output/survey/route_001/bag
```

## Run

[![Gazebo Jetty receives drive commands, updates the six-wheel rover and supplies native sensors at 10 Hz and a separate terrain ray tracer at a target of 1 Hz.](docs/images/module-core.svg)](docs/images/module-core.svg)

From the repository root, try one command at a time. The first run downloads roughly 110 MiB of regional data plus 16–70 MiB where a fine grid is available. Mons Mouton needs about 16 MiB for its A310 grid. Reuse the cache at `~/.cache/lunar-gazebo` or set `--cache`. Use a separate output directory per experiment.

```bash
# Interactive drive. The rover starts facing east at a commanded rim speed of 0.18 m/s.
uv run --locked lunar run --site mouton --quality fast --soil scm --speed 0.18 --out output/drive

# Headless sensor check with a finite Sun and a saved final sample.
uv run --locked lunar run --headless --site mouton --quality standard --soil scm \
  --width 1280 --cameras stereo --disc-samples 3 --record --until 1.2 --out output/stereo
uv run --locked python -m tools.compare_os1 output/stereo

# Independent terrain render at Connecting Ridge, without starting Gazebo.
uv run --locked lunar snapshot --location -89.4632 -137.49 --hour 12 --season 270 \
  --quality standard --cameras left --compare --out output/compare

# Wheel forces and rolling window, without the rendering overhead.
uv run --locked lunar run --headless --physics-only --soil bekker-wong --quality fast \
  --speed 0.86 --until 30 --out output/traverse
```

`uv run --locked lunar --help` lists all options. `--until` uses simulated seconds. The default runs until the GUI closes or you stop the process. `--timeout` sets a wall-clock limit for the live loop. `uv run --locked lunar build` writes `lunar.sdf`, a generated URDF and local assets without starting the server. These files use absolute paths. Opening the world directly with `gz sim` requires `GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build/soil:$GZ_SIM_SYSTEM_PLUGIN_PATH"` and gives a fixed terrain window without the Python sensor or streaming services.

### Front cameras and headlights

The reference rover carries two camera pairs on the **top front edge of the chassis**. The stereo pair looks 12° down and the dash pair looks 24° down. Use `--cameras all` for both. The OS1 stays on the movable mast. Use `--camera-mount mast` only if you want to steer the cameras with the lidar.

Enable the two front spotlights with `--headlights`. They follow the chassis in Gazebo and the photometric cameras. They start off by default. Change their relative power with `--headlight-intensity` (default 15 per lamp).

```bash
uv run --locked lunar run --site mouton --quality fast --seed 43 --yaw 68 \
  --hour 0 --season 90 --headlights --cameras stereo --width 896 \
  --headless --record --until 0.72 --out output/night
```

[![Native front left camera at lunar midnight with both headlights on](docs/images/mouton-night-left.png)](docs/validation.md#front-cameras-at-lunar-midnight)

See the [day and night sensor recordings](docs/validation.md#front-cameras-at-lunar-midnight), [ROS 2 launch and URDF examples](docs/ros2.md#rover-lighting) and [beam model](docs/photometry.md#rover-spotlights).

### Location, Sun and resolution

- Choose `--site mouton`, `pole`, `shackleton`, `connecting`, `gerlache`, `malapert`, `nobile` or `cabeus`. Custom coordinates cover 80.2°S to 90°S, east-positive longitude ±180°. Local axes are east, north and up. `--yaw` is in degrees counterclockwise from east.
- `--hour 14 --season 270` selects afternoon in southern summer. Local noon is 12 on a 24-part lunar day. Season is solar longitude in degrees. The Sun is fixed during a run. The analytical model omits libration and UTC ephemerides. A dark scene can be correct. Inspect the ridge and Sun angles in `scene.json`.
- The [site origin](docs/terrain.md#site-selection-and-measured-elevation) selects a 5 m shape-from-shading elevation model from Product 104 when covered. Both elevation grids use [cubic interpolation](docs/terrain.md#projection-interpolation-and-curvature).
- `--radius-km 80` sets the regional radius, adjustable from 1 to 150 km. `horizon.csv` contains 720 DEM horizon samples from 2 m above the site. Check the coverage flags near raster edges. `--regional-only` uses just the 80 m grid.
- `--quality fast`, `standard` and `fine` give 12.5, 6.25 and 2.5 cm inner mesh spacing. The finest detail is synthetic. `--seed 42` fixes the initial feature locations. A 2.4 m level launch area helps initialize the suspension. Use `--clear-radius 0` for untouched relief.
- [Rock collisions](docs/terrain.md#rock-contact-and-motion) work in every soil mode. Wheels can push or tip loose rocks under 25 cm across. Larger rocks stay embedded. Live runs activate individual bodies near the rover.
- `--cameras left|stereo|all` selects one camera, the 40 cm stereo pair or both pairs. Choose `--width 320` for a smoke test. `--aa 2` traces four subpixels per pixel, and `--disc-samples 7` integrates seven solar directions per hit. These choices multiply CPU work.
- [Rock shadows](docs/photometry.md#rock-shadows) test sunlight at each camera hit by default. Add `--rock-shadows ground` to the photometric camera or trajectory collector to keep rock surfaces dark over shadowed terrain. This optional approximation also affects linear I/F.

### CPU and GPU photometry

Use `--backend cpu` for NumPy, `--backend gpu` for hardware OpenGL 4.3 compute through EGL, or `--backend gl` to allow a software driver. The selected shader evaluates the six reflectance laws on visible surface samples. Embree traces primary and shadow rays on the CPU. The native Gazebo view uses OGRE 2. A shader timing excludes ray tracing and sensor I/O.

```bash
uv run --locked lunar snapshot --site mouton --backend gpu --compare --cameras left --out output/gpu
uv run --locked python -m tools.benchmark_photo --output output/benchmark.json
# A software compatibility test when a physical adapter is unavailable
LIBGL_ALWAYS_SOFTWARE=1 uv run --locked python -m tools.benchmark_photo --allow-software
```

The benchmark identifies the device, includes data transfer, reports numerical differences and rejects software renderers by default. See [shading measurements](docs/photometry.md#measured-shading-cost).

### Benchmark a moving simulation

Build the release plugin above after updating the checkout. Run this from the repository root on the computer you want to measure. Keep other workloads idle and use the same DEM cache, seed, camera settings and power mode when comparing computers.

The CMake build accelerates route search for waypoint separations up to 100 m. Longer routes use NumPy because timing gains varied. See the [paired route benchmarks](https://github.com/PastorD/lunar-gazebo/blob/main/docs/performance.md).

The standard CMake build includes a C++ terrain mesh writer. Python-only installations retain the Python writer. The benchmark records the selection in `machine.obj_writer`. Set `LUNAR_OBJ_WRITER=python` or `LUNAR_OBJ_WRITER=native` to compare them. See [measurements for terrain, cameras and lidar](docs/validation.md#where-native-code-helps) for the full drive and matched-input tests.

```bash
# Three fresh drives with SCM, native OS1 and stereo, and photometric stereo
uv run --locked python -m tools.benchmark_sim

# Isolate the sensor layers with five repeats of each workload
uv run --locked python -m tools.benchmark_sim --profile sweep --repeat 5 \
  --warmup 3 --duration 20 --site mouton --quality fast --speed 0.8 \
  --width 320 --cameras stereo --photo-hz 2 --out output/sensor-cost

# Compare the three contact models without camera or lidar rendering
uv run --locked python -m tools.benchmark_sim --profile physics --all-soils \
  --duration 20 --repeat 5 --out output/soil-cost
```

The default drive commands 0.8 m/s wheel speed on the seeded Mons Mouton site. Each repeat starts a fresh headless Jetty server and rover, warms up for 2 simulated seconds after the first pose and measures the next 10 simulated seconds. Alternate rounds reverse the case order. The clock stops at the first pose covering the requested interval. Setup, warmup and final sensor drain are excluded. The script rejects a trial with less than 2 cm of net horizontal movement. Compare measured path lengths as well as commanded speed, especially when changing soil or encountering obstacles.

**RTF** is elapsed simulation time divided by monotonic wall time between the first and last measured pose receipts. At 0.5×, ten simulated seconds take twenty wall seconds. Benchmark worlds default to uncapped execution. Use `--rtf-limit 1` to test normal pacing. Check the delivered rates alongside RTF. Native rates count received camera images and processed OS1 scans. Photometric rates count completed publications, which can fall behind the requested rate when the worker is busy.

| `--profile` | Work enabled |
|---|---|
| `physics` | Server, rover, contact, moving rocks, terrain streaming and SCM surface refresh when selected |
| `lidar` | Adds native OS1 rendering at 10 Hz and aperture masking |
| `native` | Adds the selected OGRE 2 cameras at 10 Hz |
| `full` (default) | Adds the photometric cameras and their matching geometric OS1 scan at `--photo-hz` |
| `sweep` | Runs all four workloads and compares adjacent levels within each repeat and soil |

Use `--soil rigid`, `--soil bekker-wong` or `--soil scm` (default). Combining `--all-soils` and `--profile sweep` runs **12 drives per repeat**. Select the same `--backend`, `--model`, `--aa`, `--disc-samples` and other scene flags as for a live run. The benchmark excludes the GUI, ROS bridge and sensor recording. Timing and motion logs remain enabled.

Open `report.md` in the printed output directory. It includes medians and the 25th–75th percentile range. `summary.json` contains the machine, settings and individual measurements. `trials.csv` has one row per drive. Each drive directory keeps the pose trace, raw plugin timers, scene metadata and log. Choose an empty output directory for each experiment.

- **End-to-end cost** comes from paired differences in wall milliseconds per simulated second. The soil comparison uses rigid contact as its baseline and includes the effect of SCM surface updates. A negative difference can occur with noise or overlapping work. Increase the duration and repeats when the spread is large.
- **Stage timings overlap.** The server timer covers early PreUpdate through entry to PostUpdate, including rocker coupling and the soil plugin. Wheel contact solves are nested inside the soil timer. Rigid contact is handled by the physics engine. The timing files group server and soil work into intervals of 20 simulated milliseconds by end time.
- **Native rendering** covers the shared OGRE 2 sensor pass on Jetty 10.8 or newer. The sweep separates the effect of adding cameras to lidar. Python timers measure terrain refresh, masking, scene construction, geometric lidar, each photometric camera and its ray tracing, materials, shadows, shading and publication. They measure elapsed time, including waits. They do not measure GPU kernel time.
- **Terrain coverage** depends on actual motion. A short drive can update SCM tracks without rolling the terrain window. Use a longer drive to include tile replacements and check the reported roll count.

### Drive from ROS 2

On Noble, start a stationary simulation with `uv run --locked lunar run --soil scm --quality fast`. In another terminal source ROS 2 Jazzy and start `uv run --locked python ros2/commands.py`. In a third terminal run these commands. The relay stops the wheels after 0.75 seconds without a speed command.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /rover/head_pitch_joint/position std_msgs/msg/Float64 '{data: 0.16}'
ros2 topic pub --rate 10 --times 50 /rover/wheel_speed std_msgs/msg/Float64 '{data: 0.8}'
ros2 topic pub --once /rover/wheel_speed std_msgs/msg/Float64 '{data: 0.0}'
```

The [ROS 2 guide](docs/ros2.md) also covers four-corner steering and the Lyrical `ros_gz_bridge` configuration for camera and lidar output.

### Drive with Gazebo Transport

The six wheels share a target angular speed in rad/s. Steering, mast yaw and head pitch use position commands in radians. A starting `--speed` in m/s is converted using each wheel's URDF radius. In another terminal, with the same Gazebo partition, try the following commands.

```bash
gz topic -t /rover/wheel_speed -m gz.msgs.Double -p 'data: 0.8'
gz topic -t /rover/head_pitch_joint/position -m gz.msgs.Double -p 'data: 0.16'
gz topic -t /rover/mast_yaw_joint/position -m gz.msgs.Double -p 'data: 0.4'
gz topic -t /rover/wheel_speed -m gz.msgs.Double -p 'data: 0.0'
```

The steering topics follow `/rover/front_left_steer_joint/position` for all four corners. This is direct joint control. The user must coordinate steering and wheel speeds for a maneuver. The passive rocker differential uses a spring constraint between the opposing arms. The model uses a 0.26 m wheel radius.

### See the wheel tracks

Reverse with the head pitched down to keep the tracks in view. This uses the SCM solver and updates both the Gazebo viewport and the onboard cameras. The default `rigid` mode leaves no marks.

```bash
uv run --locked lunar run --soil scm --quality fast --speed -0.85 --camera-mount mast --pitch 28 \
  --cameras left --rock-shadows ground --record --out output/tracks
```

See the [crater crossing](docs/soil.md#when-a-wheel-crosses-a-crater) for the camera images and measured left and right wheel loads.

## Sensor outputs

| Topic | Type and meaning |
|---|---|
| `/rover/stereo_left`, `/rover/stereo_right`, `/rover/dashcam_left`, `/rover/dashcam_right` | Jetty RGB images at a requested 10 Hz. Each camera also has a `/camera_info` subtopic. |
| `/rover/os1`, `/rover/os1/points` | Native GPU LaserScan and raw PointCloudPacked, 128 rows × 1,024 azimuths at a requested 10 Hz |
| `/rover/os1/points_masked` | Native scan with the rover head aperture and range bounds applied. Invalid XYZ entries are NaN. |
| `/lunar/stereo_left/radiance_factor` and other selected cameras | Single-channel float32 I/F from the chosen surface model |
| `/lunar/stereo_left/image` and counterparts | 8-bit grayscale preview with fixed exposure and sRGB transfer |
| `/lunar/os1/points` | Embree terrain intersections at the exact photometric camera pose time, in the lidar frame |

The extra camera and lidar worker targets `--photo-hz 1` in simulation time and drops stale poses when busy. `--record` saves the latest sensor products. `run.json` reports their individual timestamps. For continuous captures subscribe to the topics. See [sensor conventions, validation and known limits](docs/validation.md).

## Gallery and field guide

[Explore eight south-polar sites](https://pastord.github.io/lunar-gazebo/) or [compare the six reflectance models](https://pastord.github.io/lunar-gazebo/#compare) at a fixed Mons Mouton pose. Each view includes camera parameters and a command to reproduce the frame.

[Generate a crater or rock](https://pastord.github.io/lunar-gazebo/lab.html) and inspect it in both native Gazebo and Hapke camera views. The [worked examples](docs/lab.md) include a reproducible command for each feature and comparisons with other lunar simulators and Apollo photography.

For offline use, download the **lunar-field-guide** artifact from a successful [Field guide and Pages run](https://github.com/PastorD/lunar-gazebo/actions/workflows/pages.yml). The self-contained HTML includes both generators, camera frames, reference photos and all eight guides. The workflow tests and builds the guide on pushes to main and on pull requests. To publish an update, run the workflow on main with **deploy** checked.

```bash
uv run --locked python -m tools.site --portable build/Lunar-Gazebo-Field-Guide.html
uv run --locked python -m http.server 8000 --directory build/site --bind 127.0.0.1
```

To render the gallery inputs from the DEMs, run `uv run --locked python -m tools.gallery` before building the site. Open [the local gallery](http://127.0.0.1:8000/) or open `build/site/index.html` offline. CI checks the gallery images, links and numerical results. The [simulator workflow](.github/workflows/ci.yml) runs CPU and shader tests, downloads verified DEMs and exercises Jetty through ROS 2. Its optional hardware benchmark targets a registered Linux runner labeled `gpu` on a manual main-branch run.

Check Python changes from the project root. Ruff checks function annotations and public docstrings, while ty checks how the types are used. The ROS recording tests run in a sourced ROS 2 environment with the DEM cache populated. Disable pytest plugin autoload to keep unrelated system ROS test plugins out of the uv environment.

```bash
uv run --locked ruff format --check .
uv run --locked ruff check .
uv run --locked ty check
uv run --locked python -m pytest --disable-plugin-autoload -q
```

The [coverage report](https://github.com/PastorD/lunar-gazebo/blob/badges/coverage.md) measures Python lines in `lunar_sim` exercised by the `models` job. Gazebo integration tests, C++ plugins and browser code are outside this percentage. To reproduce it locally, run `uv run --locked coverage run --source=lunar_sim -m pytest` followed by `uv run --locked coverage report --precision=2` with `LUNAR_DEM_CACHE` unset.

## Scope

This is a research simulator. Measured relief underlies synthetic hazards. The soil coefficients and optical presets are starting estimates. Live SCM runs show [load-dependent tire tracks](docs/soil.md#visible-tire-tracks) in the Gazebo viewport, native sensors and photometric cameras. The optional ray tracer sees terrain, fixed boulders and moving rocks. It excludes the rover and unrelated moving objects. The OS1 profile models geometric returns and a mast aperture. It omits device-specific beam calibration and packet timing. See [data and attribution](NOTICE.md).

## License

Lunar Gazebo software is licensed under the [Apache License, Version 2.0](LICENSE). See [NOTICE.md](NOTICE.md) for third-party software, lunar elevation data and reference image credits.
