# Lunar Gazebo

Drive [PROMISE](https://github.com/PastorD/promise-rover-models) across the lunar south pole in **Gazebo Jetty**. Start at Mons Mouton or choose a latitude and longitude. The simulator fetches LOLA elevation data, builds the surrounding ridgeline and streams finer terrain around the rover. The same geometry drives wheel contact, two lidar paths and cameras with selectable lunar reflectance.

![Simulated left stereo camera above a field of rocks at Mons Mouton](docs/images/mouton-hapke.png)

*PROMISE left camera, simulated at Mons Mouton. The Sun is 5.51° above the local horizontal. The terrain uses measured regional elevations and seeded small craters, rocks and roughness. [Reproduce this frame](docs/validation.md#reproduce-the-cover-image).*

[Simulator comparison including JPL DARTS Lab](docs/comparison.md) · [DEM and procedural terrain](docs/terrain.md) · [Photometry](docs/photometry.md) · [Wheel–soil models](docs/soil.md) · [Tests and measured differences](docs/validation.md)

## Choose a starting point

| Goal | Terrain and contact | Imaging |
|---|---|---|
| Quick navigation and native cameras | `--quality fast --soil rigid` | `--photo-hz 0` keeps native PBR and GPU lidar |
| Run a traction study | `--quality standard --soil bekker-wong` | `--physics-only` skips all sensors |
| Drive in existing wheel tracks | `--quality standard --soil scm` | Use `forces.csv` and `tracks.csv` for sinkage |
| Check backscatter at low Sun | `--quality fine` | `snapshot --model hapke --disc-samples 7 --aa 2` |
| Compare all six reflectance laws | Hold pose, time, seed and terrain fixed | `snapshot --compare` shares surface intersections |

The Gazebo viewport and native cameras use **OGRE 2 PBR**. The photometric cameras run in a separate CPU ray tracer at the simulated head pose. Switch the model on the latter with `--model`. Linear I/F, display images and a matching geometric OS1 cloud are available over Gazebo Transport. No ROS installation is required.

## Install on Ubuntu 24.04 x86-64

Follow the [Jetty binary installation instructions](https://gazebosim.org/docs/jetty/install_ubuntu/) to enable the OSRF apt repository. Use Ubuntu's Python 3.12 so the Jetty transport bindings remain visible. Headless rendering requires an EGL-capable driver. The tests used Jetty 10.8.0 with software rendering.

```bash
sudo apt update
sudo apt install gz-jetty build-essential cmake python3-venv git
git clone https://github.com/PastorD/lunar-gazebo.git
git clone https://github.com/PastorD/promise-rover-models.git
git -C promise-rover-models checkout 181ec50ed5e2011c8b79cd304f948502c4434f7c
cd lunar-gazebo
export PROMISE_ROOT="$PWD/../promise-rover-models"
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -e '.[test]'
python -c 'from gz.transport import Node; from gz.msgs.image_pb2 import Image'
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DLUNAR_PROMISE_ROOT="$PROMISE_ROOT"
cmake --build build --parallel
ctest --test-dir build --output-on-failure
python -m pytest -q
```

A checkout at `../promise-rover-models` is the default. Override with `--promise /path/to/checkout` or `PROMISE_ROOT`. The external repository supplies the URDF, meshes, camera definitions and OS1 profile. Its files remain unchanged. For an offline **snapshot** on a machine without Gazebo, use the same Python environment and PROMISE checkout and skip the Gazebo and CMake steps. Download the required DEMs ahead of time.

## Run

From the repository root, activate the virtual environment and try one command at a time. The first run downloads roughly 110 MiB of regional data plus 39–68 MiB where a fine site is available. Reuse the cache at `~/.cache/lunar-gazebo` or set `--cache`. Use a separate output directory per experiment.

```bash
# Interactive drive. The rover travels east at a commanded rim speed of 0.18 m/s.
lunar run --site mouton --quality fast --soil scm --speed 0.18 --out output/drive

# Headless sensor check with a finite Sun and a saved final sample.
lunar run --headless --site mouton --quality standard --soil scm \
  --width 1280 --cameras stereo --disc-samples 3 --record --until 1.2 --out output/stereo
python -m tools.compare_os1 output/stereo

# Independent terrain render at Connecting Ridge, without starting Gazebo.
lunar snapshot --location -89.4632 -137.49 --hour 12 --season 270 \
  --quality standard --cameras left --compare --out output/compare

# Wheel forces and rolling window, without the rendering overhead.
lunar run --headless --physics-only --soil bekker-wong --quality fast \
  --speed 0.86 --until 30 --out output/traverse
```

`lunar --help` lists all options. `--until` uses simulated seconds. The default runs until the GUI closes or you stop the process. `--timeout` sets a wall-clock limit for the live loop. `lunar build` writes `lunar.sdf`, a generated URDF and local assets without starting the server. These files use absolute paths. Opening the world directly with `gz sim` requires `GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build/soil:$GZ_SIM_SYSTEM_PLUGIN_PATH"` and gives a fixed terrain window without the Python sensor or streaming services.

### Location, Sun and resolution

- Choose `--site mouton`, `pole`, `shackleton`, `connecting`, `gerlache`, `malapert`, `nobile` or `cabeus`. Custom coordinates cover 80.2°S to 90°S, east-positive longitude ±180°. Local axes are east, north and up. `--yaw` is in degrees counterclockwise from east.
- `--hour 14 --season 270` selects afternoon in southern summer. Local noon is 12 on a 24-part lunar day. Season is solar longitude in degrees. The Sun is fixed during a run. The analytical model omits libration and UTC ephemerides. A dark scene can be correct. Inspect the ridge and Sun angles in `scene.json`.
- `--radius-km 80` sets the regional radius, adjustable from 1 to 150 km. `horizon.csv` contains 720 DEM horizon samples from 2 m above the site. Check the coverage flags near raster edges. `--regional-only` omits the local adjusted grid.
- `--quality fast`, `standard` and `fine` give 12.5, 6.25 and 2.5 cm inner mesh spacing. The finest detail is synthetic. `--seed 42` fixes features in world coordinates. A 2.4 m level launch area helps initialize the suspension. Use `--clear-radius 0` for untouched relief.
- `--cameras left|stereo|all` selects one camera, the 40 cm stereo pair or both pairs. Choose `--width 320` for a smoke test. `--aa 2` traces four subpixels per pixel, and `--disc-samples 7` integrates seven solar directions per hit. These choices multiply CPU work.

### Drive with Gazebo Transport

The six wheels share a target angular speed in rad/s. Steering, mast yaw and head pitch use position commands in radians. A starting `--speed` in m/s is converted using each wheel's URDF radius. In another terminal, with the same Gazebo partition, try the following commands.

```bash
gz topic -t /promise/wheel_speed -m gz.msgs.Double -p 'data: 0.8'
gz topic -t /promise/head_pitch_joint/position -m gz.msgs.Double -p 'data: 0.16'
gz topic -t /promise/mast_yaw_joint/position -m gz.msgs.Double -p 'data: 0.4'
gz topic -t /promise/wheel_speed -m gz.msgs.Double -p 'data: 0.0'
```

The steering topics follow `/promise/front_left_steer_joint/position` for all four corners. This is direct joint control. The user must coordinate steering and wheel speeds for a maneuver. The passive rocker differential uses a spring constraint in the generated copy because DART did not enforce the URDF mimic relation in the tested build.

## Sensor outputs

| Topic | Type and meaning |
|---|---|
| `/promise/stereo_left`, `/promise/stereo_right`, `/promise/dashcam_left`, `/promise/dashcam_right` | Jetty RGB images at a requested 10 Hz. Each camera also has a `/camera_info` subtopic. |
| `/promise/os1`, `/promise/os1/points` | Native GPU LaserScan and raw PointCloudPacked, 128 rows × 1,024 azimuths at a requested 10 Hz |
| `/promise/os1/points_masked` | Native scan with the PROMISE head aperture and range bounds applied. Invalid XYZ entries are NaN. |
| `/lunar/stereo_left/radiance_factor` and other selected cameras | Single-channel float32 I/F from the chosen surface model |
| `/lunar/stereo_left/image` and counterparts | 8-bit grayscale preview with fixed exposure and sRGB transfer |
| `/lunar/os1/points` | Embree terrain intersections at the exact photometric camera pose time, in the lidar frame |

The extra camera and lidar worker targets `--photo-hz 1` in simulation time and drops stale poses when busy. `--record` saves the latest sensor products. `run.json` reports their individual timestamps. For continuous captures subscribe to the topics. See [sensor conventions, validation and known limits](docs/validation.md).

## Scope

This is a research simulator. Measured relief underlies synthetic hazards. The soil coefficients and optical presets are starting estimates. SCM leaves persistent depressions in the contact model and CSV output. The visual mesh stays undeformed. The optional ray tracer sees terrain and rocks, excluding rover occlusion and other dynamic objects. The OS1 profile models geometric returns and a mast aperture. It omits device-specific beam calibration and packet timing. See [data and attribution](NOTICE.md).
