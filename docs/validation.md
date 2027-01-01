# Validation and reproduction

The [Jetty integration run](https://github.com/PastorD/lunar-gazebo/actions/runs/52947217399) exercises the built-in six-wheel rocker–bogie rover at Mons Mouton on Ubuntu 24.04 with Gazebo Jetty 10.8.0, DART physics, Mesa llvmpipe and Python 3.12.3. All times in the sensor and motion tables are simulation seconds. Asynchronous workers can finish on slightly different frames when the tests are repeated.

## Reproduce the cover image

The [Mons Mouton view](images/mouton-hapke.png) uses [PGDA Product 104, region A310](terrain.md#site-selection-and-measured-elevation) and [cubic interpolation](terrain.md#projection-interpolation-and-curvature). The first command renders this frame. The second regenerates all gallery sites.

```bash
uv run --locked lunar snapshot --site mouton --quality fine --width 896 \
  --disc-samples 5 --aa 2 --camera-mount mast --pitch 10 --yaw 0 --hour 14 --season 270 \
  --seed 42 --cameras left --model hapke --out output/cover
uv run --locked python -m tools.gallery --out output/gallery
```

The left camera looks east with 10° downward pitch. The [gallery script](../tools/gallery.py) records the view, illumination, seed and DEM source grid of each scene in `gallery.json`. All images use the initial head pose before suspension settling. Regional elevations are measured. Individual nearby rocks and small craters are synthetic.

At Mons Mouton the Sun is 5.505° above horizontal at azimuth 329.86° for this exposure. The 80 km horizon scan has complete coverage. In `scene.json`, check the origin height (`datum_m`, 6,417.352 m), ridge angle (`ridge_deg`, 1.093°) and ridge range (`ridge_range_m`, 110 m). The ridge is the highest point in angular elevation toward the Sun from 2 m above the site.

## Front cameras at lunar midnight

The reference rover's camera apertures sit above the front edge of the deck, which ends at X = 0.86 m and Z = 0.261 m. Positions below use the `base_link` frame in metres, with positive Y to the left. Both pairs follow chassis roll and pitch. The OS1 remains on the mast.

| Pair | X | Y (left / right) | Z | Baseline | Downward tilt |
|---|---:|---:|---:|---:|---:|
| Stereo | 0.896 | +0.200 / −0.200 | 0.400 | 0.40 m | 12° |
| Dash | 0.896 | +0.145 / −0.145 | 0.322 | 0.29 m | 24° |

These are saved Jetty camera messages from a stationary rover at Mons Mouton, with identical terrain seed, heading and spawn. The native RGB frames were recorded at 0.700 s using software EGL. At local midnight in southern winter, the Sun was at −6.121° and the ridge at −4.019°. The visible solar disk fraction was zero.

| Afternoon, left camera, lamps off | Midnight, left camera, lamps off |
|---|---|
| ![Afternoon sunlight grazes the rocks](images/mouton-day-left.png) | ![Black control frame with the Sun hidden and lamps off](images/mouton-night-off.png) |
| **Midnight, left camera, lamps on** | **Midnight, right camera, lamps on** |
| ![Illuminated rock and two shadows in the left view](images/mouton-night-left.png) | ![Same rock in the right view](images/mouton-night-right.png) |
| **Midnight, left dash camera, lamps on** | **Midnight, left stereo Hapke preview, lamps on** |
| ![Closer ground view from the dash camera](images/mouton-night-dash.png) | ![Ray-traced Hapke image](images/mouton-night-hapke.png) |

Both midnight stereo images were completely black with the lights off, including the independent float photometry buffers. With the lamps on, the left and right native frames had **341,158** and **340,905** nonzero pixels respectively, out of 451,584. Each stereo run returned 37,294 valid native OS1 samples. The Hapke preview came from a separate CPU worker at 0.215 s. The two paths use [different brightness responses](photometry.md#rover-spotlights).

Reproduce the frames from the repository root with Bash.

```bash
capture_front() {
  local destination="$1"
  shift
  uv run --locked lunar run --site mouton --quality fast --seed 43 --yaw 68 \
    --camera-mount chassis --width 896 --aa 2 --photo-hz 3 --headless --record \
    --timeout 240 --until 0.72 --out "output/$destination" "$@"
}
capture_front day-chassis --cameras stereo --hour 14 --season 270
capture_front midnight-off --cameras stereo --hour 0 --season 90
capture_front midnight-on --cameras stereo --hour 0 --season 90 --headlights
capture_front night-dash --cameras dash --hour 0 --season 90 --headlights
```

In a separate 2.4 s drive with `--speed 0.6 --pitch 22`, the chassis moved 1.16 m horizontally and the front left camera continued to expose the terrain. The [mount tests](../tests/test_chassis_optics.py) check the apertures, Gazebo sensor poses and ROS optical transforms. The [lighting tests](../tests/test_lamp_shading.py) check beam motion and shadowing. Run `uv run --locked python -m tools.ci_smoke night` to repeat the paired darkness and illumination checks with the Jetty server at 320 × 180.

## Sensors at Mons Mouton

The four-camera test starts at rest on SCM soil. It uses the fast mesh, Hapke reflectance, a three-sample solar disk and the optional ground-shadow mask for rocks. The [photometry backend](photometry.md#measured-shading-cost) evaluates I/F through OpenGL compute. Gazebo renders the native RGB streams and lidar independently.

```bash
LIBGL_ALWAYS_SOFTWARE=1 uv run --locked lunar run --headless --site mouton \
  --quality fast --soil scm --backend gl --width 320 --cameras all --camera-mount mast \
  --rock-shadows ground --record --disc-samples 3 --until 1.5 --out output/all
uv run --locked python -m tools.compare_os1 output/all
```

| [Recorded output](results/all_cameras.json) | Measurement |
|---|---:|
| Native images | 4 × 320 × 180 |
| Final native image and lidar timestamp | 1.500 s |
| Valid masked native lidar returns | 36,100 |
| Median native range | 5.529 m |
| Complete photometric image sets | 2 |
| Final I/F and ray-traced cloud timestamp | 1.065 s |
| SCM surface updates | 2 |

All four final native images contained nonblack pixels. All four final I/F images had finite values and nonzero contrast. The native and photometric streams finish at different times. Use the recorded pose when comparing their geometry.

### OS1 geometry and range comparison

The [sensor definition](../lunar_sim/rover.py) specifies a 22.5° downward mount, 128 uniform elevations from −22° through +22° and 1,024 azimuths starting forward with no duplicated endpoint. The 10 Hz profile spans 0.5–170 m. Ray intersections with the rectangular mast opening admit **38,484 of 131,072** directions. The masked Gazebo cloud and the Embree cloud preserve the organized sensor-frame XYZ grid, with invalid entries set to NaN.

The [comparison tool](../tools/compare_os1.py) recast the native scan at 1.500 s with a head pose sampled within 1 ms. The pose combines the rover's world transform, head joint pose and fixed sensor offset. The recast reconstructs the terrain window at the recorded base position and restores the SCM surface and stone poses.

The native scan and recast both hit a surface on **36,049 rays**. Another 51 rays returned only in Gazebo and 16 only in Embree. The table includes matched rays only and bins them by Embree range. See the [range statistics](results/os1_comparison.json) for full precision.

| Reference range | Matched rays | Median absolute difference | 95th percentile | Within 5 cm |
|---|---:|---:|---:|---:|
| 0.5–5 m | 16,171 | 0.72 cm | 2.69 cm | 99.6% |
| 5–10 m | 9,445 | 3.23 cm | 11.65 cm | 68.9% |
| 10–20 m | 6,133 | 10.85 cm | 36.96 cm | 24.9% |
| 20–50 m | 4,076 | 22.04 cm | 64.23 cm | 12.5% |
| 50–170 m | 224 | 28.11 cm | 119.53 cm | 8.5% |
| **Overall** | **36,049** | **1.88 cm** | **32.74 cm** | **68.5%** |

**Range matters.** Nearly all matched rays within 5 m agree to within 5 cm. Beyond 50 m the 95th percentile of the absolute difference reaches 1.20 m. Grazing angles, depth discontinuities, rendering resolution and pose timing could contribute. This experiment does not isolate a cause. Examine the signed range residuals by channel and azimuth before using these data to assess a navigation algorithm.

```bash
uv run --locked python - <<'PYTHON'
import numpy as np

with np.load("output/all/os1_residuals.npz") as scan:
    delta = scan["gazebo_minus_reference_m"]
    far = scan["matched"] & (scan["reference_m"] >= 50)
    rows, cols = np.nonzero(far & (np.abs(delta) > 1.0))
    print("Matched far beams", int(far.sum()))
    print("Channel, azimuth column, signed error in m")
    print(np.column_stack((rows, cols, delta[rows, cols])))
PYTHON
```

### Files and coordinate conventions

- `uv run --locked lunar snapshot` writes `os1.npz`, per-camera NPZ files and one preview per selected model. `range_m` is radial depth. `world_from_camera` maps forward-left-up camera coordinates into east-north-up world coordinates. `world_from_optical` maps the ROS optical convention of right-down-forward. The first coordinate of each array is the row, from the top of the image.
- `uv run --locked lunar run --record` saves the latest native RGB sample as `*_ogre.png`, the ray-traced grayscale sample as `*_live.png` and linear I/F as `*_if.npy`. `os1_live.npz` uses the photometric pose. `os1_gazebo.npz` stores the native masked scan, pose and timestamps. The recast uses `rock_names` and `rock_poses` to restore active stone transforms from the nearest pose sample and the last observed poses of visible parked stones. Check `run.json` before using samples together.
- `scene.json` records absolute paths to the run directory and DEM cache. Keep these paths available while recasting the scan. Use a new directory when changing the site, seed or soil mode.

## Motion, contact and terrain streaming

The [three matched 18 s drives](soil.md#mons-mouton-traverse) use the same fast mesh, terrain seed, heading and rim speed. All three cross the 8 m terrain boundary once. The [downloadable logs](results/soil-traverse.zip) include wheel forces for both soft-contact models and a snapshot of the SCM ruts. For a live check, run the following command and inspect `output/ci/<model>/motion.csv`.

```bash
uv run --locked python -m tools.ci_smoke drive
```

| Contact model | Base x at 5 s | Last timestamp | Final base x | Window rolls |
|---|---:|---:|---:|---:|
| Rigid | 3.828 m | 18.005 s | 15.047 m | 1 |
| Bekker–Wong | 3.206 m | 18.000 s | 13.649 m | 1 |
| SCM | 3.589 m | 18.008 s | 14.568 m | 1 |

The 5 s sample uses linear interpolation of `motion.csv`. The final x coordinate gives the eastward position at the last logged pose, which can occur slightly after 18 s. The terramechanics comparison interpolates each trajectory to exactly 18 s. See the [contact tests](soil.md#tests-and-measured-cost) for flat-ground checks and the cost of each soil solver.

## Rock contact test

The [Jetty fixture](../tools/rock_contact.py) exercises contact independently of the suspension and drive controller. It replaces the elevation field with a level patch and uses the simulator's rock generator and world exporter. Three vertically guided 18 kg cylinders match the rover's 26 cm wheel radius and 32 cm width. Each drops from an axle height of 1.5 m under lunar gravity for three simulated seconds.

| Target | CI check |
|---|---|
| Loose 22 cm stone, hit off centre | Horizontal displacement exceeds 15 mm. |
| Second 22 cm stone, untouched | Vertical drift stays below 20 mm. |
| Fixed 1 m boulder | The wheel descends and stays above 0.5 m, clear of the bare ground. |
| Bare terrain | The rigid wheel settles at one radius above ground. With SCM masks and the soil plugin deliberately absent, the wheel passes through the stone support surface. |

In the [measured Jetty run](https://github.com/PastorD/lunar-gazebo/actions/runs/52947217399/job/163927667393), the off-centre hit pushed the stone **17.68 cm** along the east axis. The other stone settled only **0.52 mm** vertically. The wheel over the fixed boulder reached a minimum axle height of **92.51 cm**, compared with **26.00 cm** on bare rigid ground. Both contact masks gave the same rock measurements to the precision shown. Those numbers describe this drop geometry and do not predict how far a driven wheel will push a stone.

The last check isolates the collision filter. The regular drive tests exercise the soft-soil plugin with all six wheels. Run the fixture separately on a Jetty installation with the same Python bindings used for `lunar run`.

```bash
uv run --locked python -m tools.ci_smoke rocks
```

The `tools.ci_smoke drive` command also runs both drop cases. Inspect `output/ci/rocks/rigid.json` and `output/ci/rocks/scm.json` for measured displacements and axle heights. [Offline tests](../tests/test_rocks.py) cover placement across a tile edge, inertia, contact masks, moving sensor geometry and revisiting a displaced stone.

## ROS 2 command check

The hosted Jazzy test started the rover at rest. A ROS 2 CLI publisher sent 1.1 rad/s to the wheel command relay at 10 Hz. With Bekker–Wong enabled, the final base position was 2.041 m east and 0.009 m south at 8.003 s. This verifies that a wheel command crosses the ROS-to-Gazebo boundary and produces motion. See the [command guide](ros2.md) for reproduction and the separate Lyrical sensor bridge.

## Test suite

Cache the south-polar and Mons Mouton grids to enable the real-data tests. The remaining checks can run without fetching NASA products. The compute shader tests require an EGL implementation with desktop OpenGL 4.3. CTest uses the configured CMake build directory.

```bash
export LUNAR_DEM_CACHE="$HOME/.cache/lunar-gazebo"
for site in pole mouton; do
  uv run --locked lunar snapshot --site "$site" --quality fast --width 96 \
    --cache "$LUNAR_DEM_CACHE" --cameras left --out "output/$site"
done
uv run --locked python -m pytest -q
uv run --locked ctest --test-dir build --output-on-failure
```

## Interpretation and limits

- **Sensor geometry.** The range comparison checks agreement between two methods using the same terrain. Physical OS1 accuracy also depends on individual beam calibration, motion distortion, beam divergence, reflectance, packet timing and noise. The simulated lidar omits these effects and multiple returns.
- **Optical response.** Native cameras include objects rendered by Gazebo. The separate photometry pass sees terrain and rocks. The [Pragyan image comparison](terrain.md#surface-appearance-and-checks-against-real-images) checks foreground contrast, with no absolute camera calibration.
- **Mobility.** These short runs include suspension settling and a cleared launch area. The wheels use idealized speed control. Live SCM runs show permanent deformation in the viewport and both camera paths. See the [crater crossing and depth checks](soil.md#when-a-wheel-crosses-a-crater). Predicting drawbar pull or slip requires independent soil and wheel experiments.
- **Runtime.** These headless tests exercise the server and sensor paths. They cannot establish interactive frame rates on a desktop or physical GPU throughput.
