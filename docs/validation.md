# Validation and reproduction

These runs used the built-in six-wheel rocker–bogie rover at Mons Mouton, with Gazebo Jetty 10.8.0, DART physics, EGL software rendering, Python 3.12 and Gazebo Transport through loopback Zenoh. The headless server used Ubuntu Noble packages on Linux. All times in the sensor and motion tables are simulation seconds. Asynchronous workers can finish on slightly different frames when the tests are repeated.

## Reproduce the cover image

The [Mons Mouton view](images/mouton-hapke.png) uses [PGDA Product 104, region A310](terrain.md#site-selection-and-measured-elevation) and [cubic interpolation](terrain.md#projection-interpolation-and-curvature). The first command renders this frame. The second regenerates all gallery sites.

```bash
uv run --locked lunar snapshot --site mouton --quality fine --width 896 \
  --disc-samples 5 --aa 2 --pitch 10 --yaw 0 --hour 14 --season 270 \
  --seed 42 --cameras left --model hapke --out output/cover
uv run --locked python -m tools.gallery --out output/gallery
```

The left camera looks east with 10° downward pitch. The [gallery script](../tools/gallery.py) records the view, illumination, seed and DEM source grid of each scene in `gallery.json`. All images use the initial head pose before suspension settling. Regional elevations are measured. Individual nearby rocks and small craters are synthetic.

At Mons Mouton the Sun is 5.505° above horizontal at azimuth 329.86° for this exposure. All three runs had complete 80 km horizon coverage. Compare `datum_m`, `ridge_deg` and `ridge_range_m` in the generated `scene.json` with the last row. The ridge is the highest point in angular elevation toward the Sun from 2 m above the site.

| Elevation source and sampling | Origin height, m | Ridge angle | Ridge range, m |
|---|---:|---:|---:|
| [Product 78, bilinear](https://github.com/PastorD/lunar-gazebo/tree/cec93d008a67f617b4ad6b66517fe58a16c2303c) | 6,417.531 | 0.838° | 115 |
| [Product 78, cubic](https://github.com/PastorD/lunar-gazebo/tree/bf91fb2cd3cf962e525df15aff187410066048f0) | 6,417.580 | 0.813° | 115 |
| Product 104, cubic | 6,417.352 | 1.093° | 110 |

### Replaying the same camera path

For a separate A/B check, we held the 107.65 m horizontal path and timestamps of the first Mons Mouton traverse fixed. The original [collector settings](https://github.com/PastorD/lunar-gazebo/blob/bf91fb2cd3cf962e525df15aff187410066048f0/configs/trajectories.toml) use terrain seed 18, waypoint seed 42, solar hour 14 and season 270°. The original cubic Product 78 renderer reproduced the recorded 111 left-camera images exactly.

At the 2,214 recorded horizontal positions, Product 104 minus Product 78 elevations ranged from −0.782 to +0.814 m relative to the same lunar radius. The mean absolute change was 0.383 m. Refitting the suspension to Product 104 changes the camera height and attitude. The peak smoothed route slope changed from 13.79° to 13.16° and the path still passed the rock and crater checks. These are differences between reconstructions. They do not measure error against ground truth.

## Sensors at Mons Mouton

The sensor and streaming measurements below used the [bilinear Product 78 build](https://github.com/PastorD/lunar-gazebo/tree/cec93d008a67f617b4ad6b66517fe58a16c2303c). Run each experiment in a fresh directory for Product 104. Changes in slope can shift shadows, ranges and wheel paths. Both sensor runs use a three-sample solar disk and the Hapke reflectance model. The first uses NumPy for I/F, and the second exercises the OpenGL compute path. The choice of photometry backend leaves the native Gazebo cameras and lidar unchanged.

```bash
uv run --locked lunar run --headless --site mouton --quality standard --soil scm \
  --backend cpu --width 1280 --cameras stereo --record --disc-samples 3 \
  --until 1.2 --out output/stereo
uv run --locked python -m tools.compare_os1 output/stereo
LIBGL_ALWAYS_SOFTWARE=1 uv run --locked lunar run --headless --site mouton \
  --quality fast --soil scm --backend gl --width 320 --cameras all \
  --speed 0.18 --record --disc-samples 3 --until 1.4 --out output/all
```

| Measurement | [Stationary stereo](results/stereo.json) | [Moving, all cameras](results/all_cameras.json) |
|---|---:|---:|
| Native images | 2 × 1280 × 720 | 4 × 320 × 180 |
| Final native image and lidar timestamp | 1.200 s | 1.400 s |
| Valid masked native lidar returns | 36,153 | 36,135 |
| Median native range | 5.807 m | 5.821 m |
| Complete photometric image sets | 2 | 2 |
| Final I/F and ray-traced cloud timestamp | 1.125 s | 1.098 s |
| Valid returns in that ray-traced cloud | 36,131 | 36,122 |

All native frames contained nonblack pixels. All six final I/F images across the two runs had finite values and nonzero contrast. The moving run used Mesa llvmpipe. See the [benchmark and device checks](photometry.md#measured-shading-cost) for individual model timings and numerical comparisons. This pair of sensor runs uses different cameras, terrain and resolutions, so their durations cannot measure the speed of one backend relative to the other.

### OS1 geometry and range comparison

The [sensor definition](../lunar_sim/rover.py) specifies a 22.5° downward mount, 128 uniform elevations from −22° through +22° and 1,024 azimuths starting forward with no duplicated endpoint. The 10 Hz profile spans 0.5–170 m. Ray intersections with the rectangular mast opening admit **38,484 of 131,072** directions. The masked Gazebo cloud and the Embree cloud preserve the organized sensor-frame XYZ grid, with invalid entries set to NaN.

The [comparison tool](../tools/compare_os1.py) recast the native scan at 1.200 s using the recorded head pose at 1.199 s. This avoids comparing the native ranges directly with an earlier photometric exposure. The pose combines the rover's world transform, head joint pose and fixed sensor offset. The terrain window was reconstructed at the recorded base position.

The native scan and recast both hit a surface on **36,114 rays**. Another 39 rays returned only in Gazebo and 17 only in Embree. The table includes matched rays only and bins them by Embree range. See the [original range statistics](results/os1_comparison.json) for full precision.

| Reference range | Matched rays | Median absolute difference | 95th percentile | Within 5 cm |
|---|---:|---:|---:|---:|
| 0.5–5 m | 15,241 | 0.77 cm | 2.56 cm | 99.7% |
| 5–10 m | 9,997 | 3.03 cm | 10.59 cm | 71.1% |
| 10–20 m | 5,297 | 11.34 cm | 41.10 cm | 24.0% |
| 20–50 m | 5,259 | 15.72 cm | 67.62 cm | 17.2% |
| 50–170 m | 320 | 67.06 cm | 26.70 m | 3.4% |
| **Overall** | **36,114** | **2.02 cm** | **33.45 cm** | **67.8%** |

**Long-range discrepancies are substantial.** Among the 320 matched rays beyond 50 m, 17 differed by over 25 m. Grazing angles, depth discontinuities, rendering resolution and pose timing could contribute. This experiment does not isolate a cause. Examine the signed range residuals by channel and azimuth before using these data to assess a navigation algorithm.

```bash
uv run --locked python - <<'PY'
import numpy as np

with np.load("output/stereo/os1_residuals.npz") as scan:
    delta = scan["gazebo_minus_reference_m"]
    far = scan["matched"] & (scan["reference_m"] >= 50)
    rows, cols = np.nonzero(far & (np.abs(delta) > 25))
    print("Matched far beams", int(far.sum()))
    print("Channel, azimuth column, signed error in m")
    print(np.column_stack((rows, cols, delta[rows, cols])))
PY
```

### Files and coordinate conventions

- `uv run --locked lunar snapshot` writes `os1.npz`, per-camera NPZ files and one preview per selected model. `range_m` is radial depth. `world_from_camera` maps forward-left-up camera coordinates into east-north-up world coordinates. `world_from_optical` maps the ROS optical convention of right-down-forward. The first coordinate of each array is the row, from the top of the image.
- `uv run --locked lunar run --record` saves the latest native RGB sample as `*_ogre.png`, the ray-traced grayscale sample as `*_live.png` and linear I/F as `*_if.npy`. `os1_live.npz` uses the photometric pose. `os1_gazebo.npz` stores the native masked scan, pose and timestamps. The recast uses `rock_names` and `rock_poses` to restore active stone transforms from the nearest pose sample and the last observed poses of visible parked stones. Older recordings lack these arrays and use initial placements. Check `run.json` before using samples together.
- `scene.json` records absolute paths to the run directory and DEM cache. Keep these paths available while recasting the scan. Use a new directory when changing the site, seed or soil mode.

## Motion, contact and terrain streaming

For a direct comparison, use the [three matched 18 s drives](soil.md#mons-mouton-traverse). They include the original logs, wheel forces and SCM rut map.

The separate streaming tests below held the fast mesh, terrain seed, heading and rim speed fixed. Their different stop times let the soft-contact runs cross one or two terrain boundaries. Compare the shared 5 s sample when checking motion across these runs.

```bash
for mode in rigid bekker-wong scm; do
  case "$mode" in
    rigid) duration=5 ;;
    bekker-wong) duration=30 ;;
    scm) duration=18 ;;
  esac
  uv run --locked lunar run --headless --physics-only --site mouton \
    --quality fast --soil "$mode" --speed 0.86 --until "$duration" \
    --out "output/drive-$mode"
done
```

| Contact model | Base x at 5 s | Last timestamp | Final base x | Window replacements |
|---|---:|---:|---:|---|
| Rigid | 3.796 m | 5.006 s | 3.801 m | None |
| Bekker–Wong | 3.131 m | 30.005 s | 21.562 m | 18 models near 8 m, then 19 near 16 m |
| SCM | 3.414 m | 18.008 s | 14.042 m | 18 models near 8 m |

The common 5 s sample uses linear interpolation of `motion.csv`. The final x coordinate is the eastward position relative to the launch point. The last logged pose can be slightly later than the requested stop time. Both soft-contact runs continued driving after the simulator exchanged terrain models. See the [contact tests](soil.md#tests-and-measured-cost) for the separate flat-ground checks and the cost of each soil solver.

## Rock contact test

The [Jetty fixture](../tools/rock_contact.py) exercises contact independently of the suspension and drive controller. It replaces the elevation field with a level patch and uses the simulator's rock generator and world exporter. Three vertically guided 18 kg cylinders match the rover's 26 cm wheel radius and 32 cm width. Each drops from an axle height of 1.5 m under lunar gravity for three simulated seconds.

| Target | CI check |
|---|---|
| Loose 22 cm stone, hit off centre | Horizontal displacement exceeds 15 mm. |
| Second 22 cm stone, untouched | Vertical drift stays below 20 mm. |
| Fixed 1 m boulder | The wheel descends and stays above 0.5 m, clear of the bare ground. |
| Bare terrain | The rigid wheel settles at one radius above ground. With SCM masks and the soil plugin deliberately absent, the wheel passes through the stone support surface. |

In the [measured Jetty run](https://github.com/PastorD/lunar-gazebo/actions/runs/52571439492/job/162664299309), the off-centre hit pushed the stone **17.68 cm** along the east axis. The other stone settled only **0.52 mm** vertically. The wheel over the fixed boulder reached a minimum axle height of **92.51 cm**, compared with **26.00 cm** on bare rigid ground. Both contact masks gave the same rock measurements to the precision shown. Those numbers describe this drop geometry and do not predict how far a driven wheel will push a stone.

The last check isolates the collision filter. The regular drive tests exercise the soft-soil plugin with all six wheels. Run the fixture separately on a Jetty installation with the same Python bindings used for `lunar run`.

```bash
uv run --locked python -m tools.ci_smoke rocks
```

The `drive` CI job also runs both drops. Inspect `output/ci/rocks/rigid.json` and `output/ci/rocks/scm.json` for measured displacements and axle heights. [Offline tests](../tests/test_rocks.py) cover placement across a tile edge, inertia, contact masks, moving sensor geometry and revisiting a displaced stone.

## ROS 2 command check

The hosted Jazzy test started the rover at rest. A ROS 2 CLI publisher sent 1.1 rad/s to the wheel command relay at 10 Hz. With Bekker–Wong enabled, the final base position was 2.014 m east and 0.024 m south at 8.011 s. This verifies that a wheel command crosses the ROS-to-Gazebo boundary and produces motion. See the [command guide](ros2.md) for reproduction and the separate Lyrical sensor bridge.

## Test suite

Cache the south-polar and Mons Mouton grids to enable the real-data tests. The remaining checks can run without fetching NASA products. The compute shader tests require an EGL implementation with desktop OpenGL 4.3. CTest uses the configured CMake build directory.

```bash
export LUNAR_DEM_CACHE="$HOME/.cache/lunar-gazebo"
for site in pole mouton; do
  uv run --locked lunar snapshot --site "$site" --quality fast --width 96 \
    --cache "$LUNAR_DEM_CACHE" --cameras left --out "output/$site"
done
uv run --locked python -m pytest -q
ctest --test-dir build --output-on-failure
```

## Interpretation and limits

- **Sensor geometry.** The range comparison checks agreement between two methods using the same terrain. Physical OS1 accuracy also depends on individual beam calibration, motion distortion, beam divergence, reflectance, packet timing and noise. The simulated lidar omits these effects and multiple returns.
- **Optical response.** Native cameras include objects rendered by Gazebo. The separate photometry pass sees terrain and rocks. The [Pragyan image comparison](terrain.md#surface-appearance-and-checks-against-real-images) checks foreground contrast, with no absolute camera calibration.
- **Mobility.** These short runs include suspension settling and a cleared launch area. The wheels use idealized speed control. Live SCM runs show permanent deformation in the viewport and both camera paths. See the [crater crossing and depth checks](soil.md#when-a-wheel-crosses-a-crater). Predicting drawbar pull or slip requires independent soil and wheel experiments.
- **Runtime.** These headless tests exercise the server and sensor paths. They cannot establish interactive frame rates on a desktop or physical GPU throughput.
