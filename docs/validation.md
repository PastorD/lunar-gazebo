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

## Where native code helps

The standard CMake build includes [a C++17 OBJ writer](../soil/ObjWriter.cc). It formats terrain and rock geometry for Gazebo, including deformed SCM pages. It leaves mesh resolution, contact forces, UVs and vertex normals unchanged. Python still generates the terrain. Wheel contact already runs in the C++ soil plugin.

The default `LUNAR_OBJ_WRITER=auto` looks for `build/soil/libLunarObj.so` in a checkout or `lib/libLunarObj.so` in a ROS installation. Python-only installations work without a compiler. Set `python` to force the reference implementation or `native` to require the library. Restart the process after changing this variable. A file write error always propagates.

To isolate the writer on your computer, build in Release mode and run the same checkout twice. Use a fresh output directory for each run. The report lists the writer, delivered sensor rates and terrain updates.

```bash
for writer in python native; do
  LUNAR_OBJ_WRITER="$writer" uv run --locked python -m tools.benchmark_sim \
    --profile full --soil scm --quality fast --cameras stereo --width 480 \
    --photo-hz 2 --warmup 1 --duration 3 --repeat 5 --out "output/mesh-$writer"
done
```

### Moving rover

The [ten trial records, SCM replay and shader measurements](results/drive-optimization.json) compare [the reference checkout](https://github.com/PastorD/lunar-gazebo/commit/cdb20dd1d901e8e66c9b1283161eec041fb03f14) with the combined writer and sensor changes. Each trial started a fresh Jetty 10.8.0 server on a shared AMD EPYC 9V74 VM with nine logical CPUs and Mesa llvmpipe. The workload used Mons Mouton (PGDA 104, A310), seed 42, fast terrain, SCM, 480 × 270 stereo and OS1. The native streams targeted 10 Hz. The CPU Hapke pair and geometric scan targeted 2 Hz.

Each 0.8 m/s command covered 2.27 m during the three measured simulation seconds following one second of warmup. Every drive refreshed the tracks 15 times. None crossed a rolling-window boundary. The table gives medians of five runs per version. Stage times cover the measured interval and overlap across threads. Setup is separate.

| Metric | Reference | Optimized |
|---|---:|---:|
| Real-time factor | 0.0552× | 0.0633× |
| Wall time (min–max) | 54.36 s (47.60–65.77) | 47.36 s (43.16–58.39) |
| Setup | 13.09 s | 11.24 s |
| Native render pass | 41.15 s | 38.80 s |
| Terrain build and export | 8.48 s | 3.98 s |
| Camera materials | 9.46 s | 5.63 s |
| Photometric shading | 1.34 s | 1.45 s |
| Native OS1 masking | 0.94 s | 0.65 s |
| Geometric OS1 scan | 1.99 s | 2.56 s |
| Soil plugin | 2.85 s | 2.37 s |

Median RTF increased **14.7%**. The first two reference trials overlapped with separate CPU measurements. Using only the last three trials of each version yields **9.4%**. The time ranges overlap, so the exact gain is uncertain. Every drive delivered six complete photometric sets. Native streams delivered 28–31 messages per stream before and 27–31 after. Two trials in each group had a rate warning. Native software rendering remained the largest measured stage.

### Identical SCM inputs

The first reference drive produced 15 deformation snapshots at approximately 0.2 s intervals on the 2 cm soil grid. Two independent surface histories replayed these snapshots at a fixed window origin, alternating which writer went first. Each timer covers the same `Scene.update` call including reading the cells, rebuilding deformed surfaces and writing the meshes. It excludes Gazebo, sensor rendering and file comparison.

| Writer | Median update | Middle 50% | Total for 15 updates |
|---|---:|---:|---:|
| Python | 198.2 ms | 159.1–264.5 ms | 3.514 s |
| C++ | 76.3 ms | 61.7–97.8 ms | 1.496 s |

The median update was **2.60× faster**. C++ won 14 of 15 pairs. All 260 OBJ files (40,424,968 bytes) matched byte for byte. [Writer tests](../tests/test_obj_writer.py) also cover empty meshes, noncontiguous arrays, optional material headers and invalid input.

### Camera and OS1

The camera now selects valid hit attributes once and reuses pixel indices for each mesh. The OS1 asks Embree only for the nearest range and carries the current distance limit across terrain, fixed rocks and moving rocks. The [range test](../tests/test_rocks.py) checks every admitted beam against the full intersection query after moving a stone. Native Gazebo ranges are read directly into a NumPy array with a known sample count.

The geometric scan timer increased during the full drives. To isolate the query, repeated scans used the same pose and deformed scene in alternating order. Distances and XYZ matched exactly. Reusing the scene, distance-only scans were faster in 61 of 80 pairs (median 32.3 ms versus 36.1 ms). On the first scan of a fresh scene they won only 6 of 16 pairs. SCM refreshes can invalidate the scene between exposures. The Python change helps repeated queries, with no established speedup on a changing scene.

The table gives median wall milliseconds for an entire warm left Hapke frame over 12 rounds, rotating the order of the variants. Both scenes use the front chassis mount at Mons Mouton. The first uses seed 43 and yaw 68°. The second uses seed 42, yaw 0° and a recorded deformation snapshot. The final column adds a prototype C++ trilinear texture filter to the optimized NumPy path.

| Scene | Pixels | Original NumPy | Optimized NumPy | With C++ filter |
|---|---:|---:|---:|---:|
| Initial terrain | 320 × 180 | 369 | 335 | 373 |
| Initial terrain | 640 × 360 | 1,093 | 887 | 920 |
| Initial terrain | 896 × 504 | 1,862 | 1,609 | 1,496 |
| Wheel tracks | 480 × 270 | 538 | 425 | 397 |
| Wheel tracks | 640 × 360 | 912 | 830 | 696 |
| Wheel tracks | 896 × 504 | 1,565 | 1,558 | 1,339 |

Replaying the texture lookups alone for 209,702 samples took 316 ms in NumPy and 65 ms in C++. Across complete frames the extra C++ filter ranged from 11% slower to 16% faster with overlapping timing spreads. The simulator keeps NumPy filtering to avoid a second implementation for a view-dependent gain. The two scenes ran under different CPU scheduling conditions. Compare columns within a row. The [camera measurements](results/camera-measurements.json) include individual timings and numerical checks.

### GPU assessment

The [OpenGL compute path](photometry.md#cpu-and-opengl-compute) already covers all six photometric laws. This computer had only Mesa llvmpipe. In nine warm trials with 65,536 samples, median Hapke shading took 23.79 ms with NumPy and 4.53 ms with software OpenGL including transfers. The maximum absolute I/F difference across all six models was below 0.000004. Both paths here ran on the CPU. These timings exclude visibility, texture sampling and native Gazebo rendering.

On a physical GPU, run the shader benchmark without `--allow-software` and compare the same full drive using `--backend cpu` and `--backend gpu`. The latter requires a hardware renderer. Judge any gain by the delivered sensor rates and RTF as well as the shader time.

```bash
uv run --locked python -m tools.benchmark_photo --samples 65536 --repeat 9 \
  --output output/hardware.json
```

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
