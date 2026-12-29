# PROMISE test results and reproduction

These checks exercised the Jetty 10.8.0 server, DART physics, EGL software rendering, Gazebo Transport and the [PROMISE 181ec50](https://github.com/PastorD/promise-rover-models/tree/181ec50ed5e2011c8b79cd304f948502c4434f7c) six-wheel model. They ran headlessly with isolated Ubuntu Noble Gazebo packages under Linux, Python 3.12 and loopback Zenoh. The desktop GUI, hardware GPU performance, ROS bridges and physical instruments were outside this test. Numbers are from individual runs. The live controller and render workers sample different clocks, so results vary slightly.

## Reproduce the cover image

From the checkout after [installation](../README.md#install-on-ubuntu-2404-x86-64), use the default Mons Mouton site, seed 42, solar hour 14 and season 270°.

```bash
lunar snapshot --quality fine --width 736 --disc-samples 7 --aa 2 \
  --cameras left --model hapke --out output/cover
```

This generated the [cover PNG](images/mouton-hapke.png). The ray tracer uses the head at its initial URDF pose, before suspension settling. The 80 km horizon profile had full coverage, with an azimuth of 329.86° toward the Sun, a 0.838° ridge at 115 m on that bearing, and the Sun at 5.505°. The 5 m grid gave 6,417.531 m at the origin, agreeing to 1 mm with the MoonFall sampling convention. This is a data alignment check. The centimetre-scale surface is synthetic.

## Sensors at Mons Mouton

Run the following commands with a fresh output directory for each case.

```bash
lunar run --headless --quality standard --soil scm --width 1280 --cameras stereo \
  --record --disc-samples 3 --until 1.2 --out output/stereo
python -m tools.compare_os1 output/stereo
lunar run --headless --quality fast --soil scm --width 320 --cameras all \
  --speed 0.18 --record --disc-samples 3 --until 1.2 --out output/all
```

| Check | Observation |
|---|---|
| [Native stereo](results/stereo.json) | Both 1280 × 720 images arrived at 1.2 s, with 443,734 and 444,439 nonblack pixels. |
| [All four cameras](results/all_cameras.json) | Four nonblack 320 × 180 native images plus four finite, nonconstant Hapke channels on the moving rover. Two complete photometric sets were produced. |
| Time alignment | The last four-camera photometric exposure and its Embree cloud shared stamp 1.126 s, with 35,883 valid ray returns. The native scan at 1.2 s had 35,905 valid returns. |
| Independent rendering | The optional integration test checked the 0.4 m stereo baseline, nonidentical left and right views, all six models, sky mask, central-ray depth and the aperture. |
| Rigid contact path | A separate 1.5 s run with four cameras, 0.18 m/s and `lroc4` produced 35,927 valid native ranges after masking. |

### OS1 Rev 8

The [upstream profile](https://github.com/PastorD/promise-rover-models/blob/181ec50ed5e2011c8b79cd304f948502c4434f7c/ros2/promise_description/config/os1_rev8_profile.json) defines a 22.5° downward mount, 0.0402 m internal offset, 128 uniform elevations from −22° through +22°, and 1,024 azimuths starting forward with no duplicated endpoint. The mast aperture passes **38,171 of 131,072** directions. The geometric range limits are 0.5–170 m. Both cloud paths retain organized sensor-frame XYZ, with invalid entries set to NaN. No individual serial-number calibration, motion distortion, beam divergence, reflectance-dependent detection, multiple returns, packet timing or range noise is included.

For the stationary stereo run the comparison tool recast the native scan against the same terrain with Embree. It used the nearest recorded world head pose within 1 ms. The GPU scan had 35,905 finite returns after masking and the recast had 35,880. There were 43 GPU-only and 18 Embree-only returns. The table uses **only beams with a hit in both**. See [machine-readable results](results/os1_comparison.json).

| Embree range | Matched rays | Median absolute difference | 95th percentile | Within 5 cm |
|---|---:|---:|---:|---:|
| 0.5–5 m | 17,468 | 0.78 cm | 2.69 cm | 99.4% |
| 5–10 m | 9,697 | 3.26 cm | 11.32 cm | 69.5% |
| 10–20 m | 4,421 | 11.70 cm | 40.03 cm | 22.6% |
| 20–50 m | 3,969 | 18.11 cm | 66.93 cm | 14.1% |
| 50–170 m | 307 | 51.31 cm | 629.70 cm | 5.5% |
| **Overall** | **35,862** | **1.67 cm** | **31.31 cm** | **71.6%** |

Agreement falls substantially with distance. Grazing angles, depth discontinuities, GPU sampling and the small pose offset can affect this comparison. The test does not isolate a cause or measure physical OS1 accuracy. Review `os1_residuals.npz` for signed per-beam differences, the match mask and the aperture. For long-range terrain geometry studies use `/lunar/os1/points` as a reference and compare both outputs.

### Files and coordinate conventions

- `lunar snapshot` writes `os1.npz`, per-camera NPZ files and one preview per selected model. `range_m` is radial depth. `world_from_camera` maps forward-left-up camera coordinates into east-north-up world coordinates. `world_from_optical` maps the ROS optical convention of right-down-forward. The first coordinate of each array is the row, from the top of the image.
- `lunar run --record` writes the latest native RGB sample as `*_ogre.png`, the ray-traced grayscale sample as `*_live.png` and linear I/F as `*_if.npy`. `os1_live.npz` uses the photometric pose. `os1_gazebo.npz` stores the native masked scan, pose and timestamps. Native and ray samples can differ by an entire exposure interval or more. Check `run.json` before using samples together.
- Gazebo's scan pose can be parent-relative. The recorder composes the rover's world pose, head link pose and fixed sensor transform. The recast uses the base position to select the terrain window. Run the comparison before moving the original PROMISE tree or cache since `scene.json` records absolute paths.

## Motion, contact and terrain streaming

```bash
for mode in rigid bekker-wong scm; do
  lunar run --headless --physics-only --soil "$mode" --quality fast \
    --speed 0.30 --until 5 --out "output/drive-$mode"
done
lunar run --headless --physics-only --soil scm --quality fast \
  --speed 0.86 --until 18 --out output/roll-scm
lunar run --headless --physics-only --soil bekker-wong --quality fast \
  --speed 0.86 --until 30 --out output/roll-bw
```

| Mode | Commanded rim speed | Run time in simulation | Final base x | Window replacements |
|---|---:|---:|---:|---|
| Rigid | 0.30 m/s | 5 s | 1.413 m | None |
| Bekker–Wong | 0.30 m/s | 5 s | 1.302 m | None |
| SCM | 0.30 m/s | 5 s | 1.340 m | None |
| SCM | 0.86 m/s | 18 s | 14.002 m | 18 models exchanged near 8 m |
| Bekker–Wong | 0.86 m/s | 30 s | 21.855 m | 18 near 8 m, then 19 near 16 m including the regional mesh |

These are measured displacements, including settling time and the cleared spawn area. They demonstrate continued motion through streamed geometry. They do not establish wheel-slip fidelity. The [contact tests](soil.md#tests-and-measured-cost) use separate flat initial conditions, force and rocker checks, and prescribed wheel benchmarks. Test rates for this scene include startup, real-time pacing and pauses. Use the contact-only benchmark to isolate solver cost.

## Test suite

The three CTest cases covered contact mechanics, a Gazebo wheel drop with rocker response, and six-wheel PROMISE driving. The Python suite passed 53 checks with both opt-in data tests enabled. The ordinary offline run skips the two that require cached NASA products. Populate their inputs as follows.

```bash
export PROMISE_ROOT="$PWD/../promise-rover-models"
export LUNAR_DEM_CACHE="$HOME/.cache/lunar-gazebo"
lunar snapshot --site pole --quality fast --width 96 --cameras left --out output/pole
lunar snapshot --site mouton --quality fast --width 96 --cameras left --out output/mouton
python -m pytest -q
ctest --test-dir build --output-on-failure
```

For the independent texture check, see [Pragyan image statistics](terrain.md#surface-appearance-and-checks-against-real-images). It compares foreground contrast in two images with a reference material swatch. Testing calibrated camera response or predicting trafficability would require additional measurements.
