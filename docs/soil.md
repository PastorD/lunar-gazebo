# Wheel–regolith interaction

[![Rigid mesh contact, Bekker–Wong arc integration and SCM soil cells. Bars compare eastward progress after 18 seconds in the archived Mons Mouton runs.](images/module-soil.svg)](images/module-soil.svg)

Choose `rigid` for sensor and navigation work, `bekker-wong` for large slip or slope sweeps and `scm` for repeated passes over the same soil. The more expensive modes add physical effects. Their predictive accuracy still depends on soil measurements and wheel geometry.

| Mode | Wheel–regolith contact | Soil state left behind | Important limits |
|---|---|---|---|
| `rigid` | Native Gazebo contacts on terrain and rocks | None | No soil yield or traction history. Dense collision meshes can still be expensive. |
| `bekker-wong` | Pressure and shear integrated over a circular arc on the local tangent plane | None | Spatially uniform contact across wheel width. Sharp steps, large camber and previous tracks are unresolved. |
| `scm` | Soil Contact Model on a sparse world grid under each finite cylinder | Plastic sinkage and local shear history | Revisit tracks with any wheel on the same rover. Grid spacing affects force ripple, cost and memory. |

All three modes use Gazebo contacts for [loose and embedded rocks](terrain.md#rock-contact-and-motion). A displaced stone keeps its changed pose independently of the regolith model.

## Visible tire tracks

Run the rover in reverse so its forward cameras look back along the tracks. After [building the plugins](#using-the-gazebo-systems), use the following command. Leave out `--headless` to see the same surface in the Gazebo viewport.

```bash
uv run --locked lunar run --site mouton --quality fast --soil scm \
  --speed -0.85 --pitch 28 --cameras left --rock-shadows ground --headless --record \
  --until 8 --out output/rover-reverse
```

The initial head pitch is 28° down. Open `stereo_left_ogre.png` for the native camera and `stereo_left_live.png` for the photometric camera. Their topics are `/rover/stereo_left` and `/lunar/stereo_left/image`. The two cameras run at different rates. Check `run.json` for exposure times and the number of surface updates.

The rover reversed 6.70 m west during an eight-second Jetty drive on the Product 104 Mons Mouton terrain. The bridge applied 38 surface updates. The native image comes from the last camera message. The Hapke image uses the saved 7.248 s head pose with the recorded terrain and stone state from the final scan. It uses [ground shadows](photometry.md#rock-shadows) to keep rocks dark where the underlying slope is shadowed.

| Native camera at 8.00 s | Hapke replay at 7.25 s |
|---|---|
| [![Gazebo rover camera looking along two tracks on Mons Mouton.](images/scm-mouton-ogre.png)](images/scm-mouton-ogre.png) | [![Photometric rover camera looking along two tracks on Mons Mouton.](images/scm-mouton-hapke.png)](images/scm-mouton-hapke.png) |

### When a wheel crosses a crater

The test wheels move from left to right in these overhead views. The upper tire passes over the bowl. Its track stops where the ground falls out of reach, then starts again on the far side. The lower tire stays loaded.

[![Gazebo Sim viewport showing the interrupted upper tire track and continuous lower track.](images/scm-viewport.jpg)](images/scm-viewport.jpg)

| Gazebo Jetty · OGRE 2 camera | Photometric camera · Hapke |
|---|---|
| [![Upper track breaks across the crater while the lower track stays continuous in the Gazebo sensor.](images/scm-ogre.png)](images/scm-ogre.png) | [![Matching gap in the upper track and a continuous lower track in the Hapke camera.](images/scm-hapke.png)](images/scm-hapke.png) |

**Controlled axle test.** To isolate wheel unloading, the [C++ test](../soil/track_fixture.cc) holds the two wheel centers at 0.245 m while they cross a 2.4 m wide, 0.30 m deep bowl. The wheels have a 0.26 m radius and a 0.32 m width. The test drives them at 1 m/s on a 2 cm grid. A fixed copy of the rover's left camera looks down from 6.25 m. The [camera test](../tools/track_demo.py) first captures undisturbed ground, applies the solver snapshot to the running world and captures both images again.

| Position | Left support | Left permanent depth | Right support | Right permanent depth |
|---|---:|---:|---:|---:|
| 2 m before center | 331.15 N | 11.91 mm | 331.15 N | 11.91 mm |
| Crater center | 0 N | 0 mm | 331.15 N | 11.91 mm |
| 2 m after center | 331.15 N | 11.91 mm | 331.15 N | 11.91 mm |

In the central 1.2 m of the left track, both cameras measured zero mean pixel change. In the corresponding right strip the mean absolute change was 15.57 levels for OGRE and 13.99 for Hapke on an 8-bit scale. Camera range, corrected for view angle, measured 11.91 mm of vertical displacement on the right. [View the measurements](results/scm-camera.json) or reproduce them with `uv run --locked python -m tools.track_demo --native`.

**Free six-wheel test.** In a separate [Gazebo drive](../soil/gazebo_rover.py) at a commanded 0.3 m/s, the front-left tire bridged a smaller 40 cm wide, 12 cm deep bowl. The center remained untouched while the tire edges pressed into the rim. At the same distance the right track was 10.18 mm deep. This test includes suspension motion and weight transfer. A wheel can mark a crater floor if it actually reaches it.

### How the surface updates

Only `scm` keeps permanent soil history. The solver checks each contact cell for positive pressure after damping. A wheel in the air, a separating cell with zero support or purely elastic compression leaves no new depression. Existing ruts remain after the wheel unloads.

The live bridge updates the viewport, native sensors and photometric ray tracer from one field of permanent depths. It divides touched inner tiles into 2 m patches, refines triangles near the footprint and lowers the vertices by the interpolated vertical depth. The same geometry affects shadows, camera ranges and lidar intersections. Depth is shown at its physical scale. For contrast, faces with mean sinkage of at least 2 mm use 85% of the original albedo, dropping to 70% at 8 mm. This tint is an illustrative assumption. It has no effect on forces or range.

The soil solver applies its history to the original ground, so the visual mesh never feeds back into wheel sinkage. Loose rocks keep their rigid support surface. The live bridge briefly pauses physics to exchange changed visuals. Rolling the window preserves tracks in world coordinates. Resetting the simulation clears them. Opening an exported SDF alone omits the live bridge. Headless physics-only runs skip visual updates, and offline trajectory playback has no wheel loads.

## Mons Mouton traverse

The archived drives below predate movable rocks. They used fixed clasts throughout the terrain. A new run can follow a different path after the first wheel–rock contact.

**Rigid contact took the rover farthest east.** After 18 simulated seconds, SCM finished 0.489 m behind rigid contact and 1.050 m ahead of Bekker–Wong. SCM also predicted how much the surface stayed depressed after the wheels passed. These are measurements from [three Gazebo Jetty 10.8.0 runs](https://github.com/PastorD/lunar-gazebo/actions/runs/52519794038) on one terrain realization. They show how model choice affects this drive. Field measurements would be needed to rank physical accuracy.

Each run started the same 865 kg rover facing east on the [Mons Mouton terrain](terrain.md), with no steering corrections. The wheels received a constant **0.86 m/s rim-speed command**. All three used the same NASA LOLA site 20 and regional elevation files, synthetic rocks and craters (seed 42), 2.4 m cleared launch radius, fast terrain mesh, lunar gravity of 1.62 m/s² and 1 ms physics step. Sensors were off. The terrain window moved once in each run, near 8 m east.

### How far did the rover get?

| Contact model | East at 5 s | East at 18 s | North at 18 s | Time from 2 to 10 m east | Mean east speed on that stretch |
|---|---:|---:|---:|---:|---:|
| Rigid | 3.836 m | 14.688 m | 0.520 m | 9.734 s | 0.822 m/s |
| Bekker–Wong | 3.164 m | 13.149 m | 0.369 m | 10.550 s | 0.758 m/s |
| SCM, 2 cm | 3.578 m | 14.199 m | 0.438 m | 9.919 s | 0.807 m/s |

<!-- traverse-plot -->

On the [interactive chart](https://pastord.github.io/lunar-gazebo/soil.html#how-far-did-the-rover-get), move the time slider to inspect each quarter-second. Switch to **Distance behind rim command** to see how the separation developed. At 18 s the commanded rim travel was 15.48 m. Subtracting the base's east coordinate gives a gap of 0.792 m for rigid, 2.331 m for Bekker–Wong and 1.281 m for SCM. Launch settling, climbing, changes in heading, obstacle contact and wheel slip can all contribute. This gap alone cannot measure tire slip.

The table uses linear interpolation between consecutive poses in `motion.csv`. The 2–10 m interval excludes launch and compares the same eastward distance. We divide 8 m by the elapsed time between the base's first crossings of each boundary. Northward drift differs, so the wheels sample slightly different paths. The times measure simulated motion. For wall-clock solver costs, see [tests and measured cost](#tests-and-measured-cost).

### Wheel loads and ruts

The deformable models provided nearly the same **mean vertical support** over the 8 m stretch. SCM's support varied more from sample to sample. Its median wheel intrusion was slightly smaller, yet the upper 5% of its readings began about 2 mm deeper.

| Soil model | Six-wheel samples | Mean vertical support | Standard deviation of support | Median intrusion | 95th percentile intrusion |
|---|---:|---:|---:|---:|---:|
| Bekker–Wong | 209 | 1,337.7 N | 266.8 N | 17.25 mm | 23.37 mm |
| SCM, 2 cm | 197 | 1,341.0 N | 358.6 N | 16.75 mm | 25.36 mm |

- **Vertical support** sums the six world-frame `fz` values at each timestamp in `forces.csv` while the base travelled from 2 to 10 m east. The table gives the sample mean and population standard deviation of these sums at roughly 20 Hz. The rover weighs 1,401.3 N. The soil plugin excludes rigid rock reactions, and the rover can accelerate vertically. Rigid contact uses Gazebo's own solver and supplies no equivalent soil log.
- **Intrusion** pools the six individual wheel readings at every sampled time, including zeros. It includes elastic compression. Bekker–Wong uses a local tangent plane. SCM reports the greatest normal intrusion among compressed grid cells under each wheel. The two definitions differ on uneven ground.

![Permanent SCM rut depths in millimetres along two wheel paths between 2 and 10 m east. Both bend north, with a gap in the left track near 3.1 m and in the right near 8.6 m.](images/scm-tracks.png)

**Only SCM retains permanent ruts.** The last `tracks.csv` snapshot contains 13,545 depressed cells whose centres lie between 2 m inclusive and 10 m exclusive. Across those 2 cm cells, the median permanent vertical depth was **12.06 mm**, the 95th percentile **18.59 mm**, and the deepest cell **28.53 mm**. Undisturbed ground is excluded. The map shows the contact solver's stored terrain after the rear wheels cleared the strip. This archived run had rendering disabled.

The gaps at 3.00–3.26 m on the left and 8.48–8.74 m on the right also appear in the wheel data. All 20 left and 19 right wheel-centre samples in those ranges recorded zero active soil columns. The soil log alone cannot distinguish a wheel supported by a rock from a wheel in the air.

### Running with loose rocks

A [second set of Jetty drives](https://github.com/PastorD/lunar-gazebo/actions/runs/52571439492/job/162664299309) used cubic DEM sampling and the [new rock contacts](terrain.md#rock-contact-and-motion) at the same site, seed and speed. After 18 simulated seconds, the rover was 15.016 m east with rigid contact, 13.435 m with Bekker–Wong and 14.421 m with SCM. The archived chart above retains the original bilinear terrain and embedded stones. Both surface slopes and rock support changed between runs. The difference cannot be attributed to either change alone. The [controlled wheel drop](validation.md#rock-contact-test) isolates the effect of striking a loose stone.

### Reproduce the comparison

Download the [raw simulation logs and scene settings](results/soil-traverse.zip) or [derived measurements and time series](results/soil-traverse.json). The archive contains the original motion logs, configuration and DEM checksums for all three runs, both soft-contact force logs and the SCM track snapshot. To recalculate from the checked-in logs, run the following from the repository root. The optional map uses DejaVu Sans (`fonts-dejavu-core` on Ubuntu).

```bash
uv run --locked python -m zipfile -e docs/results/soil-traverse.zip output/reference
uv run --locked python -m tools.compare_soil output/reference \
  --out output/reference.json --map output/reference.png
```

For fresh runs, [build the Jetty plugins](#using-the-gazebo-systems) first. Both archived comparisons used Product 78 site 20. New runs use [Product 104 region A310](terrain.md#site-selection-and-measured-elevation) and cubic interpolation. The new elevations can change local slopes and wheel paths even at the same seed. The [drive test](../tools/ci_smoke.py) runs in CI and writes one directory per model. The analysis checks the configurations, DEM checksums, time coverage and six-wheel sample groups before comparing them.

```bash
uv run --locked python -m tools.ci_smoke drive
uv run --locked python -m tools.compare_soil output/ci \
  --out output/rerun.json --map output/rerun.png
```

**Repeatability.** A [second CI run](https://github.com/PastorD/lunar-gazebo/actions/runs/52521295889) with the same settings reached 14.706 m east for rigid, 13.163 m for Bekker–Wong and 14.217 m for SCM at 18 s. All three endpoints were within 2 cm of the first run, and the 2–10 m speeds agreed to three decimal places. The [second time series](results/soil-repeat.json) checks repeatability on this terrain. Repeat across seeds, slopes and wheel commands before drawing conclusions about another route.

## Using the Gazebo systems

The [bundled six-wheel rover](../lunar_sim/rover.py) loads `lunar::RockerCoupling` in all three modes. In the soft modes it also loads `lunar::SoilSystem` and passes all six wheel dimensions from its primitive cylinder collisions. Both systems ship in `libLunarSoil.so`. Build from the repository root with Gazebo Jetty development packages installed.

```bash
uv sync --locked
uv run --locked cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build/soil:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
uv run --locked ctest --test-dir build --output-on-failure
```

When adapting another rover, place the soil system inside the model. Include one `wheel` element for each link, with the origin at its center and the axle vector expressed in its link frame. Each wheel can override the top-level `radius`, `width` and `axis`. The plugin computes forces and moments about the link origin in world coordinates and applies them before each physics step through [Gazebo Link::AddWorldWrench](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1Link.html).

```xml
<plugin filename="libLunarSoil.so" name="lunar::SoilSystem">
  <mode>scm</mode>
  <heightmap>/path/to/soil.bin</heightmap>
  <telemetry>/path/to/forces.csv</telemetry>
  <tracks>/path/to/tracks.csv</tracks>
  <deformation>/path/to/deformation.bin</deformation>
  <cell>0.02</cell>
  <wheel radius="0.26" width="0.32" axis="0 1 0">front_left_wheel</wheel>
</plugin>
```

### Filtering rock and regolith contact

In rigid mode, wheels and rocks contact the same terrain triangles. Bekker–Wong and SCM support the wheels through the soil plugin. They retain a separate rigid surface so loose rocks can settle. The exporter uses these SDF `surface/contact/collide_bitmask` values.

| Collision in a soft-soil world | Mask | Contact |
|---|---:|---|
| Rover collision links | 1 | Loose and fixed rocks |
| Terrain `rock_support` | 2 | Rocks |
| Loose stone or embedded boulder | 3 | Both layers |

Use mask 1 on a custom rover's collision geometry in soft modes. The default unfiltered mask allows the wheels to receive both rigid and soft support. Only links listed as wheels receive soil forces. The chassis can penetrate regolith if the rover overturns. A 1 ms physics step is the tested starting point. For lighter wheels, stiffer soil or impact studies, halve the step until results converge. See the [contact fixture](validation.md#rock-contact-test) for a check of both layers.

### Files and the rolling window

- **soil.bin** contains an ASCII header `nx ny x0 y0 spacing` followed by a newline and little-endian float32 world elevations in meters. Samples start at the southwest corner, with x advancing fastest and y increasing between rows. Bilinear interpolation supplies elevation and slope. This raster is undeformed ground. The terrain generator atomically replaces the file when moving the window. The plugin checks its modification time every 0.1 simulated seconds and retains the last valid data after a bad update. Outside the raster there is no support. Keep the terrain updater ahead of the rover.
- **forces.csv** records each wheel center in meters, force in N, torque in N·m, maximum normal intrusion below the original terrain and active sample count at about 20 Hz. In the arc model the count is the number of quadrature points. In SCM it is the number of compressed columns.
- **tracks.csv** is an atomic snapshot of `x,y,depth` in meters at roughly 2 Hz. Depth is the **permanent vertical depression** after elastic rebound. The grid remains fixed to world coordinates when the input window moves. A simulator reset clears the map. The model keeps previously contacted cells in memory for the duration of a run. Memory and the cost of writing full snapshots increase with traversed area. Omit the `tracks` tag to disable CSV export.
- **deformation.bin** carries changed SCM state to the live bridge up to five times per simulated second. The plugin atomically replaces the whole snapshot. The header contains `LSCM0001`, float64 cell pitch in meters and float64 simulation time in seconds. Each little-endian record contains two signed int32 world grid indices and a float32 permanent depth in meters. Cell centers are at `(ix × pitch, iy × pitch)`. An empty field clears the geometry. The live launcher configures the `deformation` tag independently of CSV output.
- **rocker.csv** records the left and right rocker angles, their sum in radians and the commanded torque on each joint at about 20 Hz. All telemetry paths are optional. Start with a clean output directory when changing modes.

### Rover mass and geometry

The [URDF generator](../lunar_sim/rover.py) creates an example test vehicle using only primitive geometry. All dimensions below are design inputs for a generic test fixture. It has no external mesh, robot package or measured vehicle calibration.

| Component | Count | Mass each | Relevant dimensions |
|---|---:|---:|---|
| Body | 1 | 610 kg | 1.65 × 1.10 × 0.45 m |
| Rocker, bogie | 2 each | 25 kg, 15 kg | Bogie pivot 0.525 m aft of the rocker pivot |
| Steering knuckles | 4 | 8 kg | Front and rear only, yaw about +Z |
| Wheels | 6 | 18 kg | Radius 0.26 m, width 0.32 m, driven around +Y |
| Mast and head | 1 each | 20 kg, 15 kg | Head pitch pivot 1.2 m above the base |
| **Total** | | **865 kg** | **1,401.3 N weight at 1.62 m/s²** |

At zero joint angles the wheel centers are at x = 1.05, 0 and −1.05 m, y = ±0.89 m and z = −0.64 m relative to the base. This gives a 0.90 m nominal base height on a flat rigid plane. A 0.3 m/s rim command requests 1.154 rad/s on each wheel. Wheel inertia uses a homogeneous cylinder. The remaining links use box inertia estimates. The chassis and six wheels have rigid collision geometry. Mast, knuckle and arm shapes are visual only.

### Rocker differential

The bundled rover uses a passive approximation of a rocker differential. If both positive axes point along +Y, the ideal constraint is `qL + qR = 0`. The spring energy is `k (qL + qR)² / 2`. Differentiating with respect to each angle gives the **same signed torque** at both joints. Opposite rotations remain free.

```xml
<plugin filename="libLunarSoil.so" name="lunar::RockerCoupling">
  <left>rocker_left_joint</left>
  <right>rocker_right_joint</right>
  <stiffness>200000</stiffness>
  <damping>2500</damping>
  <max_effort>1500</max_effort>
</plugin>
```

The system applies `clamp(−k (qL + qR) − d (ωL + ωR), ±max_effort)`. Stiffness is in N·m/rad and damping in N·m·s/rad. Both passive rocker joints have a 1,500 N·m effort limit. This cap limits internal differential reaction. Wheel drive is velocity controlled. Do not combine this system with an active rocker controller or another mimic constraint. The approximation has finite compliance and can saturate under impact. Inspect `sum_rad` and `torque_nm` for the intended maneuver.

## Contact equations and parameters

Both soft modes use the Bekker pressure–sinkage envelope and the Janosi–Hanamoto shear law. For wheel width `b`, depth `z`, pressure `p` and displacement magnitude `j`, the relations are

```text
p_yield = (kc / b + kphi) z^n
tau     = (cohesion + p tan(phi)) [1 − exp(−j / K)]
```

The tangential direction comes from signed displacement, sharing the shear limit between longitudinal and lateral slip. The viscous term opposes penetration rate. Total pressure is clipped at zero to avoid tensile contact. The first six values below use the Apollo-era reference in [Carrier, Lunar Soil Simulation and Trafficability Parameters, §1](https://www.lpi.usra.edu/lunar/surface/carrier_lunar_trafficability_param.pdf) and [Lunar Sourcebook, Table 9.14](https://www.lpi.usra.edu/publications/books/lunar_sourcebook/pdf/Chapter09.pdf#page=55), converted to SI. They provide a reproducible baseline. Polar regolith, ice cementation, fresh ejecta and disturbed tracks need separate calibration.

| SDF parameter | Default | Meaning |
|---|---:|---|
| `kc` | 1,400 | Cohesive modulus in N/m^(n+1) |
| `kphi` | 820,000 | Frictional modulus in N/m^(n+2) |
| `n` | 1 | Dimensionless sinkage exponent. Refit both moduli if it changes. |
| `cohesion` | 170 | Wheel–soil cohesion in Pa |
| `phi_deg` | 35 | Wheel–soil friction angle in degrees |
| `shear_length` | 0.0178 | Displacement scale K in m |
| `damping` | 35,000 | Viscous coefficient in Pa·s/m |
| `elastic` | 4,000,000 | SCM unloading stiffness in Pa/m |
| `cell` | 0.02 | SCM world grid pitch in m |
| `steps` | 24 | Bekker–Wong midpoint samples per arc |
| `peak0`, `peak1` | 0.4, 0.2 | Intercept and slope of peak angle versus slip |
| `exit_ratio` | 0.1 | Magnitude of exit angle divided by entry angle at speed |

The damping, elastic stiffness, discretization and arc shape are engineering choices. The models approximate each wheel as a rigid smooth cylinder. Grousers, tread compliance, soil ejection and individual particle dynamics are omitted.

### Bekker–Wong

For radius `r`, the entry angle is `f = acos(1 − z/r)`, capped at 90°. The stress peak `m` is near `(peak0 + peak1 × slip) f`. The forward arc uses depth `r (cos θ − cos f)`. Between the rear exit `e` and the peak, use the same expression with `θ` replaced by `f − (θ−e)(f−m)/(m−e)`. This Wong–Reece mapping brings the pressure down to zero at the rear.

For positive rolling with rim speed `rω`, the longitudinal displacement is `r [(f−θ) − (v/rω)(sin f−sin θ)]`. The implementation uses a common signed extension for braking and reversing, a 0.05 m/s speed floor and a smooth transition to symmetric support at rest. The model integrates radial pressure, tangential shear and moments over `b r dθ`. A lateral velocity adds slip over the same contact time. The steady-slip approximation cannot hold a stationary rover on a slope with zero creep.

See [NASA/TM-20250006958, §3.2](https://ntrs.nasa.gov/citations/20250006958) and [Agarwal et al., Modeling of the interaction of rigid wheels with dry granular media](https://crablab.gatech.edu/pages/publications/pdf/Terramechanics-2019.pdf) for stress integration and experimental limitations.

### SCM

Each wheel intersects vertical rays against its finite cylinder, including both end caps. The footprint follows steering and camber. At every loaded cell, convert vertical overlap to depth along the terrain normal. With previous permanent sinkage `zp` in normal coordinates and elastic modulus `E`, compute

```text
p  = min(E max(z − zp, 0), p_yield)
zp = max(zp, z − p / E)
```

The plugin commits permanent depth in vertical coordinates only when the total pressure including damping is positive. A following wheel reloads the same compacted column. Tangential displacement integrates the negative contact velocity, including wheel spin, until separation or a wheel change. It is limited to five shear lengths to bound reversal transients. The local area is `cell² / normal.z`. Contact forces and their moments are summed about the wheel center.

This is a reduced implementation of the [SCM family described by Project Chrono](https://api.projectchrono.org/vehicle_terrain.html). It uses the wheel width as Bekker's characteristic dimension throughout. It omits patch-perimeter width estimation, bulldozing, lateral soil flow and mass-conserving berm formation. Ground normals come from the undeformed raster. Each model instance has its own track state. For these reasons a smaller cell size improves spatial sampling but cannot establish absolute physical accuracy.

## Tests and measured cost

The Jetty build enables all four CTest cases by default. Configure through uv to bind CTest to the Python interpreter with the project's NumPy and SciPy dependencies. Use `-DLUNAR_BUILD_GZ=OFF` for the standalone C++ tests on machines without Jetty.

```bash
uv sync --locked
uv run --locked cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
uv run --locked ctest --test-dir build -V
cmake --build build --target soil_benchmark
./build/soil/soil_benchmark
```

| Check | Bekker–Wong | SCM, 2 cm |
|---|---:|---:|
| Static load at 10 mm penetration, analytic value 267.85 N | 268.07 N | 270.30 N |
| 100 kg surrogate dropped 10 mm, force at 2.963 s, target 162 N | 161.93 N | 162.45 N |
| Same drop, maximum intrusion at 2.963 s | 7.14 mm | 10.75 mm |
| Rover, travel over a 5 s run | 1.326 m | 1.410 m |
| Rover, mean summed vertical force over final second, target 1,401.30 N | 1,401.30 N | 1,404.25 N |
| Rover, peak sampled absolute rocker sum | 0.00018 rad | 0.00035 rad |

These Jetty 10.8.0 DART tests use flat ground, 1.62 m/s² gravity and 1 ms steps. The analytic and drop cases use a surrogate 0.26 m radius, 0.34 m wide wheel. At 2 cm pitch this places 17 samples across its width, avoiding a cell exactly on an end cap. The six-wheel test uses the bundled rover's 0.32 m wheels, a 0.3 m/s rim-speed command, 0.905 m initial base height and no rendering. Travel is the change in mean wheel-center x up to the last telemetry sample. The speed controller can supply idealized joint velocities, so these results cannot be used to size motors. The tests verify implementation and force balance. Validation against wheel-bin data at varying load, gravity, slip and steering is still needed.

The [contact-only benchmark](../soil/benchmark.cc) runs 2,000 prescribed steps with six wheels at 0.5 m/s, rim speed 0.6 m/s and 10 mm penetration. Median time per six-wheel step over three Release runs on a Xeon Platinum 8573C with GCC 14.2 was **21.1 µs** for Bekker–Wong. SCM took **44.3 µs at 4 cm**, **149 µs at 2 cm** and **583 µs at 1 cm**. Halving grid pitch increases the number of vertical probes by roughly four. Gazebo dynamics, rigid rock collisions, sensor rendering and file I/O are excluded from this measurement.

## Measuring wheel slip

To interpret traction, compare forward center speed projected into the local rolling direction with the signed wheel rim speed. In a straight level drive use `slip = (rω − v) / max(|rω|, |v|, 0.05 m/s)`. The 0.05 m/s numerical floor avoids an ill-conditioned ratio at rest. Reverse travel requires the same directional convention as the [contact kernel](../soil/Soil.cc). Average over several wheel revolutions after settling, then vary load, slope and commanded speed independently.

### Resolution and calibration checks

1. Hold the DEM, seed, wheel geometry and input motion fixed. Compare `steps` of 12, 24 and 48 for Bekker–Wong, or `cell` values of 0.04, 0.02 and 0.01 m for SCM. The contact grid spacing is independent of visual tessellation and texture resolution. Edit the soil plugin parameters in the generated URDF for a short fixed-window experiment, or in the generator for rolling experiments.
2. Report average vertical support, the standard deviation of each wheel's force and net displacement. For SCM, also compare rut section area and peak permanent depth. Repeat at a half-cell lateral offset to expose aliasing from the finite wheel boundary.
3. Repeat with a smaller physics time step before attributing force oscillations to soil. Coarse column sampling, explicit damping and an overly stiff differential can all affect stability.
4. Fit pressure parameters to penetration data from at least two plate widths to separate the cohesive and frictional moduli. Fit shear length and shear strength to displacement sweeps at more than one normal pressure. Check held-out wheel loads and slip ratios, then compare repeated passes in the same tracks. Moon-specific predictions require material and gravity conditions appropriate to the target site.
