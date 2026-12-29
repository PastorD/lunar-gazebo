# Wheel–regolith interaction

Choose `rigid` for sensor and navigation work, `bekker-wong` for large slip or slope sweeps and `scm` for repeated passes over the same soil. The more expensive modes add physical effects. Their predictive accuracy still depends on soil measurements and wheel geometry.

| Mode | Contact representation | State left behind | Important limits |
|---|---|---|---|
| `rigid` | Native Gazebo contacts on terrain and rocks | None | No soil yield or traction history. Dense collision meshes can still be expensive. |
| `bekker-wong` | Pressure and shear integrated over a circular arc on the local tangent plane | None | Spatially uniform contact across wheel width. Sharp steps, large camber and previous tracks are unresolved. |
| `scm` | Soil Contact Model on a sparse world grid under each finite cylinder | Plastic sinkage and local shear history | Revisit tracks with any wheel on the same rover. Grid spacing affects force ripple, cost and memory. |

## Using the Gazebo systems

The generated PROMISE model loads `lunar::RockerCoupling` in all three modes. In the soft modes it also loads `lunar::SoilSystem` and passes all six wheel dimensions from the source URDF. Both systems ship in `libLunarSoil.so`. Build from the repository root with Gazebo Jetty development packages installed.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build/soil:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
ctest --test-dir build --output-on-failure
```

When adapting another rover, place the soil system inside the model. Include one `wheel` element for each link, with the origin at its center and the axle vector expressed in its link frame. Each wheel can override the top-level `radius`, `width` and `axis`. The plugin computes forces and moments about the link origin in world coordinates and applies them before each physics step through [Gazebo Link::AddWorldWrench](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1Link.html).

```xml
<plugin filename="libLunarSoil.so" name="lunar::SoilSystem">
  <mode>scm</mode>
  <heightmap>/path/to/soil.bin</heightmap>
  <telemetry>/path/to/forces.csv</telemetry>
  <tracks>/path/to/tracks.csv</tracks>
  <cell>0.02</cell>
  <wheel radius="0.26345" width="0.341" axis="0 1 0">front_left_wheel</wheel>
</plugin>
```

Keep rigid rock collisions. Disable the rigid wheel–regolith collision in soft modes to avoid double support. This exporter omits the entire regolith collision mesh for soft modes, so the chassis and mast can penetrate the soil if the rover overturns. Soft contact handles the specified wheels only. A 1 ms physics step is the tested starting point. For lighter wheels, stiffer soil or impact studies, halve the step until results converge.

### Files and the rolling window

- **soil.bin** contains an ASCII header `nx ny x0 y0 spacing` followed by a newline and little-endian float32 world elevations in meters. Samples start at the southwest corner, with x advancing fastest and y increasing between rows. Bilinear interpolation supplies elevation and slope. This raster is undeformed ground. The terrain generator atomically replaces the file when moving the window. The plugin checks its modification time every 0.1 simulated seconds and retains the last valid data after a bad update. Outside the raster there is no support. Keep the terrain updater ahead of the rover.
- **forces.csv** records each wheel center in meters, force in N, torque in N·m, maximum normal intrusion below the original terrain and active sample count at about 20 Hz. In the arc model the count is the number of quadrature points. In SCM it is the number of compressed columns.
- **tracks.csv** is an atomic snapshot of `x,y,depth` in meters at roughly 2 Hz. Depth is the **permanent vertical depression** after elastic rebound. The grid remains fixed to world coordinates when the input window moves. A simulator reset clears the map. The model keeps previously contacted cells in memory for the duration of a run. Memory and the cost of writing full snapshots increase with traversed area. Omit the `tracks` tag to disable CSV export. The plugin changes contact forces without remeshing the Gazebo visual surface.
- **rocker.csv** records the left and right rocker angles, their sum in radians and the commanded torque on each joint at about 20 Hz. All telemetry paths are optional. Start with a clean output directory when changing modes.

### PROMISE rocker differential

Jetty 10.8.0 with DART reported that it could not enforce the right rocker's URDF mimic constraint. The exporter removes that tag in its generated copy and adds a passive approximation. If both positive axes point along +Y, the ideal constraint is `qL + qR = 0`. The spring energy is `k (qL + qR)² / 2`. Differentiating with respect to each angle gives the **same signed torque** at both joints. Opposite rotations remain free.

```xml
<plugin filename="libLunarSoil.so" name="lunar::RockerCoupling">
  <left>rocker_left_joint</left>
  <right>rocker_right_joint</right>
  <stiffness>200000</stiffness>
  <damping>2500</damping>
  <max_effort>1500</max_effort>
</plugin>
```

The system applies `clamp(−k (qL + qR) − d (ωL + ωR), ±max_effort)`. Stiffness is in N·m/rad and damping in N·m·s/rad. The generated URDF raises both passive joint effort limits from 150 to 1,500 N·m. The measured level-ground constraint reaction was about 189 N·m per side. The original cap caused the chassis to pitch to its joint limit. The new cap is a numerical constraint setting and implies no change in available wheel motor torque. Do not combine this system with an active rocker controller or another mimic constraint. The approximation has finite compliance and can saturate under impact. Inspect `sum_rad` and `torque_nm` for the intended maneuver.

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

The plugin stores the permanent depth in vertical coordinates. A following wheel reloads the same compacted column. Tangential displacement integrates the negative contact velocity, including wheel spin, until separation or a wheel change. It is limited to five shear lengths to bound reversal transients. The local area is `cell² / normal.z`. Contact forces and their moments are summed about the wheel center.

This is a reduced implementation of the [SCM family described by Project Chrono](https://api.projectchrono.org/vehicle_terrain.html). It uses the wheel width as Bekker's characteristic dimension throughout. It omits patch-perimeter width estimation, bulldozing, lateral soil flow and mass-conserving berm formation. Ground normals come from the undeformed raster. Each model instance has its own track state. For these reasons a smaller cell size improves spatial sampling but cannot establish absolute physical accuracy.

## Tests and measured cost

To include the optional PROMISE drive test, install the Python project dependencies and supply the external checkout when configuring. Use `-DLUNAR_BUILD_GZ=OFF` for the standalone C++ tests on machines without Jetty.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DLUNAR_PROMISE_ROOT="$PWD/../promise-rover-models"
cmake --build build --parallel
ctest --test-dir build -V
cmake --build build --target soil_benchmark
./build/soil/soil_benchmark
```

| Check | Bekker–Wong | SCM, 2 cm |
|---|---:|---:|
| Static load at 10 mm penetration, analytic value 270.43 N | 270.66 N | 271.93 N |
| 100 kg surrogate dropped 10 mm, force at 2.963 s, target 162 N | 161.95 N | 162.43 N |
| Same drop, maximum intrusion at 2.963 s | 7.09 mm | 10.70 mm |
| PROMISE, travel over a 5 s run | 1.321 m | 1.401 m |
| PROMISE, mean summed vertical force over final second, target 1,458.89 N | 1,458.89 N | 1,458.78 N |
| PROMISE, peak sampled absolute rocker sum | 0.00216 rad | 0.00251 rad |

These Jetty 10.8.0 DART tests use flat ground, 1.62 m/s² gravity and 1 ms steps. The six-wheel test uses [PROMISE revision 181ec50](https://github.com/PastorD/promise-rover-models/tree/181ec50ed5e2011c8b79cd304f948502c4434f7c), a 0.3 m/s rim-speed command, 0.905 m initial base height and no rendering. Travel is the change in mean wheel-center x up to the last telemetry sample. The speed controller can supply idealized joint velocities, so these results cannot be used to size motors. The tests verify implementation and force balance. Validation against wheel-bin data at varying load, gravity, slip and steering is still needed.

The contact-only benchmark runs 2,000 prescribed steps with six wheels at 0.5 m/s, rim speed 0.6 m/s and 10 mm penetration. Median time per six-wheel step over three Release runs on a Xeon Platinum 8573C with GCC 14.2 was **10.7 µs** for Bekker–Wong. SCM took **26.6 µs at 4 cm**, **114 µs at 2 cm** and **416 µs at 1 cm**. Halving grid pitch increases the number of vertical probes by roughly four. Gazebo dynamics, rigid rock collisions, sensor rendering and file I/O are excluded from this measurement.
