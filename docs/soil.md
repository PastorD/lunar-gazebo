# Wheel–regolith interaction

Choose `rigid` for sensor and navigation work, `bekker-wong` for large slip or slope sweeps and `scm` for repeated passes over the same soil. The more expensive modes add physical effects. Their predictive accuracy still depends on soil measurements and wheel geometry.

| Mode | Contact representation | State left behind | Important limits |
|---|---|---|---|
| `rigid` | Native Gazebo contacts on terrain and rocks | None | No soil yield or traction history. Dense collision meshes can still be expensive. |
| `bekker-wong` | Pressure and shear integrated over a circular arc on the local tangent plane | None | Spatially uniform contact across wheel width. Sharp steps, large camber and previous tracks are unresolved. |
| `scm` | Soil Contact Model on a sparse world grid under each finite cylinder | Plastic sinkage and local shear history | Revisit tracks with any wheel on the same rover. Grid spacing affects force ripple, cost and memory. |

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
  <cell>0.02</cell>
  <wheel radius="0.26" width="0.32" axis="0 1 0">front_left_wheel</wheel>
</plugin>
```

Keep rigid rock collisions. Disable the rigid wheel–regolith collision in soft modes to avoid double support. This exporter omits the entire regolith collision mesh for soft modes, so the chassis and mast can penetrate the soil if the rover overturns. Soft contact handles the specified wheels only. A 1 ms physics step is the tested starting point. For lighter wheels, stiffer soil or impact studies, halve the step until results converge.

### Files and the rolling window

- **soil.bin** contains an ASCII header `nx ny x0 y0 spacing` followed by a newline and little-endian float32 world elevations in meters. Samples start at the southwest corner, with x advancing fastest and y increasing between rows. Bilinear interpolation supplies elevation and slope. This raster is undeformed ground. The terrain generator atomically replaces the file when moving the window. The plugin checks its modification time every 0.1 simulated seconds and retains the last valid data after a bad update. Outside the raster there is no support. Keep the terrain updater ahead of the rover.
- **forces.csv** records each wheel center in meters, force in N, torque in N·m, maximum normal intrusion below the original terrain and active sample count at about 20 Hz. In the arc model the count is the number of quadrature points. In SCM it is the number of compressed columns.
- **tracks.csv** is an atomic snapshot of `x,y,depth` in meters at roughly 2 Hz. Depth is the **permanent vertical depression** after elastic rebound. The grid remains fixed to world coordinates when the input window moves. A simulator reset clears the map. The model keeps previously contacted cells in memory for the duration of a run. Memory and the cost of writing full snapshots increase with traversed area. Omit the `tracks` tag to disable CSV export. The plugin changes contact forces without remeshing the Gazebo visual surface.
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

The plugin stores the permanent depth in vertical coordinates. A following wheel reloads the same compacted column. Tangential displacement integrates the negative contact velocity, including wheel spin, until separation or a wheel change. It is limited to five shear lengths to bound reversal transients. The local area is `cell² / normal.z`. Contact forces and their moments are summed about the wheel center.

This is a reduced implementation of the [SCM family described by Project Chrono](https://api.projectchrono.org/vehicle_terrain.html). It uses the wheel width as Bekker's characteristic dimension throughout. It omits patch-perimeter width estimation, bulldozing, lateral soil flow and mass-conserving berm formation. Ground normals come from the undeformed raster. Each model instance has its own track state. For these reasons a smaller cell size improves spatial sampling but cannot establish absolute physical accuracy.

## Tests and measured cost

The Jetty build enables all three CTest cases by default. Configure through uv to bind CTest to the Python interpreter with the project's NumPy and SciPy dependencies. Use `-DLUNAR_BUILD_GZ=OFF` for the standalone C++ tests on machines without Jetty.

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

## Interpreting a traverse

Use a fresh directory per soil mode to avoid stale track files. The following pair of runs uses the same seed, requested speed, launch area and DEM. Record actual wheel-center motion and ground reaction over the same time interval.

```bash
for mode in bekker-wong scm; do
  uv run --locked lunar run --headless --physics-only --site mouton \
    --quality fast --soil "$mode" --seed 42 --speed 0.30 --until 5 \
    --out "output/load-$mode"
done
uv run --locked python - <<'PY'
from collections import defaultdict
from pathlib import Path
from statistics import mean
import csv

for mode in ("bekker-wong", "scm"):
    path = Path("output") / ("load-" + mode)
    steps = defaultdict(list)
    with (path / "forces.csv").open() as f:
        for row in csv.DictReader(f):
            steps[float(row["time_s"])].append(row)
    recent = [w for t, w in sorted(steps.items()) if t > max(steps) - 1 and len(w) == 6]
    print(mode, "mean vertical force (N)", mean(sum(float(w["fz"]) for w in step)
                                                 for step in recent))
    print(mode, "peak intrusion (mm)", 1000 * max(float(w["sinkage"])
                                                for step in recent for w in step))
PY
```

Mean summed vertical force should approach the rover's weight on a level pad at steady speed when the tires only touch the regolith. Obstacles can support part of the load through Gazebo's rigid collision engine. Such reactions are absent from `forces.csv`. The peak intrusion column includes elastic deflection. For residual rut depth, inspect `tracks.csv` after the wheel leaves the cell.

To interpret traction, compare forward center speed projected into the local rolling direction with the signed wheel rim speed. In a straight level drive use `slip = (rω − v) / max(|rω|, |v|, 0.05 m/s)`. The 0.05 m/s numerical floor avoids an ill-conditioned ratio at rest. Reverse travel requires the same directional convention as the [contact kernel](../soil/Soil.cc). Average over several wheel revolutions after settling, then vary load, slope and commanded speed independently.

### Resolution and calibration checks

1. Hold the DEM, seed, wheel geometry and input motion fixed. Compare `steps` of 12, 24 and 48 for Bekker–Wong, or `cell` values of 0.04, 0.02 and 0.01 m for SCM. The contact grid spacing is independent of visual tessellation and texture resolution. Edit the soil plugin parameters in the generated URDF for a short fixed-window experiment, or in the generator for rolling experiments.
2. Report average vertical support, the standard deviation of each wheel's force and net displacement. For SCM, also compare rut section area and peak permanent depth. Repeat at a half-cell lateral offset to expose aliasing from the finite wheel boundary.
3. Repeat with a smaller physics time step before attributing force oscillations to soil. Coarse column sampling, explicit damping and an overly stiff differential can all affect stability.
4. Fit pressure parameters to penetration data from at least two plate widths to separate the cohesive and frictional moduli. Fit shear length and shear strength to displacement sweeps at more than one normal pressure. Check held-out wheel loads and slip ratios, then compare repeated passes in the same tracks. Moon-specific predictions require material and gravity conditions appropriate to the target site.
