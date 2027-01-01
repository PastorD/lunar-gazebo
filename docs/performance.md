# Route planning performance

The ROS 2 build includes a C++17 implementation of the dynamic programming step in [the waypoint planner](../lunar_sim/routes.py). For straight-line distances up to 100 m, the planner uses this implementation when available. Longer chords and Python-only installations use NumPy. Both use the same spline sampling table, hazard costs, boundary constraints, tie breaking and final clearance checks. The [native loop](../soil/Route.cc) reads the predecessor costs and samples, then finds the least expensive transition in one pass. It skips unreachable states.

## What was measured

The benchmark times a complete call to `list(Planner.generate(...))` on a reusable terrain index. Each call accepts two routes and includes all rejected attempts, construction of the cost grid, the search, spline interpolation, safety checks and route elevations. The one-time hazard index, camera rendering, ROS 2 recording and Gazebo simulation are outside these times. A faster search does not change the simulator's real-time factor.

The fixture uses the survey's 240 m square, terrain seed 18, crater and rock density multipliers of 0.6 and 0.7, and waypoint seed 42. A 2% eastward slope under the procedural relief replaces the DEM so the test runs offline. Both variants warm up once. Seven measured pairs alternate execution order. The benchmark checks the two paths' samples, statistics and rejection counts for equality after each pair.

| Distance per route | Attempts | NumPy median | C++ median | Wall time saved | Pairs saving ≥30% |
|---|---:|---:|---:|---:|---:|
| 2 m | 5 | 23.6 ms | 12.6 ms | 46.7% | 7/7 |
| 10 m | 22 | 104.6 ms | 40.3 ms | 61.4% | 7/7 |
| 50 m | 24 | 353.8 ms | 124.4 ms | 64.8% | 7/7 |
| 100 m | 19 | 1,599.3 ms | 624.6 ms | 60.9% | 7/7 |
| 150 m | 37 | 2,414.2 ms | 1,625.6 ms | 32.7% | 5/7 |

The reduction is one minus the ratio of median wall times, computed before rounding. Measurements used a shared AMD EPYC 9V74 host, GCC 14.2 in Release mode, Python 3.12.16, NumPy 2.6.0 and SciPy 1.18.1 with one OpenBLAS thread.

Two 150 m trials were slower with C++. To check whether the result depended on the sampled routes or CPU scheduling, the 150 m test was repeated on a single logical CPU with three waypoint seeds.

| Waypoint seed | Attempts | NumPy median | C++ median | Wall time saved | Pairs saving ≥30% |
|---|---:|---:|---:|---:|---:|
| 42 | 37 | 2,670.5 ms | 1,078.1 ms | 59.6% | 7/7 |
| 43 | 7 | 956.7 ms | 285.3 ms | 70.2% | 7/7 |
| 44 | 45 | 2,203.9 ms | 1,472.6 ms | 33.2% | 5/7 |

C++ won all 21 follow-up pairs. Across both runs, every case had a median reduction above 30%, and 52 of 56 individual pairs reached that threshold. All generated arrays and route statistics matched exactly. The 150 m timings varied considerably on this host. The automatic path therefore stops at 100 m, the longest distance at which every measured pair saved at least 30%. The benchmark forces each implementation for comparison, including the 150 m case.

## Mons Mouton check

On the actual PGDA 104 Mons Mouton grid, the same two-route, 100 m comparison with seed 42 needed 19 attempts per call. NumPy took 755.0 ms and C++ took 340.0 ms at the median. All seven pairs saved at least 30%, with a median-time reduction of 55.0%. The path arrays, metadata and rejection counts matched.

## Reproduce the comparison

The optional library can be built and checked without ROS 2 or Gazebo.

```bash
cmake -S . -B build -DLUNAR_BUILD_ROS=OFF -DLUNAR_BUILD_GZ=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build --target LunarRoute
uv run --locked python -m pytest -q tests/test_route_search.py tests/test_routes.py
export OPENBLAS_NUM_THREADS=1
uv run --locked python -m tools.benchmark_routes --distances 50 100 150 10 2
# Choose a logical CPU available on this machine for the follow-up.
for seed in 42 43 44; do
  taskset -c 6 uv run --locked python -m tools.benchmark_routes --distances 150 --seed "$seed"
done
```

To repeat the 100 m comparison on the downloaded elevation grid, add `--mouton --distances 100`. Set `LUNAR_DEM_CACHE` to reuse a non-default elevation cache.

## Other candidates

The following decisions use the repository's [earlier drive and camera measurements](validation.md#where-native-code-helps). The timing scopes overlap.

| Area | Evidence and decision |
|---|---|
| Terrain OBJ export | Retain the existing C++ writer. A median SCM update fell from 198.2 to 76.3 ms, with 14 wins in 15 pairs and identical output bytes. |
| Texture sampling | Keep NumPy. The earlier C++ filter ranged from 11% slower to 16% faster over whole Hapke frames. Isolated lookups exaggerated its impact. |
| OS1 scans | Keep the Python interface to Embree. Repeated range-only queries improved the median from 36.1 to 32.3 ms. Fresh scenes only won 6 of 16 comparisons. |
| Photometry and sensor publication | Keep the existing NumPy and optional OpenGL paths. The median drive spent 1.45 s shading and 0.08 s publishing in 47.36 s of wall time. Neither stage alone offers a 30% reduction in drive time. |
| Rendering and wheel contact | These already run in native libraries. Gazebo’s software renderer accounted for the largest measured stage at 38.8 s. |
