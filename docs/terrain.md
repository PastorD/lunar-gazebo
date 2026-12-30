# South-polar terrain and material calibration

Start with a local east–north–up height function from the lunar elevation grids. The regional ridges and their positions come from the selected site. The small craters, clasts and surface roughness form a seeded realization of plausible hazards. Their individual locations, ages and shapes are synthetic. Do not use a generated site as a hazard map for flight.

[Try the crater and rock generators](lab.md). Change the geometry and illumination, then compare the results with Gazebo camera frames and Apollo photographs.

## Site selection and measured elevation

[![Thirteen PGDA 104 footprints around the south pole, the 500 m transition to regional LOLA and the steps from cubic sampling to the horizon scan.](images/module-dem.svg)](images/module-dem.svg)

[NASA Goddard PGDA Product 104](https://pgda.gsfc.nasa.gov/products/104) supplies the **5 m local elevation grid** for 13 south-polar regions. [Bertone et al. (2026)](https://doi.org/10.3847/PSJ/ae5b70) used brightness variations in LROC Narrow Angle Camera images taken under different lighting to refine the LOLA laser altimetry. This method, called shape-from-shading, can recover small craters and reduce visible track patterns where LOLA measurements are sparse. Permanently shadowed terrain lacks the direct illumination needed for this refinement. The 5 m pixel spacing alone does not establish accuracy.

The [80 m LOLA regional grid](https://pds-geosciences.wustl.edu/lro/lro-l-lola-3-rdr-v1/lrolol_1xxx/data/lola_gdr/polar/img/ldem_80s_80m.img) supplies distant ridges and areas outside Product 104. Use `--regional-only` to skip local grids. For presets and custom `--location LAT LON` coordinates, the loader projects the origin into each [regional footprint](../lunar_sim/sdem.py) and selects the one with the largest interior margin, provided it exceeds 5 m. The outer 500 m of that grid blend smoothly into regional relief. The selection stays fixed for the drive, so start a new run at a different origin to load another region.

| Preset | Latitude ° | East longitude ° | Grid at origin | Origin height, m |
|---|---:|---:|---|---:|
| `mouton` | −85.42088 | 31.6218 | A310 · Leibnitz Beta Plateau | 6417.35 |
| `pole` | −90 | 0 | Regional only | 1290.33 |
| `shackleton` | −89.7668 | −171.87 | Regional only | 772.49 |
| `connecting` | −89.4632 | −137.49 | A306 · Connecting Ridge | 1945.17 |
| `gerlache` | −88.6834 | −67.9321 | A309 · de Gerlache Rim | 1793.99 |
| `malapert` | −85.9948 | −0.23578 | A311 · Malapert Massif | 4783.12 |
| `nobile` | −85.4381 | 37.36667 | A307 · Nobile Rim 1 | 5945.40 |
| `cabeus` | −86.9243 | −71.5651 | Regional only | −2229.44 |

Heights are cubic samples above the 1,737,400 m reference radius. The displayed precision helps check reproduction and exceeds the accuracy of the elevation data. The `shackleton` preset lies outside Product 104. To sample **Peak Near Shackleton** (A308), use `--location -88.808537 124.684171`.

The [archived Mons Mouton experiments](validation.md#sensors-at-mons-mouton) used Product 78 site 20. The loader ignores old Product 78 files and reuses the 80 m grid. Regenerate worlds, contact grids and trajectories in a fresh output directory to apply the new elevations.

### Reproduce a site and inspect its coverage

```bash
uv run --locked lunar snapshot --site mouton --quality fine --width 896 \
  --cameras left --pitch 10 --aa 2 --disc-samples 5 --out output/mouton
uv run --locked lunar snapshot --location -89.4632 -137.49 --radius-km 150 \
  --quality standard --width 640 --cameras left --out output/ridge
```

The first command uses the Mons Mouton gallery pose. In `scene.json`, check `dem_product`, `site`, `datum_m`, `dem_sources` and `dem_interpolation` for the source, region, reference height, file checksums and sampling method. Check `horizon_coverage`, `ridge_range_m` and `sun_disc_fraction` for visibility from 2 m above the site.

The regional raster is 7,600 × 7,600 little-endian 16-bit integers scaled by 0.5 m. For the 5 m surface, the loader uses HTTP byte ranges to fetch just the elevation GeoTIFF from a regional ZIP in the [Zenodo archive](https://doi.org/10.5281/zenodo.17954508). For example, a 16.6 MB transfer supplies the 32-bit floating-point heights in `A310_GLDELEV_005.tif`.

Use `--cache DIR` to share terrain downloads. The default cache is `~/.cache/lunar-gazebo`. The loader checks SHA-256 for the extracted GeoTIFF and the regional grid before use. A failed transfer leaves the prior file untouched. If a network proxy blocks range requests, place the original elevation GeoTIFF in the cache under its published filename. Run a small snapshot at each required site before going offline.

### Projection, interpolation and curvature

Use planetocentric latitude from −90° to −80.2° and longitude from −180° to +180° east. At the pole, longitude sets the orientation of the horizontal axes. The simulation uses local east, north and up in metres. The map uses south polar stereographic coordinates in the Moon's mean Earth/polar axis frame (MOON_ME). Its positive X axis points along 90° east and positive Y along 0° longitude.

1. For local east and north offsets $e,n$, let $p$ be latitude plus 90° and $l$ longitude, both converted to radians. With lunar reference radius $R$, set $L=\sqrt{R^2+e^2+n^2}$, $k=2R/(L+R\cos p-n\sin p)$ and $q=R\sin p+n\cos p$. Project the ray from the lunar centre through the tangent plane to $X=k(e\cos l+q\sin l)$ and $Y=k(q\cos l-e\sin l)$.
2. Sample both grids with interpolating cubic B-splines. The regional column is $3799.5+X/80$ and the row is $3799.5-Y/80$. The fractional offset places the pole between the four central pixels. For a fine product with upper-left corner $X_0,Y_0$, the corresponding coordinates are $(X-X_0)/5-0.5$ and $(Y_0-Y)/5-0.5$.
3. Let $t$ be distance from the fine grid's outer pixel centres in units of 500 m, clamped to 0–1. Blend fine and coarse heights with $w=t^2(3-2t)$ and $h=(1-w)h_{80}+wh_5$. Missing, nonfinite or implausible fine elevations of absolute value 15 km or larger fall back to the regional grid. A point outside the regional raster has no elevation.
4. Subtract the origin's absolute elevation $h_0$ and account for curvature using $z=(R+h)R/L-(R+h_0)$. At 80 km, a constant-height reference surface falls approximately 1.84 km below the tangent plane. The dynamics still use uniform vertical gravity. Reset the origin for long traverses.

**Why cubic interpolation matters.** A low Sun makes small jumps in slope visible as straight brightness changes along DEM grid lines. The sampler prefilters elevations into spline coefficients so the surface passes through valid interior pixel centres and its slope changes continuously between them. The spline can overshoot nearby elevations at sharp ridges. Finer mesh spacing adds no new measurements.

Each DEM caches coefficients for up to 64 blocks of 256 × 256 source pixels. The filter includes 24 extra pixels on each available side to keep block boundaries consistent as the rover moves. It fills holes with nearby valid values during filtering to protect the surrounding coefficients. In a cell with a missing corner, smooth weights blend toward regional relief at that corner.

The Gazebo viewport, native cameras and photometric cameras share the resulting terrain geometry. Interpolation also affects lidar ranges, horizon angles and contact heights. The trajectory collector uses the same elevation source for path planning, sensor replay and the report hillshade.

### How far should the DEM extend?

The local mesh joins a regional surface with 90 radial samples in fast mode and 240 in standard or fine mode. Ring spacing grows geometrically with distance. The first ring follows the local mesh boundary exactly. Subsequent rings approach a circle. Regional triangles with missing elevations are omitted. The outer mesh is visual only in Gazebo. The separate terrain ray tracer uses it for visibility and range tests.

The horizon calculation samples the DEM directly every 0.5° clockwise from north. Along each bearing it evaluates ranges starting at 5 m. The spacing is 5 m within 6 km of a detailed site and 40 m elsewhere. The elevation angle for azimuth $a$ and range $r$ is

$$
\alpha(a,r)=\operatorname{atan2}\left(z(r\sin a,r\cos a)-z(0,0)-2,\ r\right).
$$

Each row of `horizon.csv` reports the highest sampled angle, its range and whether the requested radius is covered. This profile excludes synthetic rocks, the cleared launch pad and local shadows. The coarser rendered rings can miss a narrow ridge even when the horizon table resolves it.

**Check convergence for the relevant Sun bearing.** At Mons Mouton, increasing the search radius from 80 to 150 km raised the estimated horizon in 17 of 720 directions. The largest increase was 0.329° at azimuth 292°, from −4.868° to −4.539°. The most distant sample won at that bearing, so the horizon could rise again beyond 150 km. A complete coverage flag only verifies the requested extent. The following check helps identify where the default radius affects a scenario.

```bash
uv run --locked python - <<'PY'
from pathlib import Path
import numpy as np
from lunar_sim.dem import PolarDEM, SITES

dem = PolarDEM(*SITES["mouton"], Path.home() / ".cache/lunar-gazebo")
az = np.arange(0., 360., 0.5)
low, _, ok80 = dem.horizon(az, 80_000)
high, ridge, ok150 = dem.horizon(az, 150_000)
for i in np.flatnonzero(ok80 & ok150 & (high - low > 0.25)):
    print(f"{az[i]:.1f}°   change {high[i]-low[i]:.3f}°   range {ridge[i]/1000:.2f} km")
PY
```

## Terrain generation and streaming

[![A 9 m eastward move replaces 18 of 40 tiles. The diagram compares mesh spacing, a fresh and eroded crater profile, and movable and embedded rocks.](images/module-terrain.svg)](images/module-terrain.svg)

During `lunar run`, the simulator pauses at a window transition, adds terrain tiles and individual rocks, removes superseded models, refreshes the contact raster where used and resumes. The ray tracer rebuilds the terrain on the next exposure and updates moving rock meshes separately. Active tiles stay bounded. Generated mesh files remain in the output directory so backtracking and inspection are possible. Regenerate in a fresh directory when changing the site or seed.

### Rolling mesh

```python
from lunar_sim.terrain import Terrain, Level, RollingWindow

# Replace this planar test function with a PolarDEM instance for a real site.
surface = Terrain(lambda east, north: 0.02 * north, seed=42, clear_radius=2.4)
window = RollingWindow(surface)
added, removed = window.update(0, 0)
for tile in added:
    tile.mesh().write_obj(f"out/{tile.name}.obj")
    rocks = tile.rock_mesh()
    if len(rocks.faces):
        rocks.write_obj(f"out/{tile.name}_rocks.obj")
added, removed = window.update(9.0, 0.0)
```

The square rings are fixed to an integer grid. Each inner extent snaps to the next coarser tile boundary, while the outer extent snaps to its own grid. The middle of each ring excludes cells covered by a finer layer. Changes occur in batches. The example moves far enough to change 18 of 40 tiles while retaining a buffer of fine terrain around the rover. `window.bounds` gives the current outer rectangle in metres. Only the local patch is generated by this class.

| Default level | Tile edge | Cells per edge | Nominal grid interval | Half-width at origin | Minimum rock diameter |
|---|---:|---:|---:|---:|---:|
| Near | 8 m | 128 | 6.25 cm | 16 m | 7 cm |
| Mid | 16 m | 64 | 25 cm | 32 m | 20 cm |
| Outer | 32 m | 64 | 50 cm | 64 m | 40 cm |

A coarse cell adjacent to finer terrain gains an extra vertex at each finer edge sample. Triangles connect these samples to the coarse cell centre. This works even when two different resolutions meet one edge. Coordinates, tile-edge normals and regolith UVs match across these boundaries. Edge normals use a common 12.5 cm central difference baseline. The tile name includes which edges have extra subdivisions. Cache meshes only for a particular site, seed, set of LODs and generator version.

* Generated terrain returns after a round trip. Feature locations use signed world cell indices, a seed and separate random streams for crater centres, loose rocks and ejecta. Changing LOD samples the same field. Discrete switching may still change a far silhouette, triangle height or visible rock count.
* A rock originates in the half-open rectangle containing its initial centre. The placement query includes a 2 m halo when rejecting overlapping candidates. A polygonal rock can extend over a tile edge. The example above exports static specimens. Use `Scene.update` to generate [individual movable rocks](#rock-contact-and-motion) and retain their displacement.
* With `clear_radius=2.4`, the spawn area uses the DEM height at the origin, excludes rocks and blends smoothly to untouched topography at 4.8 m. Set this parameter to zero for an unmodified launch point. The pad is an artificial convenience for initialization.
* To isolate measured relief, set `crater_density=0, rock_density=0, roughness=0, clear_radius=0`. Use a smaller `max_crater` for a finer source DTM if it already resolves metre-scale depressions. Additive synthetic relief can double-count a depression that is just visible in the DEM.

For a faster smoke test, pass `levels=(Level(8,64,2), Level(16,32,2), Level(32,32,2))` to `RollingWindow`. This reduces terrain faces from 724,992 to 182,272 at the origin. It increases wheel-scale discretization error and culls more small rocks. For traction studies, vary the near grid interval and verify convergence of wheel slip, contact height and sinkage. Mesh spacing and the soil solver's cell size are independent settings. Small-scale details in the normal map have no collision geometry.

## Crater population, age and erosion

The baseline uses the Trask equilibrium function in [NASA SLS-SPEC-159 Rev I, §3.4.1.1](https://ntrs.nasa.gov/citations/20210024522). With diameter in metres and area in square metres, the expected count between two diameters is

$$
E[N(D_1 \le D < D_2)] = A\,k_c\,0.079433\,(D_1^{-2}-D_2^{-2}).
$$

The unit conversion cancels because the slope is −2. Each 8 m square draws a Poisson count and truncated inverse-CDF diameters from 0.5 to 12 m by default. The multiplier $k_c$ is `crater_density`. For seed 42 on the 128 m square at the origin the catalog contains 5,206 crater centres against 5,197 expected, including 310 at least 2 m across against 316 expected. The counts include features underneath the optional pad. Real terrain can show secondary chains and clustered rays. This independent-centre prior does not model those correlations. [Minton et al. (2019)](https://doi.org/10.1016/j.icarus.2019.02.021) discuss the effects of distal ejecta on equilibrium.

1. For a diameter $D$, interpolate retention time on the Trask column of [Fassett et al. (2022), Table 1](https://doi.org/10.1029/2022JE007510) in log–log space. Representative lifetimes are 3.1 Myr at 1 m and 133.3 Myr at 10 m. Below 1 m, use the extrapolation $3.1 D^{2.1}$ Myr. The visible population assumes stationary incidence, ages uniform from zero to the retention time and a sharp visibility cutoff.
2. Draw an initial rim-to-floor depth ratio of 0.10 through 10 m or 0.11 above that, with Gaussian scatter of 0.02, clipped to 0.06–0.16 in hundredths. These means follow Table 2 in the same paper. The initial radial shape is a parabolic bowl with a Gaussian rim. For $u=2r/D$ and fresh ratio $q$, use $z/D=q[-0.8\max(1-u^2,0)+0.2\exp(-((u-1)/0.22)^2)]$.
3. Integrate the axisymmetric diffusion equation $\partial_t z=\kappa(z_{rr}+z_r/r)$ with a symmetric centre and fixed exterior at 2.5 crater radii. The solver uses $\Delta u=0.025$ and a dimensionless explicit step of 0.22. It caches the profiles until the depth ratio drops to 0.04. A crater's fraction of its retention time selects its profile, so effective diffusivity is calibrated by lifetime. The result progressively rounds the rim and fills the floor. Profiles add on overlap. This reduced model omits material transport between adjacent craters, subsequent excavation of older rims, and impact chronology.

Surface noise adds four smooth rotated value-noise bands at 2.7, 0.83, 0.31 and 0.13 m scales with amplitudes of 31, 13, 6 and 3 mm. These are adjustable engineering assumptions. Counts below about 10 m, sub-metre lifetimes and high-latitude transfer are uncertain.

## Loose rocks and crater ejecta

The sparse background uses the Surveyor VI fit from [NASA SLS-SPEC-159 Rev I, Table 3.4.1.4-1](https://ntrs.nasa.gov/citations/20210024522). Before truncation it gives $N(>d)=0.058d^{-2.51}$ per 100 m², or about 19 candidate rocks at least 10 cm across. Use 0.07–2 m diameters. This lander fit serves as a transferable scenario prior. No dedicated rock survey is assumed for the selected polar coordinates.

[Watkins et al. (2019)](https://doi.org/10.1029/2019JE005963) found that larger ejecta fragments concentrate near rims and young craters retain larger populations. [Rüsch et al. (2024)](https://doi.org/10.1029/2024JE008626) discuss broad power-law slopes in lunar ejecta fields. Applying those trends to much smaller fragments requires several choices.

| Quantity | Simulator assumption |
|---|---|
| Source crater | Diameter $D\ge1$ m and normalized age $f$ |
| Mean extra fragment count | $0.9D^2(1-f)^3$ before overlap removal |
| Location | Uniform azimuth and radial probability density proportional to $u^{-2}$ between 1 and 4 radii, giving areal density proportional to $u^{-3}$ |
| Diameter | Truncated cumulative exponent −3.2 and upper limit $\min(2,0.17D u^{-0.6})$ metres |
| Shape | Subdivided superellipsoid with eight randomized fracture planes, coherent surface chips, aspect ratio and burial |
| Height | Draw $0.46\pm0.18$ diameters, clip to 0.19–0.89, then add a 0.22-diameter base. Only fixed rocks have this base buried. |

The coefficients, radial extent and age dependence are tunable approximations. The large-boulder NAC measurements do not directly measure centimetre-scale fragments in south-polar regolith. `rock_density` scales both populations. Inspect `surface.rocks(x0, y0, x1, y1)` to retrieve each rock's source crater ID or `None` for the background. At the origin, the 128 m square using seed 42 and a 2.4 m pad contains 3,400 rocks ≥10 cm before LOD culling. Of these, 399 are synthetic ejecta.

### Rock contact and motion

Both the background and crater ejecta use the same size rule. The 25 cm transition is an engineering choice for a rover with 52 cm wheels. It does not predict whether a particular lunar rock is anchored.

| Generated diameter | Placement | Gazebo contact |
|---|---|---|
| Below 25 cm | A separate `loose_<seed>` model sits on the surface. Its initial height clears the sampled terrain by 0.5 mm. | Free rigid body under lunar gravity. It can slide, tip and roll on contact. |
| 25 cm and larger | The base extends about 22% of a diameter below the terrain at the centre. | Static collision mesh shared with the visible boulder, grouped by tile. |

For a loose rock, the generator checks the bottom of the collision shape and lower visual vertices against nearby terrain triangles, including adjacent tiles. The fitted box spans 85% of each horizontal extent and the full height of the visual mesh. A wheel can graze an outer chip before meeting the box. A box can also contact the wheel in a chipped recess. This approximation keeps dynamic contact inexpensive.

Mass equals closed mesh volume times an assumed density of 2,750 kg/m³. The inertia tensor uses a uniform box with that mass. The friction coefficient is 0.85. Rocks contact an undeformed support surface in [all three soil modes](soil.md#filtering-rock-and-regolith-contact). They do not dig ruts or fragment.

`lunar build` exports all visible loose rocks as independent bodies. During `lunar run`, Gazebo activates rocks within 6 m, checks the neighbourhood after 2 m of rover displacement and retains active rocks out to 8 m. This overlap avoids repeated activation near a boundary. Farther loose stones share static mesh batches until the rover approaches. The simulator retains each moved rock's last observed position and orientation in memory for the session. A reactivated stone starts from rest. The extra ray cameras and OS1 recast use the reported poses of moving rocks. See the [wheel drop test](validation.md#rock-contact-test) for a reproducible check.

### Rock geometry and level of detail

The clast generator subdivides a 20-face icosahedron. Each subdivision splits every triangle into four, giving 320, 1,280 or 5,120 triangles per visible rock. The seed fixes the superellipsoid exponent, eight clipping planes, aspect ratio, azimuth and exposure. Ejecta receive a higher shape exponent for more angular fragments. Three directional waves perturb the broad facets and three narrower bands cut chips into them. These details change the silhouette and cast shadows. Finer surface grain comes from material maps.

| Terrain pitch | Under 22 cm | 22 to under 60 cm | At least 60 cm |
|---|---:|---:|---:|
| 2.5 cm, fine inner ring | 1,280 | 5,120 | 5,120 |
| 5 or 6.25 cm | 320 | 1,280 | 5,120 |
| 12.5 cm, fast inner ring | 320 | 320 | 1,280 |
| 25 cm or coarser | 320 | 320 | 320 |

The triangle counts apply after culling. Each tile drops rocks smaller than the larger of 7 cm and 0.8 times its grid interval. For example, the standard outer ring contains rocks at least 40 cm across. Embedded rocks and isolated static specimens use the local pitch in the table. Loose bodies use a constant visual pitch of 6.25 cm in fast and standard modes, or 2.5 cm in fine mode. This preserves their shape as tile resolution changes. For studies of small obstacles near the wheels, prefer fine mode and inspect the culling limits.

Each clast is normalized against its highest-resolution shape. Coarser levels retain a subset of those same vertices. The clast's base follows the rendered ground triangle at its centre, including transition cells, so the absolute vertical position may still shift when the ground mesh changes. Cylindrical UVs are split at the wrap seam and at the poles. Area-weighted geometric normals are shared across duplicates to avoid a visible seam under grazing illumination.

**Measured at Mons Mouton.** The 128 m square centred on the start, using seed 42 and a 2.4 m cleared radius, produced the following rock meshes. The active column counts the subset of loose rocks initially within 6 m during a live run.

| Quality | Fixed | Loose | Active at launch | Fixed triangles | Loose visual triangles |
|---|---:|---:|---:|---:|---:|
| Fast | 54 | 176 | 14 | 21,120 | 61,120 |
| Standard | 139 | 541 | 34 | 87,680 | 191,360 |
| Fine | 139 | 541 | 34 | 99,200 | 765,440 |

The trade-off includes larger OBJ files and a larger ray-tracing acceleration structure. The automated terrain tests check closed surfaces after UV welding, consistent normals, nondegenerate UVs, per-level triangle counts, placement on slopes and persistence of displaced stones across window changes.

## Surface appearance and checks against real images

`write_materials` generates periodic tileable albedo, tangent-space normal and roughness maps. Albedo is sRGB-encoded. The other maps are linear. Set metalness to zero. Regolith UVs repeat every 2 m. Rock UVs wrap twice around the clast and receive a random offset. The two materials have different size spectra, grain fields and fractures. Nominal linear reflectance factors of 0.146 for regolith and 0.121 for rock, and roughness around 0.92 and 0.81, respectively, are appearance settings. Avoid applying those factors twice when using an absolute lunar reflectance model. See [photometry](photometry.md).

The two reference views are the 27 August 2023 crater and retraced path frames from ISRO's Chandrayaan-3 Pragyan navigation camera. [PRL's mission page](https://www.prl.res.in/ch3apxs/) shows additional contrasting local features. Shiv Shakti is at 69.37° S. Its highland surface is an analogue for texture tuning, outside the simulator's more southerly study area.

Run from the checkout root to download and verify both source JPEGs in memory. The optional cache allows later offline reproduction.

```sh
uv run --locked python -m tools.compare_pragyan --cache "$HOME/.cache/lunar-gazebo/pragyan"
uv run --locked python -m pytest -q tests/test_terrain.py tests/test_materials.py
```

The script pins the bytes of the [ISRO crater release](https://pbs.twimg.com/media/F4nOFc8bwAIhUFz?format=jpg&name=large) and a [SAPO-hosted copy of the path release](https://mb.web.sapo.io/8038080f9d57fccbb0899cb096077c6f5e66162f.jpg). Published photos remain with their respective rights holders. Area averaging gives a 512-row analysis grid at the original aspect ratio. The same foreground crop covers columns 35–196 and rows 325–435, zero-based, avoiding the sky, captions and wheel ruts. CV is the population standard deviation of display intensity divided by its mean. The second statistic is mean absolute horizontal first difference divided by the same mean.

| Sample | CV | Horizontal change / mean |
|---|---:|---:|
| Pragyan crater foreground | 0.3760 | 0.1961 |
| Pragyan path foreground | 0.3353 | 0.1677 |
| Initial texture test | 0.3006 | 0.1928 |
| Tuned regolith, seed 42 | 0.3517 | 0.1786 |

A rougher grain slope (RMS 0.15 → 0.18), a broader grain filter (0.67 → 1.08 reference texels) and reduced fine grit (0.10 → 0.05) brought both statistics inside the observed range. The diagnostic shades a 512² swatch with a cosine term at 10° elevation, adds a 0.006 display pedestal inside the lighting term and raises intensity to 1/2.2. The pedestal is confined to this comparison. The JPEG response, actual viewing geometry, pixel footprints and illumination differ from the swatch. This checks foreground contrast only. It cannot establish absolute reflectance, calibrated camera response, polar BRDF accuracy or site-specific rock density.
