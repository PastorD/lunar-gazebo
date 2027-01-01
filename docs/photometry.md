# Direct sunlight and camera photometry

Use `hapke` for polar illumination experiments, `shkuratov` for a faster approximation with phase-dependent backscatter, and `lambert` for geometry checks. Choose an LROC mode to reproduce the empirical response of a specific orbital camera fit. The LROC phase limit matters when looking across the horizon.

## Choosing a model

[![Incidence, emission and phase at a surface hit. Six models predict different radiance factors at the same viewing geometry. The CPU traces rays and either the CPU or OpenGL shades them.](images/module-photometry.svg)](images/module-photometry.svg)

| Model | I/F at 30° incidence | I/F at 89° incidence | Features and limits |
|---|---:|---:|---|
| `lambert` | 0.10392 | 0.00209 | Diffuse cosine law. No opposition surge or viewing dependence. |
| `lommel_seeliger` | 0.11138 | 0.00412 | Adds emission-angle dependence. Omits phase function and multiple scattering. |
| `lroc4` | 0.05075 | 0.00847* | Four-coefficient LROC NAC regression. Fast, but retains a nonzero limit at the terminator. |
| `lroc7` | 0.08760 | 0.00120* | Seven-coefficient NAC fit with a Lommel–Seeliger disk. Vanishes with grazing illumination for a fixed positive emission cosine. |
| `shkuratov` | 0.09166 | 0.00120 | Double-exponential phase and semi-empirical Akimov disk. The visible preset approximates the Hapke phase curve. |
| `hapke` | 0.09209 | 0.00131 | Resolves opposition, two-lobe scattering, isotropic multiple scattering and unresolved roughness. Needs local material calibration. |

Both columns use a nadir camera, so phase equals incidence. Values marked * extrapolate beyond the USGS recommended 15–65° phase interval. Neither LROC regression enforces BRDF reciprocity. Switching models can change the overall brightness because the coefficients originate from different data and bands. Keep exposure fixed and compare linear outputs when evaluating that change.

## CPU and OpenGL compute

Choose the photometry backend independently of the surface model. This changes shading for `snapshot` and the additional live photometric cameras. This setting leaves native OGRE images, Embree intersections, texture filtering, shadow queries, lidar geometry and soil physics unchanged.

| Option | Execution | Use |
|---|---|---|
| `--backend cpu` | Vectorized NumPy, float64 arithmetic | Reference, CPU-only installations, or small batches |
| `--backend gpu` | GLSL compute under EGL with desktop OpenGL 4.3 | GPU runs. Fails when EGL is unavailable or selects a recognized software renderer. |
| `--backend gl` | Same compute shader, permits software drivers such as Mesa llvmpipe | Automated testing and cross-checks on headless machines |

First confirm the selected adapter in the log and `renderer.txt`. A Mesa driver can use either a physical GPU or software. On a headless host expose the appropriate devices and vendor EGL libraries to the process. Clear `LIBGL_ALWAYS_SOFTWARE` when measuring hardware. The benchmark records the renderer, vendor, driver and software classification. Check the renderer name as well as the classification when using virtual graphics devices.

```bash
uv run --locked lunar snapshot --site mouton --quality fast --cameras left \
  --width 320 --disc-samples 3 --compare --backend gpu --out output/gpu
uv run --locked python -m tools.benchmark_photo --samples 65536 --repeat 9 \
  --output output/benchmark.json
```

[The compute shader](../lunar_sim/gpu.py) launches groups of 128 invocations. Each input record is 48 bytes and contains the surface normal, albedo multiplier, view direction, visible fraction and light direction. Each output is a four-byte linear I/F sample. The renderer reuses two storage buffers on its rendering thread. The shader normalizes the directions, excludes unlit or invisible hits, evaluates the selected law and multiplies by albedo and visibility. It supports the same Hapke and Shkuratov parameter objects as the reference. For camera rendering, only shadow-tested hits enter the batch for each solar direction. Light integration and display encoding happen on the host.

The shader uses float32. For unit light and view directions **s** and **v**, it computes the half-angle sine and cosine from half the lengths of **s − v** and **s + v**. This retains angle information near opposition and near a phase of 180°. The Akimov disk uses the angular distance to the nearer limb to limit cancellation when emission approaches 90°. When both incidence and emission are essentially grazing, the Akimov exponent can amplify small errors in the scattering-plane geometry. Use the CPU reference for precision studies of that limit.

### Measured shading cost

**This run used Mesa llvmpipe on a Xeon Platinum 8573C. Both columns ran on the CPU.** The measurements establish shader correctness and transfer overhead on this host. A hardware speed comparison requires running the strict benchmark above on the target GPU.

Each row covers the same 65,536 lit and visible samples at a solar elevation of 5.5°, with varying slopes, view directions and albedos. Times are median wall times over nine alternating CPU and OpenGL trials after warm-up. CPU and GL totals both start with the same NumPy arrays and end with the result in host memory. The GL total includes float32 packing, upload, compute dispatch and blocking readback. The stages are separate synchronized trials, so their medians need not sum to the GL total. [Raw measurements](results/photo-benchmark.json) include RMS errors, versions and the seed.

| Model | NumPy ms | Software GL ms | Pack ms | Upload ms | Dispatch ms | Readback ms | Max absolute I/F difference |
|---|---:|---:|---:|---:|---:|---:|---:|
| `lambert` | 9.976 | 3.897 | 2.262 | 0.299 | 0.439 | 0.030 | 1.35e-08 |
| `lommel_seeliger` | 8.214 | 3.053 | 2.245 | 0.300 | 0.421 | 0.028 | 3.63e-07 |
| `lroc4` | 8.352 | 3.337 | 2.042 | 0.299 | 0.548 | 0.032 | 1.77e-07 |
| `lroc7` | 8.893 | 3.045 | 2.082 | 0.264 | 0.561 | 0.034 | 7.48e-07 |
| `shkuratov` | 15.598 | 3.831 | 2.124 | 0.308 | 0.618 | 0.031 | 3.96e-06 |
| `hapke` | 16.625 | 2.834 | 1.323 | 0.222 | 0.728 | 0.025 | 1.29e-07 |

Larger batches amortize dispatch overhead. High-resolution rendering can still be dominated by terrain intersections, shading inputs and shadow rays. This benchmark excludes those costs, image encoding, EGL startup and shader compilation. The shader has the same transfer volume for a simple diffuse law as for Hapke. Measure both the compute stage and the complete rendering workload when choosing a device.

To reproduce the software test on a Linux host with Mesa EGL and the software driver installed, run the following commands.

```bash
LIBGL_ALWAYS_SOFTWARE=1 uv run --locked pytest -q tests/test_gpu.py
LIBGL_ALWAYS_SOFTWARE=1 uv run --locked python -m tools.benchmark_photo \
  --allow-software --samples 65536 --repeat 9 --output output/software.json
```

The [tests](../tests/test_gpu.py) cover all six laws, incidence and emission as low as 0.0001° above the horizon, opposition, zero illumination, custom parameters, broadcast arrays and partial work groups. A paired Mons Mouton camera test at 320 × 180 pixels with the fast mesh and three solar directions produced a maximum absolute difference of 1.96 × 10⁻⁶ I/F or less across the six images. Agreement between implementations checks numerical consistency. It cannot establish the accuracy of the physical coefficients.

## Site, time and season

The site uses planetocentric latitude and east-positive longitude. Local solar time spans 24 equal parts of one lunar synodic day, approximately 29.53 Earth days. Local noon is 12. The season angle is solar longitude from the Moon's northward equinox. Use 90° for northern summer and 270° for southern summer. Both inputs wrap periodically.

The Sun's declination is `asin(sin(1.542°) sin(season))`. The hour angle is `15° (local_hour − 12)`. At a **fixed local solar time**, changing longitude changes subsolar longitude without changing the local elevation or azimuth. To compare sites at the same instant, add the eastward longitude difference divided by 15° to the original local hour.

```python
import numpy as np
from lunar_sim.sun import sun_position, solar_visibility
from lunar_sim.photometry import shade

sun = sun_position(-89, 15, 12, 270)
print(sun.elevation_deg)  # 2.542°
print(sun.azimuth_deg)    # 0°, clockwise from north
light_direction = -sun.direction  # SDF directional light propagation

# Illustrate two identical horizontal patches behind ridges at different elevations.
normals = np.array([[0, 0, 1], [0, 0, 1]])
fraction = solar_visibility(sun.elevation_deg, horizon_deg=[2, 3])
linear_if = shade(normals, sun.direction, [0, 0, 1], "hapke", visibility=fraction)
```

The ENU axes are east, north and up. At a pole the selected longitude defines the grid meridian. A site at the exact south pole has a constant summer-solstice solar elevation of 1.542° over the full local day. A 2° ridge can therefore block direct sunlight there even at noon. `solar_visibility` is a helper for a uniform disk with 0.2666° angular radius cut by a locally straight ridge. It takes an externally computed horizon and approximates partial illumination by a scalar fraction. For jagged skylines or sunrise on a slope, sample several directions across the disk and average the individually shadow-tested results.

The independent time and season controls are suitable for controlled sweeps. For an actual UTC lighting prediction use ephemerides and the time-dependent lunar orientation to compute the ENU vector, then pass that vector to `shade`. The analytic controls omit libration, precession, eclipses, changing Sun distance and orbital eccentricity. See [NASA HLS-UG-001, §9 and lunar orbit table](https://ntrs.nasa.gov/citations/20210010030) and [NASA's south pole illumination map](https://science.nasa.gov/photojournal/south-pole-illumination-map/).

## Radiometry and geometry

`shade(normals, sun, view, model, ...)` accepts broadcastable vectors with a last dimension of three. Both directions point from a surface hit towards the source and camera. For a camera ray from the lens into the scene, negate the ray for `view`. All three vectors must use the same coordinate system. Zero vectors, back faces and unilluminated facets produce zero direct light. Supply `visibility` in [0, 1] from a separate shadow pass. `relative_albedo` scales the returned radiance and should average one for a reference material. Use linear texture values for this multiplier.

The lower-level `radiance_factor(mu0, mu, phase_rad, model)` uses the cosines of incidence and emission and the Sun–hit–camera angle in **radians**. I/F equals π times radiance divided by irradiance on a plane perpendicular to the solar beam. The result already includes incidence dependence. Multiplying it by another diffuse cosine, an already-lit RGB pixel or a second PBR response would distort the photometry. For a BRDF in inverse steradians divide I/F by π times the incidence cosine on the lit face.

These functions evaluate direct single-band radiance. Terrain shadowing, surface-to-surface scattering, Earthshine, camera optics, spectral response, exposure, noise and tone mapping are separate operations. A Gazebo PBR material alone does not evaluate these equations. The camera path needs surface normals, directions and visibility. Lidar intensity also requires its own active-source and receiver model.

## Equations and calibration

- **Fast references.** With `u=cos(i)` and `v=cos(e)`, both fast laws use a nominal normal albedo `A=0.12`. Lambert returns `A u` and Lommel–Seeliger returns `2 A u/(u+v)`. This shared value is a comparison setting.
- **LROC NAC.** The 2014 function is `exp(A0 + A1 g + A2 v + A3 u)`. The 2019 function multiplies `u/(u+v)` by `exp(B0 + B1 g² + B2 g + B3 √g + B4 v + B5 u + B6 u²)`. Both use degrees internally. The coefficients in [photometry.py](../lunar_sim/photometry.py) come from [USGS ISIS lronacpho](https://isis.astrogeology.usgs.gov/9.0.0/Application/presentation/Tabbed/lronacpho/lronacpho.html). [Boyd, Robinson & Stopar (2014), Eq. 1](https://www.hou.usra.edu/meetings/lpsc2014/pdf/2826.pdf) describes the four-term fit. The [Boyd, Robinson & Sato WAC work](https://www.lpi.usra.edu/meetings/lpsc2012/pdf/2795.pdf) and [Sato et al. (2014) WAC Hapke maps](https://doi.org/10.1002/2013JE004580) are distinct products. The latter cover only 70°S to 70°N.
- **Hapke.** The implementation uses the two-term Henyey–Greenstein phase function with backward weight `(1+c)/2`, shadow-hiding factor `1 + B0/(1 + tan(g/2)/h)`, isotropic multiple scattering `H(u_eff) H(v_eff) − 1` and the piecewise rough-surface correction. See [Hapke (1984)](https://doi.org/10.1016/0019-1035(84)90054-X) and [Villa, McMahon & Nesnas (2023), Appendix A](https://www-robotics.jpl.nasa.gov/media/documents/Villa_ea_Image_Rendering_AAS_GNC_2023.pdf). The highland proxy uses [Kloos (2021), Table 3.1, 500–600 nm](https://yorkspace.library.yorku.ca/server/api/core/bitstreams/f56949ec-b098-42a9-adfb-8dee5d537e41/content#page=74). Values are `w=0.35, b=0.24, c=0.35, B0=1.75, h=0.08, mean slope=23.4°`. Porosity factor is one. The fitted opposition term includes the surge without an additional coherent backscatter term. Reduce the unresolved slope parameter if the mesh already resolves that roughness.
- **Shkuratov.** The model uses the photometric phase and disk formulation, separate from the mineral-mixture spectral model. See [Walker et al. (2024), Eqs. 4, 6 and Table 1](https://doi.org/10.3847/PSJ/ad4467) for the Shkuratov et al. phase convention. The Akimov disk uses highland exponent `ν g/(π−g)` with `ν=0.52`. The phase curve is `(exp(−μ1 g) + m exp(−μ2 g))/(1+m)`, with g in radians. The visible default uses a least-squares fit to the default Hapke response at `i=e=g/2` for 0° through 120° in 1° steps. The disk is unity on this bisector. Fixing normal albedo at the 0° response gives `μ1=8.81182507, μ2=0.68551902, m=2.18475704` and RMS I/F difference 0.00105 **on that curve only**. This measures consistency between the two models. For a separate observed near-infrared phase fit use `parameters=ShkuratovParameters.lola_1064(normal_albedo=...)` with a measured 1064 nm normal albedo. That fit describes passive illumination.

Use `parameters=HapkeParameters(...)` or `parameters=ShkuratovParameters(...)` on either Python entry point to change material parameters. None of the presets is a site-specific fit to polar ice, fresh ejecta or exposed rock.

## Rover spotlights

Use `--headlights` with the reference rover for [night driving](validation.md#front-cameras-at-lunar-midnight). The [shared light definition](../lunar_sim/lights.py) places a source at each front corner, 0.90 m forward, 0.46 m left and right, and 0.33 m above the chassis origin. Both aim 16° down. Gazebo receives two shadow-casting spotlights attached to the body. The separate ray tracer transforms the same lights with the chassis pose at each exposure.

For each visible surface hit, the ray tracer tests the segment to each emitter against terrain and rocks. Objects beyond the source cannot block it. For distance `d` in metres, beam angle `θ` off axis and relative intensity `P`, the contribution is the selected surface law evaluated **toward that lamp**, multiplied by

```text
u = clamp((cos θ − cos 38°) / (cos 14° − cos 38°), 0, 1)
weight = (P / 5) × u^1.5 / (1 + 0.09 d + 0.64 d²)
```

Set the weight to zero for blocked paths and at 24 m or farther. The two lamp contributions add to direct sunlight before display mapping. Solar disk samples affect only sunlight. The CPU and OpenGL paths use the same per-hit directions and weights. With solar illumination below the local horizon, this model has no diffuse skylight or Earthshine.

`--headlight-intensity` defaults to 15 per lamp. The reference solar intensity is 5. These are relative simulator settings. The stored float image with lamps enabled includes artificial illumination normalized to the solar reference. It cannot be interpreted as a solar-only reflectance measurement or used to infer lamp lumens. The native PBR and photometric images have different brightness responses.

## Rendering the selected model

In `uv run --locked lunar run`, native Gazebo cameras produce RGB views of the complete scene using the generated PBR maps. Their directional light intensity is scaled by the solar disk fraction above the **initial** DEM horizon. It stays fixed as the rover moves. Nearby objects cast shadows. Regional rings do not cast OGRE shadows. Use this path for scene interaction and a low-cost preview.

The additional Embree renderer casts pinhole rays against terrain and rock meshes and evaluates the selected I/F model on each first hit. It interpolates normals and UVs, filters the albedo and tangent-space normals, and casts independent visibility rays against the terrain, including the distant ridges. Each visible solar sample contributes its own incidence and phase angles. With `--disc-samples 1` the Sun is a point at its centre. Higher counts sample a disk of angular radius 0.2666° with a deterministic golden-angle pattern. This matters when only the upper limb is above a ridge. Disk brightness is uniform. Set `--aa 2` or `--aa 3` for 4 or 9 primary rays per pixel. The linear I/F values are averaged before display mapping. The range map always uses the centre ray.

Live camera and OS1 rays use the same reported poses for [moving stones](terrain.md#rock-contact-and-motion). Their updated meshes affect both direct observations and shadows. With `lunar run --soil scm`, [tire tracks](soil.md#visible-tire-tracks) change the ground geometry, normals, albedo and shadows in both camera paths. This branch omits the rover, unrelated moving objects, camera noise and multiply reflected light between surfaces. Both types of material use the selected common photometric law, modulated by their different texture maps. Rock mineralogy is unresolved. A zero value can indicate sky, an unlit facet or terrain shadow. Snapshot range is NaN for sky. For display, nonnegative linear values are multiplied by 8, compressed as `x/(1+x)` and encoded as 8-bit sRGB. Quantitative comparisons should use the float arrays.

### Rock shadows

The dark slope on the right of this Mons Mouton view contains three rocks. At a solar elevation of 5.51°, a slope can face away from the Sun while a stone on it receives sunlight across most of its visible face. On the rightmost boulder the shaded base blends into the black soil. Both images use the same camera pose, rocks, terrain, exposure and Hapke parameters.

| Facet visibility · default | Ground visibility · optional |
|---|---|
| [![Three rocks with different amounts of direct sunlight on the right slope.](images/mouton-facet-shadows.png)](images/mouton-facet-shadows.png) | [![The same rocks follow the shadow of the terrain beneath them.](images/scm-mouton-hapke.png)](images/scm-mouton-hapke.png) |

- **`--rock-shadows facet`** tests the line from each visible point on a rock to each solar sample. A single triangle can be partly shaded. The terrain test starts at the reconstructed surface point. Only the test against other rock triangles uses a small normal offset to avoid self-intersection. Keeping the two tests separate prevents that offset from moving the projected terrain shadow.
- **`--rock-shadows ground`** also requires sunlight to reach the soil directly below that point. This visual approximation can darken physically exposed surfaces. It uses additional rays against the terrain, including tire tracks and distant ridges. Stones are excluded from this extra test so they cannot suppress their own light by shading the ground.

Both modes apply to fixed and moving rocks in all six photometric models, with CPU or OpenGL shading. The selection affects linear I/F and its 8-bit preview. Camera depth, lidar, dynamics and native Gazebo OGRE lighting are independent of this setting. `lunar-collect` accepts the same flag or `rock_shadows = "ground"` in the campaign TOML. Use a fresh output directory when changing shadow modes.

#### Checking the shadow line

[![The rightmost boulder's blue base is hidden against the soil. All 179 of its terrain-blocked camera pixels are black. The smaller lower stone is 96 percent lit.](images/mouton-shadow-projection.svg)](images/mouton-shadow-projection.svg)

For this check we used the [reverse drive](soil.md#visible-tire-tracks), the 7.248 s head pose and the final 8 s terrain and stone snapshot. The 640 × 360 frame uses one camera sample per pixel and one ray to the center of the Sun. We independently sliced the terrain triangles along the vertical plane through each rock hit and the Sun. At horizontal distance `d` toward the Sun, an edge at elevation `z` projects back to `z − d tan(elevation)`. The highest projected edge determines the shadow boundary. Subtract the soil height under that hit to read the shadow depth in the figure.

Of 626 visible rock pixels, **all 191 below the terrain shadow boundary were black**. The upper stone had 12 terrain-blocked pixels, the lower one had none and the clipped boulder had 179. Other dark pixels include surfaces facing away from the light. At the lower stone, the shadow reached about 3 mm above the soil while the lowest visible sample was 4.8 mm high. A 96% lit face is consistent with that shallow shadow. These counts describe the part of each rock seen by the camera.

The [projection tests](../tests/test_shadow_bias.py) sweep a sloping ridge shadow across one triangle, check two samples 0.2 mm apart on a rock 1 km from the origin, and cover partial solar visibility and self-shadowing on a chipped stone.
