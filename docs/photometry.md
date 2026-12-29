# Direct sunlight and camera photometry

Use `hapke` for polar illumination experiments, `shkuratov` for a faster approximation with phase-dependent backscatter, and `lambert` for geometry checks. Choose an LROC mode to reproduce the empirical response of a specific orbital camera fit. The LROC phase limit matters when looking across the horizon.

## Choosing a model

| Model | Time for 65,536 samples | I/F at 30° incidence | I/F at 89° incidence | Features and limits |
|---|---:|---:|---:|---|
| `lambert` | 1.0 ms | 0.10392 | 0.00209 | Diffuse cosine law. No opposition surge or viewing dependence. |
| `lommel_seeliger` | 1.1 ms | 0.11138 | 0.00412 | Adds emission-angle dependence. Omits phase function and multiple scattering. |
| `lroc4` | 1.3 ms | 0.05075 | 0.00847* | Four-coefficient LROC NAC regression. Fast, but retains a nonzero limit at the terminator. |
| `lroc7` | 1.9 ms | 0.08760 | 0.00120* | Seven-coefficient NAC fit with a Lommel–Seeliger disk. Vanishes with grazing illumination for a fixed positive emission cosine. |
| `shkuratov` | 6.4 ms | 0.09166 | 0.00120 | Double-exponential phase and semi-empirical Akimov disk. The visible preset approximates the Hapke phase curve. |
| `hapke` | 11.0 ms | 0.09209 | 0.00131 | Resolves opposition, two-lobe scattering, isotropic multiple scattering and unresolved roughness. Needs local material calibration. |

Both columns use a nadir camera, so phase equals incidence. Values marked * extrapolate beyond the USGS recommended 15–65° phase interval. Neither LROC regression enforces BRDF reciprocity. Switching models can change the overall brightness because the coefficients originate from different data and bands. Keep exposure fixed and compare linear outputs when evaluating that change.

The timings are a CPU microbenchmark on a Xeon Platinum 8573C, Python 3.12 and NumPy 2.3.5. They measure `radiance_factor` alone, excluding geometry, ray casting, shadow queries, Gazebo and image encoding. Reproduce from the repository root with this command.

```bash
python - <<'PY'
import timeit
import numpy as np
from lunar_sim.photometry import MODELS, radiance_factor

rng = np.random.default_rng(3)
a, b = rng.uniform(0, 1, (2, 256, 256))
psi = rng.uniform(0, np.pi, a.shape)
g = np.arccos(a*b + np.sqrt((1-a*a)*(1-b*b))*np.cos(psi))
for model in MODELS:
    times = timeit.repeat(lambda: radiance_factor(a, b, g, model), repeat=9, number=5)
    print(model, np.median(times) * 1000 / 5, "ms")
PY
```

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

## Rendering the selected model

In `lunar run`, native Gazebo cameras produce RGB views of the complete scene using the generated PBR maps. Their directional light intensity is scaled by the solar disk fraction above the **initial** DEM horizon. It stays fixed as the rover moves. Nearby objects cast shadows. Regional rings do not cast OGRE shadows. Use this path for scene interaction and a low-cost preview.

The additional Embree renderer casts pinhole rays against terrain and rock meshes and evaluates the selected I/F model on each first hit. It interpolates normals and UVs, filters the albedo and tangent-space normals, and casts independent visibility rays against the terrain, including the distant ridges. Each visible solar sample contributes its own incidence and phase angles. With `--disc-samples 1` the Sun is a point at its centre. Higher counts sample a disk of angular radius 0.2666° with a deterministic golden-angle pattern. This matters when only the upper limb is above a ridge. Disk brightness is uniform. Set `--aa 2` or `--aa 3` for 4 or 9 primary rays per pixel. The linear I/F values are averaged before display mapping. The range map always uses the centre ray.

This branch omits the rover, other dynamic bodies, camera noise, multiply reflected light between surfaces and deformation of the visible ground. Both types of material use the selected common photometric law, modulated by their different texture maps. Rock mineralogy is unresolved. A zero value can indicate sky, an unlit facet or terrain shadow. Snapshot range is NaN for sky. For display, nonnegative linear values are multiplied by 8, compressed as `x/(1+x)` and encoded as 8-bit sRGB. Quantitative comparisons should use the float arrays.
