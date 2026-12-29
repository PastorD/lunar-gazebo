# Craters and rocks

[Open the interactive guide](https://pastord.github.io/lunar-gazebo/lab.html) · [Jump to rocks](#build-a-rock) · [Compare simulators and Apollo photos](#rock-comparison) · [Reproduce the renders](#reproduce-the-renders)

Move the Sun, wear down a rim or cut a rock into facets. The live previews use the simulator's geometry with simplified shading. The paired images below each generator are **saved camera frames** from six fixed scenes. Select a preset to recover the geometry behind a pair.

Use **OBJ ↓** to save the current shape in metres with Z up. The crater export covers 2.5 diameters across and excludes ejecta. The rock export includes the buried base and the selected construction stage. To get textures, lights and the simulation camera, open the Gazebo command under each preview.

## Erode a crater

Start with **Worn** and drag the age back to zero. Watch the rim sharpen and the shadow spread across the floor. Then raise the Sun while keeping the age fixed. The shadow shrinks even though the depth stays the same.

<!-- crater-lab -->

The dashed line shows the fresh bowl. The solid line tracks its current profile. Age runs from formation to the model's retention time. The solver smooths a parabolic bowl and raised rim until the rim-to-floor relief reaches about 4% of the diameter. Increasing the diameter increases the physical depth and the time this takes. The view rescales to keep the rim in frame.

For craters at least 1 m across, the expected number of ejecta fragments starts at 0.9 times the squared diameter in metres and falls with the cube of the remaining lifetime fraction. The readout gives the **mean before filtering**. The simulation samples an integer count, favors positions near the rim, then removes overlaps and fragments below the grid cutoff. The preview isolates the bowl. The camera frames include the surviving fragments.

### One 4 m crater at three ages

These views use a fresh depth ratio of 0.10, an 8° Sun and seed 5. Fragment counts cover the full 16 m square, including pieces outside the frame. The three scenes are separate draws under the same seed. A particular fragment does not necessarily persist between scenes.

**Fresh crater · 0.00 Myr · 40.0 cm relief · 18 fragments**

<div class="camera-pair">
<figure><a href="images/fresh-hapke.png"><img width="768" height="432" loading="lazy" src="images/fresh-hapke.png" alt="Fresh crater seen by the Hapke ray camera"></a><figcaption>Hapke ray camera</figcaption></figure>
<figure><a href="images/fresh-ogre.png"><img width="768" height="432" loading="lazy" src="images/fresh-ogre.png" alt="Fresh crater seen by the Gazebo Jetty · OGRE 2"></a><figcaption>Gazebo Jetty · OGRE 2</figcaption></figure>
</div>

Look at the fragment near the lower left of the fresh crater. Its long shadow is distinct in the Hapke frame and much shorter in the native frame. The upper crater wall also has a broader transition into shade in the native view. Both cameras used the same mesh and Sun direction.

**Worn crater · 16.415 Myr · 27.0 cm relief · 4 fragments**

<div class="camera-pair">
<figure><a href="images/worn-hapke.png"><img width="768" height="432" loading="lazy" src="images/worn-hapke.png" alt="Worn crater seen by the Hapke ray camera"></a><figcaption>Hapke ray camera</figcaption></figure>
<figure><a href="images/worn-ogre.png"><img width="768" height="432" loading="lazy" src="images/worn-ogre.png" alt="Worn crater seen by the Gazebo Jetty · OGRE 2"></a><figcaption>Gazebo Jetty · OGRE 2</figcaption></figure>
</div>

**Old crater · 44.555 Myr · 16.6 cm relief · 0 fragments**

<div class="camera-pair">
<figure><a href="images/old-hapke.png"><img width="768" height="432" loading="lazy" src="images/old-hapke.png" alt="Old crater seen by the Hapke ray camera"></a><figcaption>Hapke ray camera</figcaption></figure>
<figure><a href="images/old-ogre.png"><img width="768" height="432" loading="lazy" src="images/old-ogre.png" alt="Old crater seen by the Gazebo Jetty · OGRE 2"></a><figcaption>Gazebo Jetty · OGRE 2</figcaption></figure>
</div>

## Build a rock

This lab uses a static specimen so the silhouette and exposed height can be compared at the same pose. In a rover world, [stones below 25 cm](terrain.md#rock-contact-and-motion) rest on the terrain and can move under wheel contact. Larger boulders use the buried base shown here.

Choose **Block**. Step through **Construction step** to see how a smooth starting shape acquires flat faces and chipped edges. Turn on **Wireframe** and switch the terrain grid between 2.5 and 25 cm. Use **Orbit** to check the silhouette from all sides.

<!-- rock-lab -->

1. **Subdivide an icosahedron.** Each triangle splits into four. The preview keeps the chosen aspect ratio and burial at every stage so you can isolate changes to the surface.
2. **Square off the sides.** A seeded exponent transforms the sphere into a superellipsoid. Ejecta get a larger exponent. Switch origin at a fixed seed to isolate this effect.
3. **Cut eight planes.** Each random plane clips the surface where it intersects the rock. Some cuts may disappear behind other planes.
4. **Add chips and relief.** Three broad waves perturb the surface and three finer bands cut small grooves. The final mesh is rotated, scaled to the target diameter and sunk 0.22 diameters into the ground. Material maps supply finer grain in the camera frames.

The 64 seeds reuse the simulator's random shape coefficients. The exposed height readout measures the highest retained vertex above the plane. A coarser mesh keeps a subset of the fine vertices, so it can lose a peak. A grid that excludes a rock removes it entirely. See [terrain generation](terrain.md#loose-rocks-and-crater-ejecta) for the placement distributions, size limits and source papers.

### Three views at 80 cm diameter

The first example uses a background rock with seed 1. The second uses ejecta with seed 5. Both seed and origin change, so their height difference cannot be attributed to origin alone. The **last two** use the same seed, origin, Sun and camera. Switching to a 25 cm grid removes 15 of every 16 triangles. Compare the upper edge and the shadow at the foot of the block.

**Low rock · 5,120 triangles · 18.8 cm exposed**

<div class="camera-pair">
<figure><a href="images/low-hapke.png"><img width="768" height="432" loading="lazy" src="images/low-hapke.png" alt="Low rock seen by the Hapke ray camera"></a><figcaption>Hapke ray camera</figcaption></figure>
<figure><a href="images/low-ogre.png"><img width="768" height="432" loading="lazy" src="images/low-ogre.png" alt="Low rock seen by the Gazebo Jetty · OGRE 2"></a><figcaption>Gazebo Jetty · OGRE 2</figcaption></figure>
</div>

**Block · 5,120 triangles · 46.0 cm exposed**

<div class="camera-pair">
<figure><a href="images/block-hapke.png"><img width="768" height="432" loading="lazy" src="images/block-hapke.png" alt="Block seen by the Hapke ray camera"></a><figcaption>Hapke ray camera</figcaption></figure>
<figure><a href="images/block-ogre.png"><img width="768" height="432" loading="lazy" src="images/block-ogre.png" alt="Block seen by the Gazebo Jetty · OGRE 2"></a><figcaption>Gazebo Jetty · OGRE 2</figcaption></figure>
</div>

**Coarse block · 320 triangles · 45.5 cm exposed**

<div class="camera-pair">
<figure><a href="images/coarse-hapke.png"><img width="768" height="432" loading="lazy" src="images/coarse-hapke.png" alt="Coarse block seen by the Hapke ray camera"></a><figcaption>Hapke ray camera</figcaption></figure>
<figure><a href="images/coarse-ogre.png"><img width="768" height="432" loading="lazy" src="images/coarse-ogre.png" alt="Coarse block seen by the Gazebo Jetty · OGRE 2"></a><figcaption>Gazebo Jetty · OGRE 2</figcaption></figure>
</div>

## Rock comparison

### How do the rocks compare with Apollo photographs?

Open any image for a closer look. Compare the outline, the contact with the soil and the shape of the shadow. The Apollo sites are far from the south pole, and the lighting, scale and exposure vary between views. These photographs cannot establish polar rock density or calibrate reflectance.

<div class="comparison-grid">
<figure>
<a href="images/AS15-86-11670.jpg"><img src="images/AS15-86-11670.jpg" alt="A small white stone rests on a grey fragment just left of the survey tripod, with boot prints in the foreground." loading="lazy"></a>
<figcaption>Spur Crater, Apollo 15 Station 7. NASA, <a href="https://apollojournals.org/alsj/a15/images15.html#11670">AS15-86-11670</a>.</figcaption>
</figure>
<figure>
<a href="images/S71-42955.jpg"><img src="images/S71-42955.jpg" alt="A bright, irregularly chipped rock below a centimetre scale in the Lunar Receiving Laboratory." loading="lazy"></a>
<figcaption>The same sample, 15415, in the laboratory. NASA Johnson Space Center, <a href="https://images.nasa.gov/details/S71-42955">S71-42955</a>.</figcaption>
</figure>
</div>

**Look for the white tip.** The Genesis Rock is the small bright fragment on top of a darker rock left of the tripod. The [Apollo 15 science report, figure 5-101](https://ilrs.gsfc.nasa.gov/docs/2026/lunar/Apollo15-Preliminary_Science_Report_NASA-SP-289.pdf#page=163) identifies both pieces. In the lab, the centimetre scale reveals how small the bright fragment is. The generator seats each rock on the ground and uses a common rock material. It misses both the stacked contact and the strong mineral contrast in this example.

<div class="comparison-grid">
<figure>
<a href="images/block-hapke.png"><img src="images/block-hapke.png" alt="A single simulated block with a rounded shoulder, small chips along its crest and a shadow extending to the right." loading="lazy"></a>
<figcaption>Lunar Gazebo. A 0.8 m ejecta block, seed 5, 5,120 triangles, Hapke at 8° Sun elevation.</figcaption>
</figure>
<figure>
<a href="images/as17-140-21497.jpg"><img src="images/as17-140-21497.jpg" alt="Harrison Schmitt stands beside a split boulder with a deep shadow under a projecting slab." loading="lazy"></a>
<figcaption>Taurus–Littrow, Apollo 17 Station 6. NASA / Eugene Cernan, <a href="https://images.nasa.gov/details/as17-140-21497">AS17-140-21497</a>.</figcaption>
</figure>
</div>

**Trace the lower edge.** Schmitt gives the boulder scale. It exceeds the generator's 2 m limit and has a deep recess under the front slab. Our block has a rounder outline and a continuous base. More triangles resolve smaller chips on the same shape. A test of lidar visibility under an overhang would need a separate split mesh.

### How do other lunar simulations place rocks?

<div class="comparison-grid">
<figure>
<a href="images/fresh-hapke.png"><img src="images/fresh-hapke.png" alt="Small fragments cast narrow shadows around a fresh simulated crater." loading="lazy"></a>
<figcaption>Lunar Gazebo. A fresh 4 m crater, seed 5, with 18 generated fragments.</figcaption>
</figure>
<figure>
<a href="images/viper43-003.jpg"><img src="images/viper43-003.jpg" alt="VIPER among overlapping crater bowls with long, narrow rock shadows in the foreground." loading="lazy"></a>
<figcaption>VIPER RSIM. NASA Ames / Terry Fong, <a href="https://ntrs.nasa.gov/api/citations/20250002185/downloads/viper-2025-02-25.pdf?attachment=true#page=43">slide 43</a>.</figcaption>
</figure>
</div>

**VIPER RSIM.** Both scenes show thin rock shadows beside much wider crater shadows. The [VIPER terrain pipeline](https://ntrs.nasa.gov/api/citations/20250002185/downloads/viper-2025-02-25.pdf?attachment=true#page=49) adds fractal detail to a 1 m elevation grid down to 4 cm spacing, then adds craters and rocks using size distributions. Try aging the crater here with the seed fixed. The ejecta count falls as the rim softens, so fewer narrow shadows surround it.

<div class="comparison-grid">
<figure>
<a href="images/combined_0000.png"><img src="images/combined_0000.png" alt="Three overhead views. A rock casts a long shadow in the camera view. Depth and the cyan rock mask show only the rock itself." loading="lazy"></a>
<figcaption>Camera image, normalized depth and segmentation. NASA/JPL <a href="https://github.com/nasa-jpl/lunasynth/blob/b917e012c312730a81f4100460b8043ae01ac6a0/docs/combined_0000.png">LuNaSynth example</a>, <a href="lunasynth-LICENSE.txt">Apache 2.0</a>.</figcaption>
</figure>
</div>

**LuNaSynth.** The long dark streak in the first panel disappears in depth. The cyan mask shows how little of that area the rock occupies. JPL's [rock field generator](https://github.com/nasa-jpl/lunasynth/blob/b917e012c312730a81f4100460b8043ae01ac6a0/src/lunasynth/terrain_enhancement.py#L445-L466) samples diameters by cumulative area coverage and horizontal positions uniformly. Here, ejecta cluster near their source rim. To test shadow sensitivity, hold the geometry fixed and change Sun elevation. The camera shadow moves while the lidar still measures the same surface.

**OmniLRS.** The [Lunaryard view](https://raw.githubusercontent.com/wiki/OmniLRS/OmniLRS/media/env_img/lunaryard_husky_ex1.png) shows patches of stones separated by open ground. Its [40 m preset](https://github.com/OmniLRS/OmniLRS/blob/451397527b9b3228dedb8febbe772766c24c9ff6/cfg/environment/lunaryard_40m.yaml#L37-L103) places copies from an Apollo rock collection around random cluster centres. Lunar Gazebo generates each shape from its seed and records the source crater for each ejecta fragment.

## Reproduce the renders

The scene isolates a single feature on flat regolith, without a DEM, background scatter or terrain noise. The crater grid has 100 cells per diameter. Both cameras share a 50° horizontal field of view, 768 × 432 pixels, and a fixed pose for each feature family. The camera looks down 36° at craters and 27° at rocks. A low Sun makes shallow relief visible.

The Hapke camera traces terrain intersections with four subpixels and five solar samples. Gazebo uses OGRE 2 with the exported PBR materials and a directional light. The two paths have different exposure and shadow behavior. The [Gazebo capture run](https://github.com/PastorD/lunar-gazebo/actions/runs/52526821673) produced all six native frames. Its scene metadata matched the local Hapke run for each preset. Compare outlines and shadow placement before comparing brightness.

Run these commands from the repository root after [installing Gazebo Jetty and the project dependencies](../README.md).

```bash
uv run --locked python -m tools.feature crater --diameter 4 --ratio 0.10 --age 0.35 --seed 5 --sun 8 --native --out output/crater
uv run --locked python -m tools.feature rock --diameter 0.8 --seed 5 --ejecta --step 0.025 --sun 8 --native --out output/rock
uv run --locked python -m tools.feature gallery --native --out output/gallery
```

Open `hapke.png`, `ogre.png` and `feature.json` in the output directory. The gallery command creates one directory per preset. Pass `--case coarse` to recreate only the coarse block. Run `gz sim -r output/rock/feature.sdf` to inspect the exported scene and view `/feature/image` in Gazebo. Keep the world and its generated assets at the original path.

Without Jetty, omit `--native` to render only the Hapke frame. Use `--world` to also write the static SDF, OBJ meshes and textures without starting Gazebo. The crater's `--age` is a fraction from 0 to 1. The rock's `--step` is in metres.
