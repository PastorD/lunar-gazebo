# Data and attribution

This independent simulator generates a generic six-wheel rover from primitive shapes, including all sensor mounts and the modeled lidar aperture. No external rover mesh, description or sensor profile is distributed or required.

The polar sites and projection follow the data conventions of [MoonFall drone models](https://github.com/PastorD/moonfall-drone-models/tree/d57265fd31329687578425bb28635d264e6365c2). The projection, DEM loader and sensor pipeline are implemented here. The simulator does not redistribute upstream vehicle assets.

Lunar elevations are derived from NASA LRO/LOLA products distributed by the PDS Geosciences Node and NASA Goddard's Planetary Geodesy Data Archive. The gallery uses this elevation data with procedural geometry, materials and computed photometry. [Terrain sources and image comparison](docs/terrain.md) credit the ISRO Chandrayaan-3 Pragyan reference frames, which remain external. No agency endorsement is implied.

Model references and third-party software terms are listed in the [simulator comparison](docs/comparison.md), [photometry](docs/photometry.md) and [soil](docs/soil.md) notes. No distribution license has been selected for this simulator.

## Rock comparison images

The [terrain lab](docs/lab.md) includes five unmodified reference images in `docs/images/` for educational comparison. The [NASA media guidelines](https://www.nasa.gov/nasa-brand-center/images-and-media/) cover the Apollo photographs. Commercial reuse of images showing identifiable people may require separate permission.

| File | Credit and source |
|---|---|
| `AS15-86-11670.jpg` | NASA, Apollo 15 Station 7. [Apollo Lunar Surface Journal](https://apollojournals.org/alsj/a15/images15.html#11670), NASA original-film scan (OF300). |
| `S71-42955.jpg` | NASA Johnson Space Center, [Apollo 15 sample 15415](https://images.nasa.gov/details/S71-42955), medium JPEG. |
| `as17-140-21497.jpg` | NASA / Eugene A. Cernan, [Apollo 17 Station 6](https://images.nasa.gov/details/as17-140-21497), medium JPEG. |
| `viper43-003.jpg` | NASA Ames / Terry Fong, VIPER RSIM, slide 43 of [NTRS 20250002185](https://ntrs.nasa.gov/citations/20250002185). Embedded JPEG extracted from the presentation. US government work, public use permitted. |
| `combined_0000.png` | [NASA/JPL LuNaSynth](https://github.com/nasa-jpl/lunasynth/blob/b917e012c312730a81f4100460b8043ae01ac6a0/docs/combined_0000.png). Copyright © 2024 Jet Propulsion Laboratory. All rights reserved. Distributed under the [Apache License 2.0](docs/lunasynth-LICENSE.txt). |
