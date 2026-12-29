# Data and attribution

This independent simulator generates a generic six-wheel rover from primitive shapes, including all sensor mounts and the modeled lidar aperture. No external rover mesh, description or sensor profile is distributed or required.

The polar sites and projection follow the data conventions of [MoonFall drone models](https://github.com/PastorD/moonfall-drone-models/tree/d57265fd31329687578425bb28635d264e6365c2). The projection, DEM loader and sensor pipeline are implemented here. The simulator does not redistribute upstream vehicle assets.

Lunar elevations are derived from NASA LRO/LOLA products distributed by the PDS Geosciences Node and NASA Goddard's Planetary Geodesy Data Archive. The gallery uses this elevation data with procedural geometry, materials and computed photometry. [Terrain sources and image comparison](docs/terrain.md) include credits for the ISRO Chandrayaan-3 Pragyan reference frames. Mission reference images are not bundled. No agency endorsement is implied.

Model references and third-party software terms are listed in the [simulator comparison](docs/comparison.md), [photometry](docs/photometry.md) and [soil](docs/soil.md) notes. No distribution license has been selected for this simulator.
