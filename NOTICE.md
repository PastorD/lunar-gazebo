# Data and attribution

This independent simulator uses the external [PROMISE reconstruction](https://github.com/PastorD/promise-rover-models/tree/181ec50ed5e2011c8b79cd304f948502c4434f7c) and follows the polar projection, sites and data conventions of [MoonFall drone models](https://github.com/PastorD/moonfall-drone-models/tree/d57265fd31329687578425bb28635d264e6365c2). Original rover visualization assets and reference imagery are credited to NASA/JPL-Caltech. See the upstream [PROMISE notice](https://github.com/PastorD/promise-rover-models/blob/main/NOTICE.md) and [MoonFall notice](https://github.com/PastorD/moonfall-drone-models/blob/main/NOTICE.md). No endorsement is implied. The external rover meshes and mission reference imagery remain outside this repository.

Lunar elevations are derived from NASA LRO/LOLA products distributed by the PDS Geosciences Node and NASA Goddard's Planetary Geodesy Data Archive. The simulated cover image uses this elevation data with procedural geometry, materials and computed photometry. [Terrain sources and image comparison](docs/terrain.md) include credits for the ISRO Chandrayaan-3 Pragyan reference frames. Model references and software terms are listed in the [simulator comparison](docs/comparison.md), [photometry](docs/photometry.md) and [soil](docs/soil.md) notes.

## Upstream code and documentation notice

The following notice applies to upstream material from the two model repositories. No separate distribution license has been selected for the new simulator code.

MIT License — newly written code and documentation only

Copyright (c) 2026 MoonFall drone models contributors
Copyright (c) 2026 PROMISE reconstruction contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

NASA source and derived visualization assets are excluded; see NOTICE.md.
