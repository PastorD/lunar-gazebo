// Browser geometry for the terrain guide. See lunar_sim/terrain.py and the
// numerical cross-checks in tests/test_geometry_js.py. All lengths in metres.
globalThis.LunarGeometry = (() => {
  'use strict';

  function lifetime(d) {
    if (d < 1) return 3.1 * d ** 2.1;
    const sizes = [1, 1.41, 2, 2.83, 4, 5.66, 8, 10, 11.31, 16, 20, 22.63, 32, 40];
    const myr = [3.1, 6.5, 14.5, 31.6, 46.9, 69.6, 103.3, 133.3, 157.9, 224.7, 275.9, 311.4, 453, 588.2];
    let i = 1;
    while (i < sizes.length && sizes[i] < d) i++;
    if (i === sizes.length) return myr[i - 1];
    // Keep NumPy's log-space interpolation order for half-frame age ties.
    const x0 = Math.log(sizes[i - 1]), y0 = Math.log(myr[i - 1]);
    const slope = (Math.log(myr[i]) - y0) / (Math.log(sizes[i]) - x0);
    return Math.exp(y0 + slope * (Math.log(d) - x0));
  }

  // Cache only the current sequence. Changing diameter or age reuses all frames.
  let ratio, frames;
  function diffuse(q) {
    let z = new Float64Array(101);
    for (let i = 0; i < 100; i++) {
      const r = i * 0.025;
      z[i] = q * (-0.8 * Math.max(1 - r*r, 0) + 0.2 * Math.exp(-(((r - 1) / 0.22) ** 2)));
    }
    frames = [z];
    ratio = q;
    while (Math.max(...z) - Math.min(...z) > 0.04) {
      // Axisymmetric Laplacian with a symmetric centre and a fixed outer edge.
      const next = new Float64Array(z.length);
      next[0] = z[0] + 0.88 * (z[1] - z[0]);
      for (let i = 1; i < 100; i++) {
        const a = z[i] - z[i - 1], b = z[i + 1] - z[i];
        next[i] = z[i] + 0.22 * (b - a + (b + a) / (2*i));
      }
      frames.push(next);
      z = next;
    }
  }

  function crater(diameter, freshRatio, ageFraction, referenceMyr) {
    // Match Python's rounding to hundredths, including the exact half at 0.125.
    const q = freshRatio === 0.125 ? 0.12 : Number(freshRatio.toFixed(2));
    if (!(diameter > 0 && q >= 0.06 && q <= 0.16)) throw new RangeError('Invalid crater size');
    if (ratio !== q) diffuse(q);
    // The guide supplies Python's exact retention time at each slider tick.
    const t = referenceMyr ?? lifetime(diameter);
    const age = Math.max(0, Math.min(1, ageFraction)) * t;
    const index = age / t * (frames.length - 1);
    // Python round() chooses the even index at an exact half-frame.
    const i = index % 1 === 0.5 ? 2 * Math.round((index - 0.5) / 2) : Math.round(index);
    return {profile: frames[i].map(z => z * diameter), lifetime: t, age};
  }

  // Keep the vertex order nested. Every coarser rock uses a prefix of the
  // same fine vertices and the same fine-mesh normalization as the simulator.
  const spheres = [];
  function sphere(depth) {
    if (spheres[depth]) return spheres[depth];
    let points, faces;
    if (depth === 0) {
      const g = (1 + Math.sqrt(5)) / 2;
      points = [
        [-1,g,0],[1,g,0],[-1,-g,0],[1,-g,0],[0,-1,g],[0,1,g],
        [0,-1,-g],[0,1,-g],[g,0,-1],[g,0,1],[-g,0,-1],[-g,0,1]
      ];
      faces = [
        0,11,5, 0,5,1, 0,1,7, 0,7,10, 0,10,11, 1,5,9, 5,11,4, 11,10,2, 10,7,6, 7,1,8,
        3,9,4, 3,4,2, 3,2,6, 3,6,8, 3,8,9, 4,9,5, 2,4,11, 6,2,10, 8,6,7, 9,8,1
      ];
    } else {
      const base = sphere(depth - 1);
      const midpoints = new Map();
      points = base.points.slice();
      faces = [];
      function mid(a, b) {
        const key = Math.min(a,b) * base.points.length + Math.max(a,b);
        if (!midpoints.has(key)) {
          midpoints.set(key, points.length);
          points.push(points[a].map((x,i) => x + points[b][i]));
        }
        return midpoints.get(key);
      }
      for (let i = 0; i < base.faces.length; i += 3) {
        const a = base.faces[i], b = base.faces[i + 1], c = base.faces[i + 2];
        const ab = mid(a,b), bc = mid(b,c), ca = mid(c,a);
        faces.push(a,ab,ca, b,bc,ab, c,ca,bc, ab,bc,ca);
      }
    }
    points = points.map(v => {
      const length = Math.hypot(...v);
      return v.map(x => x / length);
    });
    spheres[depth] = {points, faces: new Uint16Array(faces)};
    return spheres[depth];
  }

  function rockDepth(d, step) {
    if (step <= 0.025) return d >= 0.22 ? 4 : 3;
    if (step <= 0.0625) return d >= 0.60 ? 4 : d >= 0.22 ? 3 : 2;
    return step <= 0.125 && d >= 0.60 ? 3 : 2;
  }

  const amplitudes = [0.043, 0.028, 0.016, 0.034, 0.023, 0.013];
  function rock(pack, diameter, ejecta, step, stage = 3) {
    const mesh = sphere(rockDepth(diameter, step));
    const fine = sphere(rockDepth(diameter, 0.025));
    const vertices = new Float64Array(mesh.points.length * 3);
    const power = pack.power + (ejecta ? 1.7 : 0);
    const cs = Math.cos(pack.angle), sn = Math.sin(pack.angle);
    let radius = 0, top = -Infinity, bottom = Infinity;
    for (let i = 0; i < fine.points.length; i++) {
      const [x,y,z] = fine.points[i];
      let r = 1;
      if (stage >= 1) {
        r = (Math.abs(x)**power + Math.abs(y)**power + Math.abs(z)**power) ** (-1/power);
      }
      if (stage >= 2) {
        for (const plane of pack.cuts) {
          const dot = x*plane[0] + y*plane[1] + z*plane[2];
          r = Math.min(r, plane[3] / Math.max(dot, 0.001));
        }
      }
      if (stage >= 3) {
        let scale = 1;
        for (let j = 0; j < pack.waves.length; j++) {
          const w = pack.waves[j];
          const wave = Math.sin(x*w[0] + y*w[1] + z*w[2] + w[3]);
          scale += amplitudes[j] * (j < 3 ? wave : -Math.max(0, 1 - 2.5 * Math.abs(wave)));
        }
        r *= scale;
      }
      const u = r * (x*cs + y*pack.aspect*sn);
      const v = r * (y*pack.aspect*cs - x*sn);
      const h = r*z;
      radius = Math.max(radius, Math.hypot(u,v));
      top = Math.max(top, h);
      bottom = Math.min(bottom, h);
      if (i < mesh.points.length) {
        vertices[3*i] = u;
        vertices[3*i + 1] = v;
        vertices[3*i + 2] = h;
      }
    }
    const exposure = diameter * pack.exposure;
    const widthScale = diameter / (2*radius);
    const heightScale = (exposure + 0.22*diameter) / (top - bottom);
    for (let i = 0; i < vertices.length; i += 3) {
      vertices[i] *= widthScale;
      vertices[i + 1] *= widthScale;
      vertices[i + 2] = (vertices[i + 2] - top) * heightScale + exposure;
    }
    return {vertices, faces: mesh.faces.slice(), exposure};
  }

  // Cover the profile to 2.5 radii in every direction. Match the radial
  // sampling interval along the axes, including the centre and the rim.
  function craterMesh(diameter, profile) {
    const n = 2 * (profile.length - 1), stride = n + 1;
    const vertices = new Float64Array(3 * stride * stride);
    const faces = new Uint32Array(6 * n * n);
    for (let y = 0; y <= n; y++) {
      for (let x = 0; x <= n; x++) {
        const a = x - n/2, b = y - n/2, k = y*stride+x;
        const r = Math.hypot(a,b), i = Math.floor(r);
        const z = i < n/2 ? profile[i] + (r-i)*(profile[i+1]-profile[i]) : 0;
        vertices.set([2.5*diameter*a/n, 2.5*diameter*b/n, z], 3*k);
        if (x < n && y < n) {
          faces.set([k, k+1, k+stride+1, k, k+stride+1, k+stride], 6*(y*n+x));
        }
      }
    }
    return {vertices, faces};
  }

  return {crater, rock, craterMesh};
})();
