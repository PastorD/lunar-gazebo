// Orthographic inspection view. The camera and Sun each rasterize the actual
// generated triangles. Preview-only lighting and grain keep edits interactive.
globalThis.paintRock = (() => {
  const rad = Math.PI / 180;
  const sp = Math.sin(27 * rad), cp = Math.cos(27 * rad);
  const side = Math.sqrt(0.75);
  const shadowSize = 640, shadowScale = 460;

  // A fixed lattice makes grain stick to the surface during camera orbits.
  const grid = new Float32Array(256 * 256);
  let seed = 42;
  for (let i = 0; i < grid.length; i++) {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    grid[i] = seed / 2147483648 - 1;
  }
  function noise(x, y) {
    const i = Math.floor(x), j = Math.floor(y);
    const a = i & 255, b = (i + 1) & 255;
    const c = (j & 255) << 8, d = ((j + 1) & 255) << 8;
    const u = x - i, v = y - j;
    return (grid[c+a]*(1-u) + grid[c+b]*u)*(1-v) + (grid[d+a]*(1-u) + grid[d+b]*u)*v;
  }
  // Sample decorrelated slices of the lattice for a solid rock texture.
  function stone(x, y, z, frequency) {
    const height = z*frequency, k = Math.floor(height), t = height-k;
    const a = x*frequency + k*79, b = y*frequency - k*31;
    return noise(a,b)*(1-t) + noise(a+79,b-31)*t;
  }

  // Both projections look down, so world Z orders the samples along each ray.
  // The initial Z = 0 plane clips the buried part of the rock in both views.
  function raster(xy, xyz, faces, width, height, depth, shading, normals, faceLight, edges) {
    for (let t = 0; t < faces.length; t += 3) {
      const i = 3*faces[t], j = 3*faces[t+1], k = 3*faces[t+2];
      const x0 = xy[i], y0 = xy[i+1];
      const ax = xy[j]-x0, ay = xy[j+1]-y0, bx = xy[k]-x0, by = xy[k+1]-y0;
      const det = ax*by - bx*ay;
      if (det >= -1e-8) continue;  // Back faces in screen coordinates (+Y down).
      const xmin = Math.max(0, Math.ceil(Math.min(x0, xy[j], xy[k])));
      const xmax = Math.min(width-1, Math.floor(Math.max(x0, xy[j], xy[k])));
      const ymin = Math.max(0, Math.ceil(Math.min(y0, xy[j+1], xy[k+1])));
      const ymax = Math.min(height-1, Math.floor(Math.max(y0, xy[j+1], xy[k+1])));
      const h0 = edges && -det / Math.hypot(ax-bx, ay-by);
      const h1 = edges && -det / Math.hypot(bx, by);
      const h2 = edges && -det / Math.hypot(ax, ay);
      for (let y = ymin; y <= ymax; y++) {
        for (let x = xmin; x <= xmax; x++) {
          const u = ((x-x0)*by - (y-y0)*bx) / det;
          const v = ((y-y0)*ax - (x-x0)*ay) / det;
          const w = 1-u-v;
          if (u < -1e-8 || v < -1e-8 || w < -1e-8) continue;
          const z = w*xyz[i+2] + u*xyz[j+2] + v*xyz[k+2];
          const p = y*width+x;
          if (z <= depth[p]) continue;
          depth[p] = z;
          if (shading) {
            const smooth = w*normals[i] + u*normals[j] + v*normals[k];
            shading[p] = 0.8*smooth + 0.2*faceLight[t/3];
          }
          if (edges) {
            const distance = Math.min(w*h0, u*h1, v*h2);
            edges[p] = Math.max(0, 1.1-distance) * 195;
          }
        }
      }
    }
  }

  return function paintRock(canvas, mesh, diameter, sunDegrees, orbitDegrees = 0, wire = false) {
    const w = canvas.width, h = canvas.height;
    const ctx = canvas.getContext('2d');
    const image = ctx.createImageData(w,h);
    const xyz = mesh.vertices.map(x => x / diameter), faces = mesh.faces;
    const exposure = mesh.exposure / diameter;
    const ca = Math.cos(orbitDegrees*rad), sa = Math.sin(orbitDegrees*rad);
    const s = Math.sin(sunDegrees*rad), c = Math.cos(sunDegrees*rad);
    const scale = Math.min(0.64*w, 0.85*h / (sp + exposure*cp));
    const center = 0.5*h + scale * 0.5*exposure*cp;
    const camera = new Float32Array(xyz.length), light = new Float32Array(xyz.length);
    const normals = new Float32Array(xyz.length);
    const shadowCenter = shadowSize/2 + shadowScale*0.5*exposure*c;
    for (let i = 0; i < xyz.length; i += 3) {
      const x = xyz[i], y = xyz[i+1], z = xyz[i+2];
      camera[i] = w/2 + scale*(sa*x - ca*y);
      camera[i+1] = center - scale*(sp*(ca*x + sa*y) + cp*z);
      light[i] = shadowSize/2 - shadowScale*(side*x + 0.5*y);
      light[i+1] = shadowCenter - shadowScale*(s*(0.5*x - side*y) + c*z);
    }

    // Area-weighted vertex normals share light across adjacent triangles.
    const faceLight = new Float32Array(faces.length / 3);
    for (let t = 0; t < faces.length; t += 3) {
      const i = 3*faces[t], j = 3*faces[t+1], k = 3*faces[t+2];
      const ax = xyz[j]-xyz[i], ay = xyz[j+1]-xyz[i+1], az = xyz[j+2]-xyz[i+2];
      const bx = xyz[k]-xyz[i], by = xyz[k+1]-xyz[i+1], bz = xyz[k+2]-xyz[i+2];
      const nx = ay*bz-az*by, ny = az*bx-ax*bz, nz = ax*by-ay*bx;
      faceLight[t/3] = (c*(-0.5*nx + side*ny) + s*nz) / Math.hypot(nx,ny,nz);
      for (const index of [i,j,k]) {
        normals[index] += nx;
        normals[index+1] += ny;
        normals[index+2] += nz;
      }
    }
    for (let i = 0; i < normals.length; i += 3) {
      const x = normals[i], y = normals[i+1], z = normals[i+2];
      normals[i] = (c*(-0.5*x + side*y) + s*z) / Math.hypot(x,y,z);
    }

    const depth = new Float32Array(w*h), shading = new Float32Array(w*h);
    const edges = wire && new Uint8Array(w*h);
    const shadow = new Float32Array(shadowSize*shadowSize);
    raster(light, xyz, faces, shadowSize, shadowSize, shadow);
    raster(camera, xyz, faces, w, h, depth, shading, normals, faceLight, edges);
    for (let y = 0; y < h; y++) {
      for (let x = 0; x < w; x++) {
        const p = y*w+x, z = depth[p];
        const right = (x - 0.5*w) / scale;
        const forward = ((center-y) / scale - z*cp) / sp;
        const a = forward*ca + right*sa, b = forward*sa - right*ca;
        const u = Math.round(shadowSize/2 - shadowScale*(side*a + 0.5*b));
        const v = Math.round(shadowCenter - shadowScale*(s*(0.5*a - side*b) + c*z));
        const dark = u >= 0 && u < shadowSize && v >= 0 && v < shadowSize
          && shadow[v*shadowSize+u] > z + (z ? 0.006 : 0);
        let value;
        if (z > 0) {
          const grain = stone(a,b,z,327);
          const veins = noise(7*a-4*z, 7*b+8*z) + 0.2*noise(31*a, 31*b-19*z);
          const mottling = stone(a,b,z,14) + 0.9*stone(a,b,z,69);
          const albedo = 1 + 0.15*mottling + 0.16*grain - 0.19*Math.max(0, 1-15*Math.abs(veins));
          const lit = dark ? 0 : Math.sqrt(Math.max(0, shading[p] + 0.075*grain));
          value = (15 + 13*Math.min(1,z*10) + 162*lit) * albedo;
          if (edges) value += (248-value) * edges[p] / 255;
        } else {
          const sand = 0.52*noise(327*a,327*b) + 0.4*noise(147*a,147*b) + 0.2*noise(55*a,55*b);
          value = dark ? 5 + 2*sand : 15 + 159*Math.sqrt(Math.max(0, s+0.22*sand));
        }
        const offset = 4*p;
        image.data[offset] = image.data[offset+1] = image.data[offset+2] = value;
        image.data[offset+3] = 255;
      }
    }
    ctx.putImageData(image, 0, 0);
    return w * diameter / scale;
  };
})();
