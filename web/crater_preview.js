// Orthographic view of the simulator's radial height field. Lengths in this
// renderer are divided by diameter so a change of size keeps the rim in frame.
globalThis.paintCrater = (() => {
  'use strict';
  function paint(canvas, svg, d, fresh, aged, sun) {
    const ctx = canvas.getContext('2d');
    const w = canvas.width, h = canvas.height, px = w / 1.64;
    const frame = ctx.createImageData(w, h);
    const q = aged.map(z => z / d);
    const pitch = 38 * Math.PI / 180, cp = Math.cos(pitch), sp = Math.sin(pitch);
    const el = sun * Math.PI / 180, slope = Math.tan(el);
    const ux = -0.5, uy = Math.sqrt(0.75); // horizontal direction toward the Sun
    function height(r) {
      const t = r * 80;
      if (t >= 100) return 0;
      const i = Math.floor(t);
      return q[i] + (q[i+1] - q[i]) * (t-i);
    }

    // Sweep from the sunlit side. Store the highest terrain intercept along
    // each parallel light ray. Axial symmetry lets us fold the second axis.
    const n = 512, bound = Math.ceil(1.35*n), stride = bound * 2 + 1;
    const horizon = new Float32Array(stride * (bound + 1));
    for (let j = 0; j <= bound; j++) {
      let high = -Infinity;
      for (let i = bound; i >= -bound; i--) {
        const z = height(Math.sqrt(i*i+j*j) / n);
        high = Math.max(z, high - slope / n);
        horizon[j * stride + i + bound] = high;
      }
    }

    // Project strips from the back toward the viewer. Nearer strips overwrite
    // farther ones when the wall hides part of the floor.
    for (let col = 0; col < w; col++) {
      const y = (w/2 - col) / px;
      let previous = -1;
      for (let k = -10; k <= h + 30; k++) {
        const x = (h/2 - k) / (px * sp);
        const r = Math.sqrt(x*x+y*y), z = height(r);
        const row = Math.round(k - z * cp * px);
        if (row >= 0 && previous < h && row > previous) {
          const g = (height(r+.009) - height(Math.abs(r-.009))) / .018;
          const u = ux*x + uy*y, v = Math.abs(uy*x - ux*y);
          const zmax = horizon[Math.round(v*n)*stride + Math.round(u*n) + bound];
          const cosine = Math.cos(el) * (slope - g*u / (r || 1)) / Math.sqrt(1+g*g);
          const visibility = Math.max(0, Math.min(1, 1.4 - (zmax-z)*800));
          const value = 14 + 210*Math.pow(Math.max(0, cosine)*visibility, .52);
          for (let b = Math.max(0, previous+1); b <= Math.min(row, h-1); b++) {
            const id = (b*w+col)*4;
            let hash = Math.imul(id ^ (id >>> 9), 0x7feb352d);
            hash = Math.imul(hash ^ (hash >>> 15), 0x846ca68b);
            const noise = (hash >>> 24) / 255 - .5;
            frame.data[id] = frame.data[id+1] = frame.data[id+2] = value * (1 + .55 * noise);
            frame.data[id+3] = 255;
          }
        }
        previous = row;
      }
    }
    ctx.putImageData(frame, 0, 0);

    // Label both the vertical scale and the horizontal extent of the section.
    const path = series => Array.from({length: 129}, (_, i) =>
      (i === 0 ? 'M' : 'L') + (16 + 3.5*i) + ' ' + (28 - 560*series[Math.abs(i-64)]/d)
    ).join(' ');
    svg.innerHTML = `<g stroke="#424b53" fill="none">
      <path d="M16 28H464 M100 5V102 M380 5V102" stroke-dasharray="3 4"/>
      <path d="${path(fresh)}" stroke="#bbc5ce" stroke-width="2" stroke-dasharray="5 4"/>
      <path d="${path(aged)}" stroke="#f0bd76" stroke-width="2.5"/>
      <path d="M16 116h22" stroke="#bbc5ce" stroke-width="2" stroke-dasharray="5 3"/>
      <path d="M103 116h22" stroke="#f0bd76" stroke-width="2.5"/></g>
      <g fill="#e1e4e6" font-size="15" font-family="system-ui">
      <text x="44" y="121">Fresh</text><text x="131" y="121">Current</text>
      <text x="464" y="121" text-anchor="end">${(d*1.6).toFixed(2)} m across · 2× vertical</text></g>`;
    svg.setAttribute('aria-label', 'Fresh and current rim profiles, vertical scale doubled, ' +
      (1.6*d).toFixed(2) + ' metres across');
  }
  return paint;
})();
