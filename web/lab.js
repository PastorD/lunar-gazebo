(() => {
  'use strict';
  const config = document.querySelector('.feature-inputs');
  if (!config) return;
  const {lifetimes, packs, cases} = JSON.parse(config.textContent);
  const preset = name => {
    const {kind, age, seed, ejecta, step} = cases[name];
    if (kind === 'crater') return {diameter: 4, age: age * 100, ratio: 10, sun: 8};
    return {seed, diameter: .8, step: step ?? .025, sun: 8, stage: 3,
            origin: ejecta ? 'ejecta' : 'background', orbit: 0, wire: false};
  };
  function scaleBar(canvas, width) {
    // Choose a 1, 2 or 5 unit bar covering roughly a fifth of the frame.
    const ctx = canvas.getContext('2d');
    const unit = 10 ** Math.floor(Math.log10(width * .26));
    const length = [5, 2, 1].find(m => m * unit <= width * .26) * unit;
    const px = length / width * canvas.width;
    ctx.fillStyle = '#101317c9';
    ctx.fillRect(16, 392, px + 28, 54);
    ctx.font = '19px monospace';
    ctx.fillStyle = '#fff';
    ctx.fillText(length >= 1 ? length + ' m' : Math.round(100*length) + ' cm', 30, 416);
    ctx.fillRect(30, 427, px, 3);
    for (const x of [30, 30+px-2]) ctx.fillRect(x, 422, 2, 12);
  }

  function saveGeometry(name, {vertices, faces}) {
    const lines = ['# Lunar Gazebo · metres · Z up', 'o ' + name];
    for (let i=0; i<vertices.length; i+=3) {
      lines.push(`v ${vertices[i]} ${vertices[i+1]} ${vertices[i+2]}`);
    }
    for (let i=0; i<faces.length; i+=3) {
      lines.push(`f ${faces[i]+1} ${faces[i+1]+1} ${faces[i+2]+1}`);
    }
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([lines.join('\n'), '\n'], {type: 'text/plain'}));
    a.download = name + '.obj';
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 30000);
  }

  for (const form of document.querySelectorAll('.lab')) {
    const kind = form.dataset.feature, inputs = form.elements;
    const canvas = form.querySelector('canvas'), stats = form.querySelectorAll('dd');
    const buttons = form.querySelectorAll('[data-preset]');
    const command = form.querySelector('code'), save = form.querySelector('.export');
    const getValue = name => inputs[name].type === 'checkbox' ? inputs[name].checked :
      inputs[name].type === 'select-one' ? inputs[name].value : inputs[name].valueAsNumber;
    function value(name, unit) {
      const n = getValue(name);
      inputs[name].parentElement.querySelector('output').value = n + unit;
      return n;
    }
    function refresh() {
      const d = value('diameter', ' m'), sun = value('sun', '°');
      let args, metrics;
      if (kind === 'crater') {
        const f = value('age', '%'), fraction = f/100, ratio = value('ratio', '%')/100;
        inputs.age.setAttribute('aria-valuetext', f + ' percent of lifetime');
        const t = lifetimes[Math.round(d*10)];
        const fresh = LunarGeometry.crater(d, ratio, 0, t);
        const {profile, age, lifetime} = LunarGeometry.crater(d, ratio, fraction, t);
        const relief = Math.max(...profile) - Math.min(...profile);
        const mean = d < 1 ? 0 : .9*d*d*(1-fraction)**3;
        metrics = [age.toFixed(3)+' Myr', lifetime.toFixed(2)+' Myr',
                   (relief*100).toFixed(1)+' cm', mean > 0 && mean < .01 ? '< 0.01' : mean.toFixed(2)];
        paintCrater(canvas, form.querySelector('svg'), d, fresh.profile, profile, sun);
        scaleBar(canvas, d*1.64);
        save.onclick = () => saveGeometry(`crater-${d}m-${f}pct`, LunarGeometry.craterMesh(d, profile));
        args = `--ratio ${ratio} --age ${fraction} --seed 5`;
      } else {
        const seed = value('seed', ''), orbit = value('orbit', '°');
        const ejecta = inputs.origin.value === 'ejecta', step = +inputs.step.value;
        const minimum = Math.max(.07, step*.8), culled = d < minimum;
        const warning = form.querySelector('.cull');
        warning.hidden = !culled;
        form.querySelector('details').hidden = culled;
        const mesh = LunarGeometry.rock(packs[seed], d, ejecta, step, +inputs.stage.value);
        if (culled) {
          warning.textContent = 'This grid removes rocks smaller than '+Math.round(minimum*100)+
            ' cm. Increase the diameter or select a finer grid.';
          mesh.faces = [];
        }
        let top = 0;
        for (let i=2; i<mesh.vertices.length; i+=3) top = Math.max(top, mesh.vertices[i]);
        metrics = [(mesh.faces.length/3).toLocaleString('en-US'), culled ? '—' : (100*top).toFixed(1)+' cm'];
        scaleBar(canvas, paintRock(canvas, mesh, d, sun, orbit, inputs.wire.checked));
        save.disabled = culled;
        save.onclick = () => saveGeometry(`rock-${seed}-${d}m-stage${+inputs.stage.value+1}`, mesh);
        args = `--seed ${seed} --step ${step}` + (ejecta ? ' --ejecta' : '');
      }
      stats.forEach((element, i) => element.textContent = metrics[i]);
      command.textContent = `uv run --locked python -m tools.feature ${kind} --diameter ${d} ${args} --sun ${sun} --native --out output/${kind}`;
      for (const button of buttons) {
        const match = Object.entries(preset(button.dataset.preset)).every(
          ([name, target]) => String(getValue(name)) === String(target));
        button.setAttribute('aria-pressed', String(match));
      }
    }
    for (const button of buttons) {
      button.onclick = () => {
        for (const [name,val] of Object.entries(preset(button.dataset.preset))) {
          if (inputs[name].type === 'checkbox') inputs[name].checked = val;
          else inputs[name].value = val;
        }
        refresh();
      };
    }
    let pending = false;
    form.addEventListener('input', () => {
      if (!pending) requestAnimationFrame(() => { pending = false; refresh(); });
      pending = true;
    });
    form.onsubmit = event => event.preventDefault();
    form.hidden = false;
    refresh();
  }
})();
