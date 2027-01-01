const asset = path => window.assets ? window.assets[path] : path;
const get = id => document.getElementById(id);
if (get('sites')) {
  const sites = JSON.parse(get('sites').textContent);
  const buttons = Array.from(document.querySelectorAll('.place'));
  function show(index) {
    const s = sites[index];
    const location = n => Math.abs(n).toFixed(3) + '°';
    get('open').href = get('frame').src = asset('images/' + s.site + '-hapke.png');
    if (window.assets) get('open').download=s.site+'-hapke.png';
    get('frame').alt = 'Simulated left stereo camera at ' + s.name;
    get('counter').textContent = String(index+1).padStart(2,'0') + ' / 08';
    get('name').textContent = s.name;
    buttons.forEach((b,i) => b.setAttribute('aria-pressed',String(i===index)));
    const values = [['LATITUDE',location(s.lat)+' S'],['LONGITUDE',location(s.lon)+(s.lon < 0 ? ' W' : ' E')],
      ['HEIGHT',s.datum.toLocaleString('en-US')+' m'],['SOLAR HOUR',s.hour+':00'],['SUN ELEV.',s.elevation.toFixed(2)+'°'],
      ['DEM',s.grid ? '5 m · '+s.grid : '80 m · LOLA']];
    get('values').replaceChildren();
    for (const [k,v] of values) {
      const field = document.createElement('div');
      for (const [tag,txt] of [['dt',k],['dd',v]]) {
        const node = document.createElement(tag); node.textContent = txt; field.append(node);
      }
      get('values').append(field);
    }
    get('command').textContent = 'uv run --locked lunar snapshot --site '+s.site+' --hour '+s.hour+' --season '+s.season+
      ' --yaw '+s.yaw+' --camera-mount mast --pitch '+s.pitch+' --seed '+s.seed+' --cameras left --quality fine --width 896 --aa 2 --disc-samples 5 --model hapke --out output/'+s.site;
  }
  buttons.forEach((b,i) => {
    b.onclick = () => show(i);
    b.onkeydown = e => {
      const direction = {ArrowUp:-1,ArrowLeft:-1,ArrowRight:1,ArrowDown:1}[e.key];
      if (!direction) return;
      e.preventDefault();
      const next = (i+direction+sites.length)%sites.length;
      buttons[next].focus(); show(next);
    };
  });
  show(0);
  for (const [key, side] of [['left','before'],['right','after']]) {
    const select = get(key);
    select.onchange = () => {
      get(side).src = asset('images/mouton-'+select.value+'.png');
      get(side).alt = select.selectedOptions[0].textContent;
    };
    select.onchange();
  }
  const divider = get('divider');
  divider.oninput = () => divider.parentElement.style.setProperty('--pct',divider.value+'%');
  divider.oninput();
}

// The build embeds the measured series so file:// and offline copies also work.
const traverse = document.querySelector('.traverse');
if (traverse) {
  const {models, config} = JSON.parse(traverse.querySelector('script').textContent);
  const runs = [models.rigid, models['bekker-wong'], models.scm];
  const times = runs[0].time_s;
  const metric = traverse.querySelector('select');
  const range = traverse.querySelector('input');
  const svg = traverse.querySelector('svg');
  const time = traverse.querySelector('output');
  const readouts = traverse.querySelectorAll('.readings span');
  const colors = ['#f0bd76', '#b6a4ff', '#64d8cc'];
  const dash = ['', '10 5', '3 4'];
  range.max = range.value = times.length - 1;
  traverse.hidden = false;
  function refresh() {
    const index = Number(range.value);
    const lines = runs.map(run => metric.value === 'gap'
      ? times.map((t,i) => config.speed*t - run.east_m[i])
      : run[metric.value]);
    const values = lines.flat();
    const step = metric.value === 'east_m' ? 4 : metric.value === 'gap' ? 1 : 0.2;
    const min = Math.floor(Math.min(0,...values)/step)*step;
    const max = Math.ceil(Math.max(step,...values)/step)*step;
    const width = Math.max(320,svg.clientWidth);
    const x = t => 55+(width-78)*t/times.at(-1);
    const y = v => 197-178*(v-min)/(max-min);
    svg.setAttribute('viewBox','0 0 '+width+' 230');
    svg.setAttribute('aria-label',metric.selectedOptions[0].textContent+' in metres over time');
    svg.replaceChildren();
    function draw(tag, attrs, text='') {
      const node = document.createElementNS('http://www.w3.org/2000/svg',tag);
      for (const [k,v] of Object.entries(attrs)) node.setAttribute(k,v);
      node.textContent = text;
      svg.append(node);
    }
    for (let tick = min; tick <= max+1e-6; tick += step) {
      draw('line',{x1:x(0),x2:x(times.at(-1)),y1:y(tick),y2:y(tick),stroke:'#414955'});
      draw('text',{x:45,y:y(tick)+4,'text-anchor':'end'},Number(tick.toFixed(1))+' m');
    }
    for (let t = 0; t <= times.at(-1); t += (width < 465 ? 6 : 3))
      draw('text',{x:x(t),y:221,'text-anchor':'middle'},t+' s');
    const cursor = x(times[index]);
    draw('line',{x1:cursor,x2:cursor,y1:10,y2:199,stroke:'#b3b9c1'});
    time.textContent = times[index].toFixed(2)+' s';
    range.setAttribute('aria-valuetext',time.textContent);
    lines.forEach((v,j) => {
      const points = v.map((value,i) => x(times[i])+','+y(value)).join(' ');
      draw('polyline',{points,fill:'none',stroke:colors[j],'stroke-width':2.5,'stroke-dasharray':dash[j]});
      draw('circle',{cx:cursor,cy:y(v[index]),r:4.5,fill:colors[j],stroke:'#101317'});
      readouts[j].textContent = v[index].toFixed(3)+' m';
      readouts[j].parentElement.style.color = colors[j];
    });
  }
  metric.onchange = range.oninput = refresh;
  new ResizeObserver(refresh).observe(svg);
  refresh();
}
