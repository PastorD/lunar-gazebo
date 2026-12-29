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
      ['DEM',s.grid ? '5 m · '+s.grid : '80 m']];
    get('values').replaceChildren();
    for (const [k,v] of values) {
      const field = document.createElement('div');
      for (const [tag,txt] of [['dt',k],['dd',v]]) {
        const node = document.createElement(tag); node.textContent = txt; field.append(node);
      }
      get('values').append(field);
    }
    get('command').textContent = 'uv run --locked lunar snapshot --site '+s.site+' --hour '+s.hour+' --season '+s.season+
      ' --yaw '+s.yaw+' --pitch '+s.pitch+' --seed '+s.seed+' --cameras left --quality fine --width 896 --aa 2 --disc-samples 5 --model hapke --out output/'+s.site;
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
