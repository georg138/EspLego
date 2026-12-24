'use strict';
const $ = (s, r = document) => r.querySelector(s);
const NS = 'http://www.w3.org/2000/svg';
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const el = (tag, attrs = {}, text) => {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (text !== undefined) e.textContent = text;
  return e;
};
const sv = (tag, attrs = {}) => {
  const e = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  return e;
};

// ------------------------------------------------------------------ tabs
for (const b of document.querySelectorAll('#tabs button')) {
  b.onclick = () => {
    for (const x of document.querySelectorAll('#tabs button')) x.classList.toggle('on', x === b);
    for (const s of document.querySelectorAll('main > section')) s.hidden = s.id !== 'tab-' + b.dataset.tab;
    if (b.dataset.tab === 'map') { drawMapInto('#editmap', geo, editMap); loadSnaps(); }
    if (b.dataset.tab === 'runs') loadRuns();
  };
}

// ------------------------------------------------------------------ map drawing
// geometry (display frame, y up): the SVG's world group flips y, so headings turn counter-clockwise.
const KIND = ['k0', 'k1', 'k2', 'k3', 'k4'];
function drawMap(svg, g) {
  svg.replaceChildren();
  const m = { svg, g, train: null, world: sv('g', { transform: 'scale(1,-1)' }) };
  svg.appendChild(m.world);
  if (!g) return m;
  let [x0, y0, x1, y1] = g.bounds;
  if (!(x1 > x0) || !(y1 > y0)) { x0 = y0 = -50; x1 = y1 = 50; }
  const pad = 22, w = x1 - x0 + 2 * pad, h = y1 - y0 + 2 * pad;
  svg.setAttribute('viewBox', `${x0 - pad} ${-(y1 + pad)} ${w} ${h}`);
  for (const t of g.trails || []) {
    const pl = sv('polyline', { class: 'k4', points: t.pts.map(p => p[0] + ',' + p[1]).join(' ') });
    m.world.appendChild(pl);
  }
  for (const [ax, ay, bx, by, k] of g.lines)
    m.world.appendChild(sv('line', { x1: ax, y1: ay, x2: bx, y2: by, class: KIND[k] || 'k0' }));
  m.sw = g.switches.map(([x, y]) => sv('circle', { cx: x, cy: y, r: 4, class: 'sw' }));
  m.world.append(...m.sw);
  if (g.station) {
    const [x, y] = g.station;
    m.world.appendChild(sv('rect', { x: x - 5, y: y - 5, width: 10, height: 10, class: 'station' }));
  }
  const marker = (cls, col) => {
    const e = sv('g', { visibility: 'hidden', class: cls });
    e.append(sv('line', { x1: 0, y1: 0, x2: 16, y2: 0, stroke: `var(${col})`, 'stroke-width': 3 }),
             sv('circle', { cx: 0, cy: 0, r: 6, class: 'train' }));
    m.world.appendChild(e);
    return e;
  };
  m.trainB = marker('b', '--trainb');
  m.train = marker('a', '--danger');
  return m;
}
function setTrain(m, x, y, hdg, on, unsure, which = 'train') {
  const e = m && m[which];
  if (!e) return;
  e.setAttribute('visibility', on ? 'visible' : 'hidden');
  e.setAttribute('transform', `translate(${x},${y}) rotate(${hdg})`);
  e.querySelector('circle').setAttribute('class', 'train' + (unsure ? ' unsure' : ''));
}
// the live state on a map: both trains, and each switch in the colour of the train its crossing is given to
function setLive(m, s) {
  if (!m || !m.train) return;
  setTrain(m, s.train.x, s.train.y, s.train.hdg, s.train.on, s.train.unsure);
  const b = s.trains && s.trains[1];
  if (b) setTrain(m, b.x, b.y, b.hdg, b.online && b.on, b.unsure || !b.sure, 'trainB');
  const who = s.pair ? s.pair.switches : [];
  m.sw.forEach((e, i) => e.setAttribute('class', 'sw' + (who[i] === 0 ? ' held-a' : who[i] === 1 ? ' held-b' : '')));
}
// click position -> the device's layout frame (display = R(rot) * layout)
function clickToLayout(m, ev) {
  const pt = m.svg.createSVGPoint();
  pt.x = ev.clientX; pt.y = ev.clientY;
  const p = pt.matrixTransform(m.world.getScreenCTM().inverse());
  const c = Math.cos(m.g.rot), s = Math.sin(m.g.rot);
  return [c * p.x + s * p.y, -s * p.x + c * p.y];
}

// ------------------------------------------------------------------ live
let geo = null, geoStamp = null, liveMap = null, editMap = null, st = null, stationMode = false;
function drawMapInto(sel, g, keep) {
  const m = drawMap($(sel), g);
  if (sel === '#livemap') liveMap = m; else editMap = m;
  if (st && !st.offline) setLive(m, st);
  if (sel === '#editmap') m.svg.onclick = ev => {
    if (!stationMode || !m.g) return;
    stationMode = false;
    $('#m-station').classList.remove('on');
    const [x, y] = clickToLayout(m, ev);
    send(`station ${x.toFixed(1)} ${y.toFixed(1)}`, '#editnote');
  };
}
async function loadGeometry() {
  try {
    const r = await fetch('/api/geometry');
    if (!r.ok) return;
    geo = await r.json();
    drawMapInto('#livemap', geo);
    if (!$('#tab-map').hidden) drawMapInto('#editmap', geo);
  } catch { /* offline */ }
}

async function send(line, noteSel = '#cmdmsg') {
  const note = $(noteSel);
  try {
    const r = await fetch('/api/cmd', { method: 'POST', headers: { 'Content-Type': 'text/plain' }, body: line });
    const t = (await r.text()).trim();
    note.textContent = r.status === 202 ? '' : `${line}: ${r.status} ${t}`;
    note.classList.toggle('warn', r.status !== 202);
  } catch (e) { note.textContent = 'request failed: ' + e; }
}

const MODES = ['knob', 'AUTO', 'power'];
const STOP_STATES = ['cruise', 'approaching', 'stopping', 'waiting'];
function kv(parent, rows) {
  parent.replaceChildren();
  for (const [k, v] of rows) { parent.append(el('span', {}, k), el('span', {}, v)); }
}
function onState(s) {
  st = s;
  const pill = $('#conn');
  if (!s.offline && !two(s)) selB = false;
  if (s.offline) {
    pill.textContent = 'device asleep or off'; pill.classList.add('off');
    return;
  }
  pill.textContent = 'live'; pill.classList.remove('off');
  if (s.geo !== geoStamp) { geoStamp = s.geo; loadGeometry(); }
  for (const m of [liveMap, editMap]) setLive(m, s);
  const tr = train(s), d = driveOf(s), h = d.hub, model = selB ? tr.model : s.model;
  const rows = [
    ['train ' + (selB ? 'B' : 'A'), selB && !tr.online ? 'its sensor is not sending' : tr.on ? (tr.sure ? 'on track' : 'finding...') : 'not on the map'],
    ['speed', `${(tr.speed || 0).toFixed(0)} cm/s${tr.speedFromDrive ? ' (model)' : ''}${tr.stationary ? ', still' : ''}`],
  ];
  if (d.enabled) {
    rows.push(['hub ' + d.hubNo, !d.linked ? 'controller not linked' : !h.connected ? 'off' :
      `${MODES[h.mode] || '?'}  request ${d.auto ? d.target + ' > ' : ''}${h.effective}%  power ${h.power}%`]);
    rows.push(['battery', h.batteryMv ? (h.batteryMv / 1000).toFixed(1) + ' V' : '-']);
    if (d.program) rows.push(['stop program', `${STOP_STATES[d.stop.state]}, next: ${d.stop.kind}` +
      (d.stop.kind !== 'none' ? ` ${d.stop.dist.toFixed(0)} cm` : '') + (d.stop.state === 3 ? `, ${d.stop.waitLeft.toFixed(0)} s left` : '')]);
    if (d.cal.active) rows.push(['CAL', `${d.cal.pct}%  step ${d.cal.step + 1}/${d.cal.steps}  ${d.cal.done}/${d.cal.curves} curves`]);
  }
  rows.push(['model', `v = ${model.k.toFixed(2)} x + ${model.c.toFixed(1)}  (${model.samples} curves)`]);
  rows.push(['map', s.map.frozen ? 'frozen' : s.map.mismatch ? 'layout changed? clear it' : s.map.full ? 'layout full' : s.map.loaded ? 'saved layout' : 'learning']);
  if (s.device.recording) rows.push(['recording', `${s.device.recName}  ${s.device.recSeconds} s`]);
  if (s.device.replay) rows.push(['replay on device', `${s.device.replayName} ${(s.device.replayProgress * 100).toFixed(0)}%`]);
  kv($('#status'), rows);
  const ok = d.enabled && d.linked && h.connected;
  $('#b-auto').classList.toggle('on', d.auto);
  $('#b-auto').textContent = d.auto && d.held ? 'GO' : 'AUTO';  // stopped in AUTO: drive on
  $('#b-auto').disabled = !ok;
  $('#b-stop').disabled = !ok;
  $('#b-hub').textContent = 'Hub ' + d.hubNo;
  $('#b-cal').textContent = d.cal.active ? 'End CAL' : 'CAL';
  $('#b-cal').disabled = !ok && !d.cal.active;
  $('#b-rec').textContent = s.device.recording ? 'Stop REC' : 'REC';
  $('#b-rec').classList.toggle('on', s.device.recording);
  $('#b-sel').textContent = 'Train ' + (selB ? 'B' : 'A');
  $('#b-sel').disabled = !two(s);
  const p = s.pair || { state: 'off', text: 'the device needs the new firmware' };
  const running = p.state !== 'off';
  $('#p-start').disabled = !s.pair || running || !s.trains[1].online;
  $('#p-virtual').disabled = !s.pair || running;
  $('#p-go').disabled = !(p.paused || p.state === 'place' || p.state === 'fault');
  $('#p-stop').disabled = $('#p-off').disabled = !running;
  $('#pairmsg').textContent = running || p.text ? p.text : s.trains[1].online ? '' : 'train B: its sensor is not sending';
  $('#pairmsg').classList.toggle('warn', p.state === 'fault');
  $('#v-nose').textContent = d.nose ?? '-';
  $('#v-tail').textContent = d.tail ?? '-';
  $('#v-cruise').textContent = d.cruise;
  $('#v-target').textContent = d.auto ? d.target : '-';
  $('#v-min').textContent = d.powerMode ? d.limitMin : '-';
  $('#v-max').textContent = d.powerMode ? d.limitMax : '-';
  $('#r-station').checked = s.rules.station; $('#r-split').checked = s.rules.split; $('#r-trail').checked = s.rules.trail;
  $('#v-ws').textContent = s.rules.waitStation; $('#v-wsw').textContent = s.rules.waitSwitch; $('#v-gap').textContent = s.rules.gap;
  $('#m-freeze').textContent = s.map.frozen ? 'Unfreeze' : 'Freeze';
  $('#m-freeze').classList.toggle('on', s.map.frozen);
  $('#mapnote').textContent = !geo || !geo.lines.length ? 'no map yet: drive the same lap twice'
    : geo.photo ? 'map from a photo: drive one lap and check that the train is found on it' : '';
}

// the train the drive controls are for
let selB = false;
const two = s => !!(s.trains && s.trains[1] && s.trains[1].drive);
const train = s => selB ? s.trains[1] : s.train;
const driveOf = s => selB ? s.trains[1].drive : s.drive;
const sendT = line => send((selB ? 'b ' : '') + line);
const fresh = () => st && !st.offline ? st : null;
document.addEventListener('click', ev => {
  const b = ev.target.closest('[data-cmd]');
  const s = fresh();
  if (!b || !s) return;
  const d = driveOf(s), r = s.rules;
  const lim = (lo, hi) => sendT(`limits ${clamp(lo, 0, 100)} ${clamp(hi, 0, 100)}`);
  switch (b.dataset.cmd) {
    case 'cruise-': return sendT('cruise ' + clamp(d.cruise - 5, 5, 100));
    case 'cruise+': return sendT('cruise ' + clamp(d.cruise + 5, 5, 100));
    case 'target-': return sendT('target ' + clamp((d.auto ? d.target : d.hub.effective) - 5, -100, 100));
    case 'target+': return sendT('target ' + clamp((d.auto ? d.target : d.hub.effective) + 5, -100, 100));
    case 'min-': return lim(d.limitMin - 5, d.limitMax);
    case 'min+': return lim(Math.min(d.limitMin + 5, d.limitMax), d.limitMax);
    case 'max-': return lim(d.limitMin, Math.max(d.limitMax - 5, d.limitMin));
    case 'max+': return lim(d.limitMin, d.limitMax + 5);
    case 'nose-': return sendT(`size ${clamp(d.nose - 1, 0, 60)} ${d.tail}`);
    case 'nose+': return sendT(`size ${clamp(d.nose + 1, 0, 60)} ${d.tail}`);
    case 'tail-': return sendT(`size ${d.nose} ${clamp(d.tail - 1, 0, 100)}`);
    case 'tail+': return sendT(`size ${d.nose} ${clamp(d.tail + 1, 0, 100)}`);
    case 'ws-': return send('wait station ' + clamp(r.waitStation - 5, 0, 300));
    case 'ws+': return send('wait station ' + clamp(r.waitStation + 5, 0, 300));
    case 'wsw-': return send('wait switch ' + clamp(r.waitSwitch - 1, 0, 120));
    case 'wsw+': return send('wait switch ' + clamp(r.waitSwitch + 1, 0, 120));
    case 'gap-': return send('gap ' + clamp(r.gap - 5, 0, 50));
    case 'gap+': return send('gap ' + clamp(r.gap + 5, 0, 50));
  }
});
$('#b-auto').onclick = () => fresh() && sendT('auto ' + (driveOf(st).auto && !driveOf(st).held ? 'off' : 'on'));
$('#b-stop').onclick = () => sendT('stop');
$('#b-sel').onclick = () => { if (fresh() && two(st)) { selB = !selB; onState(st); } };
for (const k of ['start', 'virtual', 'go', 'stop', 'off']) $('#p-' + k).onclick = () => send('pair ' + k);
$('#b-hub').onclick = () => fresh() && sendT('hub ' + (driveOf(st).hubNo % 5 + 1));
$('#b-cal').onclick = () => fresh() && sendT('cal ' + (driveOf(st).cal.active ? 'stop' : 'start'));
$('#b-forget').onclick = () => confirmThen($('#b-forget'), () => sendT('model forget'));
$('#b-rec').onclick = () => fresh() && send('rec ' + (st.device.recording ? 'stop' : 'start'));
$('#b-lap').onclick = () => send('lapmark');
for (const [id, rule] of [['r-station', 'station'], ['r-split', 'split'], ['r-trail', 'trail']])
  $('#' + id).onchange = e => send(`rule ${rule} ${e.target.checked ? 'on' : 'off'}`);

// a destructive button asks twice: the second press within 3 s does it
function confirmThen(btn, fn) {
  if (btn.classList.contains('arm')) { btn.classList.remove('arm'); btn.textContent = btn.dataset.label; fn(); return; }
  btn.dataset.label = btn.textContent;
  btn.classList.add('arm');
  btn.textContent = 'Really?';
  setTimeout(() => { btn.classList.remove('arm'); btn.textContent = btn.dataset.label; }, 3000);
}

$('#m-freeze').onclick = () => fresh() && send('map freeze ' + (st.map.frozen ? 'off' : 'on'), '#editnote');
$('#m-clear').onclick = () => confirmThen($('#m-clear'), () => send('map clear', '#editnote'));
$('#m-nostation').onclick = () => send('station clear', '#editnote');
$('#m-station').onclick = () => {
  stationMode = !stationMode;
  $('#m-station').classList.toggle('on', stationMode);
  $('#editnote').textContent = stationMode ? 'click the track where the station is' : '';
};

function connect() {
  const es = new EventSource('/live');
  es.onmessage = e => { try { onState(JSON.parse(e.data)); } catch { /* ignore */ } };
  es.onerror = () => { $('#conn').textContent = 'reconnecting'; $('#conn').classList.add('off'); };
}
connect();
loadGeometry();

// ------------------------------------------------------------------ saved layouts
async function loadSnaps() {
  const t = $('#snaps');
  const r = await fetch('/api/layouts');
  const j = await r.json();
  t.replaceChildren();
  for (const s of j.snapshots) {
    const tr = el('tr');
    tr.append(el('td', {}, s.name), el('td', { class: 'r' }, (s.size / 1024).toFixed(1) + ' kB'));
    const act = el('td');
    const view = el('button', {}, 'View');
    view.onclick = async () => {
      const g = await (await fetch(`/api/layouts/${s.name}/geometry`)).json();
      drawMapInto('#editmap', g);
      $('#editnote').textContent = 'showing the saved layout ' + s.name + (g.photo ? ' (from a photo)' : '');
    };
    const push = el('button', {}, 'Push to device');
    push.onclick = () => confirmThen(push, async () => {
      const r = await fetch(`/api/layouts/${s.name}/push`, { method: 'POST' });
      $('#snapmsg').textContent = r.ok || r.status === 202 ? 'sent: the device loads it' : `push: ${r.status} ${await r.text()}`;
    });
    const dl = el('a', { href: `/api/layouts/${s.name}`, download: s.name + '.txt' }, 'Download');
    const del = el('button', { class: 'danger' }, 'Delete');
    del.onclick = () => confirmThen(del, async () => { await fetch(`/api/layouts/${s.name}`, { method: 'DELETE' }); loadSnaps(); });
    act.append(view, ' ', push, ' ', dl, ' ', del);
    tr.append(act);
    t.append(tr);
  }
  // snapshots can be the start of a replay too
  const sel = $('#replay-layout');
  for (const o of [...sel.options]) if (o.value.startsWith('snap:')) o.remove();
  for (const s of j.snapshots) sel.append(el('option', { value: 'snap:' + s.name }, 'saved: ' + s.name));
}
$('#snap-save').onclick = async () => {
  const name = $('#snapname').value.trim();
  const r = await fetch('/api/layouts/' + encodeURIComponent(name), { method: 'POST' });
  $('#snapmsg').textContent = r.ok ? 'saved' : `${r.status} ${await r.text()}`;
  loadSnaps();
};
$('#snap-file').onchange = async e => {
  const f = e.target.files[0];
  if (!f) return;
  const name = f.name.replace(/\.txt$/, '').replace(/[^A-Za-z0-9_.-]/g, '_');
  const r = await fetch('/api/layouts/' + encodeURIComponent(name), { method: 'PUT', headers: { 'Content-Type': 'text/plain' }, body: await f.text() });
  $('#snapmsg').textContent = r.ok ? 'uploaded as ' + name : `${r.status} ${await r.text()}`;
  e.target.value = '';
  loadSnaps();
};

// ------------------------------------------------------------------ a map from a photo
// The photo is shrunk here (at most 1600 px) and sent as raw pixels with the corrections;
// the server finds the track and fits LEGO pieces to it (lib/photo). Nothing is stored.
const ph = { w: 0, h: 0, rgba: null, jpeg: null, bitmap: null, ops: [], res: null, tool: null, busy: false, again: false, stroke: null };
const PH_MAX = 1600;
$('#ph-file').onchange = async e => {
  const f = e.target.files[0];
  if (!f) return;
  try {
    const bmp = await createImageBitmap(f, { imageOrientation: 'from-image' });
    const k = Math.min(1, PH_MAX / Math.max(bmp.width, bmp.height));
    ph.w = Math.round(bmp.width * k); ph.h = Math.round(bmp.height * k);
    const c = document.createElement('canvas');
    c.width = ph.w; c.height = ph.h;
    const g = c.getContext('2d');
    g.drawImage(bmp, 0, 0, ph.w, ph.h);
    ph.rgba = g.getImageData(0, 0, ph.w, ph.h).data;
    // sent as JPEG: a tenth of the raw pixels (a slow line timed out on those)
    ph.jpeg = await new Promise(res => c.toBlob(res, 'image/jpeg', 0.92));
    ph.bitmap = await createImageBitmap(c);
    ph.ops = []; ph.res = null;
    const cv = $('#ph-canvas');
    cv.width = ph.w; cv.height = ph.h;
    phDraw();
    phRun();
  } catch (err) {
    // iPhones save HEIC, which most browsers other than Safari cannot open
    const heic = /\.hei[cf]$/i.test(f.name) || /hei[cf]/i.test(f.type);
    $('#ph-msg').textContent = heic
      ? 'This browser cannot open HEIC photos. Save the photo as JPEG first (on an iPhone: Settings > Camera > Formats > Most Compatible, or share it as JPEG; on a Mac: open it in Preview, File > Export > JPEG), or open this page in Safari.'
      : 'cannot read the photo: ' + err;
  }
};
function phHints() {
  const h = { track: [], floor: [], flip: [], brush: [] };
  for (const o of ph.ops) {
    if (o.t === 'brush') h.brush.push(...o.c); else h[o.t].push([o.x, o.y]);
  }
  const wcm = parseFloat($('#ph-width').value);
  if (wcm > 1 && wcm < 20) h.width_cm = wcm;
  return h;
}
async function phRun() {
  if (!ph.rgba) return;
  if (ph.busy) { ph.again = true; return; }
  ph.busy = true;
  $('#ph-busy').textContent = 'finding the track ...';
  try {
    const fd = new FormData();
    fd.append('hints', JSON.stringify(phHints()));
    if (ph.jpeg) fd.append('image', ph.jpeg, 'photo.jpg');
    else { fd.append('w', ph.w); fd.append('h', ph.h); fd.append('rgba', new Blob([ph.rgba]), 'rgba'); }
    const r = await fetch('/api/photo/map', { method: 'POST', body: fd });
    if (!r.ok) throw new Error(`${r.status} ${await r.text()}`);
    ph.res = await r.json();
    phShow();
  } catch (err) {
    $('#ph-msg').textContent = 'photo: ' + err.message;
  } finally {
    ph.busy = false;
    $('#ph-busy').textContent = '';
    if (ph.again) { ph.again = false; phRun(); }
  }
}
function phShow() {
  const r = ph.res;
  phDraw();
  const rows = [];
  if (r.cm_per_px) rows.push(['scale', `${(1 / r.cm_per_px).toFixed(1)} px per cm, tilt ${Math.round(r.tilt_deg)} deg`]);
  (r.loops || []).forEach((l, i) => rows.push([`loop ${i + 1}`, l.ok ? `${l.pieces} (off by ${l.rms.toFixed(1)} cm)` : l.why]));
  if (r.ok) rows.push(['layout', `${r.routes} loop${r.routes === 1 ? '' : 's'}, ${r.switch_count} switch${r.switch_count === 1 ? '' : 'es'}`]);
  const kvb = $('#ph-result');
  kvb.replaceChildren();
  kv(kvb, rows);
  $('#ph-msg').textContent = r.ok ? (r.why ? 'note: ' + r.why : 'found: check the pieces on the photo, then save')
                                  : 'not yet: ' + r.why;
  $('#ph-msg').classList.toggle('warn', !r.ok || !!r.why);
  $('#ph-save').disabled = !r.ok;
  drawMap($('#photomap'), r.ok ? r.geometry : null);
}
const cssVar = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
function phDraw() {
  const cv = $('#ph-canvas'), g = cv.getContext('2d');
  if (!ph.bitmap) return;
  g.drawImage(ph.bitmap, 0, 0);
  const r = ph.res;
  const lw = Math.max(2, ph.w / 400);
  if (r && r.mask && r.w === ph.w && $('#ph-mask').checked) {  // run lengths, floor first
    const img = g.getImageData(0, 0, ph.w, ph.h), d = img.data;
    let i = 0, on = false;
    for (const n of r.mask) {
      if (on) for (let k = i; k < i + n; k++) { d[k * 4] = d[k * 4] * 0.55; d[k * 4 + 1] = d[k * 4 + 1] * 0.55 + 40; d[k * 4 + 2] = d[k * 4 + 2] * 0.55 + 110; }
      i += n; on = !on;
    }
    g.putImageData(img, 0, 0);
  }
  if (r && $('#ph-lines').checked) {
    g.strokeStyle = '#fff'; g.lineWidth = lw / 2;
    for (const l of r.lines) {
      g.beginPath();
      for (let k = 0; k < l.length; k += 2) k ? g.lineTo(l[k], l[k + 1]) : g.moveTo(l[k], l[k + 1]);
      g.stroke();
    }
  }
  if (r && $('#ph-pieces').checked) {
    const col = [cssVar('--k0'), cssVar('--k1'), cssVar('--k2'), cssVar('--k3')];
    g.lineWidth = lw * 1.5; g.lineCap = 'round';
    for (const l of r.loops) {
      const t = l.track;
      for (let k = 1; k <= t.length; k++) {
        const a = t[k - 1], b = t[k % t.length];
        g.strokeStyle = col[a[2]] || col[0];
        g.beginPath(); g.moveTo(a[0], a[1]); g.lineTo(b[0], b[1]); g.stroke();
      }
    }
  }
  if (r) for (const s of r.switches) {  // fork and points end
    g.fillStyle = cssVar('--k3'); g.strokeStyle = '#000'; g.lineWidth = lw / 2;
    g.beginPath(); g.arc(s.px, s.py, lw * 3, 0, 7); g.fill(); g.stroke();
    g.beginPath(); g.moveTo(s.px, s.py); g.lineTo(s.x, s.y); g.stroke();
  }
  for (const o of ph.ops) {  // the corrections
    if (o.t === 'brush') {
      g.fillStyle = o.c[0] && o.c[0][3] === 1 ? 'rgba(37,99,235,.35)' : 'rgba(192,57,43,.35)';
      for (const [x, y, rr] of o.c) { g.beginPath(); g.arc(x, y, rr, 0, 7); g.fill(); }
      continue;
    }
    g.fillStyle = o.t === 'track' ? cssVar('--ok') : o.t === 'floor' ? cssVar('--danger') : cssVar('--k3');
    g.beginPath(); g.arc(o.x, o.y, lw * 2.5, 0, 7); g.fill();
  }
}
for (const b of document.querySelectorAll('#ph-tools button[data-tool]')) {
  b.onclick = () => {
    ph.tool = ph.tool === b.dataset.tool ? null : b.dataset.tool;
    for (const x of document.querySelectorAll('#ph-tools button[data-tool]')) x.classList.toggle('on', x.dataset.tool === ph.tool);
  };
}
const phAt = ev => {
  const cv = $('#ph-canvas'), rc = cv.getBoundingClientRect();
  return [Math.round((ev.clientX - rc.left) / rc.width * ph.w), Math.round((ev.clientY - rc.top) / rc.height * ph.h)];
};
$('#ph-canvas').onpointerdown = ev => {
  if (!ph.rgba || !ph.tool) return;
  const [x, y] = phAt(ev);
  if (ph.tool.startsWith('paint')) {
    const r = parseInt($('#ph-size').value) * ph.w / 800;
    ph.stroke = { t: 'brush', c: [[x, y, Math.round(r), ph.tool === 'paint1' ? 1 : 2]] };
    ph.ops.push(ph.stroke);
    $('#ph-canvas').setPointerCapture(ev.pointerId);
    phDraw();
    return;
  }
  ph.ops.push({ t: ph.tool, x, y });
  phDraw();
  phRun();
};
$('#ph-canvas').onpointermove = ev => {
  const s = ph.stroke;
  if (!s) return;
  const [x, y] = phAt(ev), last = s.c[s.c.length - 1];
  if (Math.hypot(x - last[0], y - last[1]) < last[2] / 2) return;
  s.c.push([x, y, last[2], last[3]]);
  phDraw();
};
$('#ph-canvas').onpointerup = () => { if (ph.stroke) { ph.stroke = null; phRun(); } };
$('#ph-undo').onclick = () => { if (ph.ops.length) { ph.ops.pop(); phDraw(); phRun(); } };
$('#ph-reset').onclick = () => { ph.ops = []; phDraw(); phRun(); };
for (const id of ['#ph-mask', '#ph-lines', '#ph-pieces']) $(id).onchange = phDraw;
$('#ph-width').onchange = phRun;
$('#ph-save').onclick = async () => {
  const name = $('#ph-name').value.trim().replace(/[^A-Za-z0-9_.-]/g, '_');
  if (!name || !ph.res || !ph.res.ok) { $('#ph-msg').textContent = 'give it a name first'; return; }
  const r = await fetch('/api/layouts/' + encodeURIComponent(name), { method: 'PUT', headers: { 'Content-Type': 'text/plain' }, body: ph.res.layout });
  $('#ph-msg').textContent = r.ok ? `saved as ${name}: push it to the device from Saved layouts` : `${r.status} ${await r.text()}`;
  loadSnaps();
};

// ------------------------------------------------------------------ recordings + replay
async function loadRuns() {
  const t = $('#runs');
  const runs = await (await fetch('/api/runs')).json();
  t.replaceChildren();
  for (const r of runs) {
    const tr = el('tr');
    tr.append(el('td', {}, r.name), el('td', { class: 'r' }, (r.size / 1024).toFixed(0) + ' kB'),
              el('td', {}, new Date(r.synced).toLocaleString()), el('td', {}, r.hasLayout ? 'with map' : ''));
    const act = el('td');
    const rp = el('button', {}, 'Replay');
    rp.onclick = () => startReplay(r.name);
    const dl = el('a', { href: '/api/runs/' + r.name, download: r.name }, 'Download');
    const del = el('button', { class: 'danger' }, 'Delete');
    del.onclick = () => confirmThen(del, async () => {
      const onDev = confirm(`Also delete ${r.name} on the device?`);
      await fetch(`/api/runs/${r.name}?device=${onDev}`, { method: 'DELETE' });
      loadRuns();
    });
    act.append(rp, ' ', dl, ' ', del);
    tr.append(act);
    t.append(tr);
  }
  if (!runs.length) $('#runs-note').textContent = 'nothing synced yet';
  loadSnaps();
}
$('#runs-sync').onclick = async () => {
  $('#runs-note').textContent = 'syncing...';
  const r = await fetch('/api/sync', { method: 'POST' });
  $('#runs-note').textContent = r.status === 503 ? 'device asleep or off' : 'done';
  loadRuns();
};

let rp = null; // the replay being viewed
async function startReplay(run) {
  const note = $('#runs-note');
  note.textContent = `replaying ${run}...`;
  const layout = $('#replay-layout').value;
  let job = await (await fetch(`/api/replay/${run}?layout=${encodeURIComponent(layout)}`, { method: 'POST' })).json();
  for (;;) {
    const r = await fetch('/api/replay/' + job.key);
    if (r.status === 200) { showReplay(await r.json()); note.textContent = ''; return; }
    job = await r.json();
    if (job.status === 'Failed') { note.textContent = 'replay failed: ' + job.error; return; }
    await new Promise(ok => setTimeout(ok, 700));
  }
}
function showReplay(res) {
  stopPlay();
  const f = Object.fromEntries(res.fields.map((n, i) => [n, i]));
  rp = { res, f, geoIdx: -1, map: null, i: 0, pos: 0 };
  $('#replay').hidden = false;
  $('#replay-title').textContent = `${res.run}  ${res.durationS.toFixed(0)} s`;
  const sl = $('#rp-slider');
  sl.max = res.states.length - 1; sl.value = 0;
  drawCharts(res, f);
  seek(0);
  const tb = $('#curves');
  tb.replaceChildren();
  const head = el('tr');
  for (const h of ['t', 'curve', 'pieces', 'angle', 'radius', 'rate', 'duration']) head.append(el('th', {}, h));
  tb.append(head);
  for (const c of res.curves) {
    const tr = el('tr');
    for (const v of [c.t.toFixed(1) + ' s', c.dir + (c.kink ? ' kink' : ''), c.pieces, c.angle.toFixed(0) + '°',
                     c.radius + (c.radiusCm ? ` (${c.radiusCm.toFixed(0)} cm)` : ''), c.rate.toFixed(0) + '°/s', c.duration.toFixed(2) + ' s'])
      tr.append(el('td', {}, String(v)));
    tb.append(tr);
  }
  $('#replay').scrollIntoView({ behavior: 'smooth' });
}
function seek(i) {
  if (!rp) return;
  rp.pos = clamp(i, 0, rp.res.states.length - 1);  // fractional while playing
  rp.i = Math.round(rp.pos);
  const s = rp.res.states[rp.i], f = rp.f;
  const gi = Math.max(0, s[f.geo]);
  if (gi !== rp.geoIdx && rp.res.geometries[gi]) {
    rp.geoIdx = gi;
    rp.map = drawMap($('#replaymap'), rp.res.geometries[gi].g);
  }
  setTrain(rp.map, s[f.x], s[f.y], s[f.hdg], s[f.on], s[f.unsure]);
  $('#rp-slider').value = rp.i;
  $('#rp-time').textContent = s[f.t].toFixed(1) + ' s';
  kv($('#rp-now'), [['speed', (s[f.speed] ?? 0).toFixed(0) + ' cm/s'], ['drive level', s[f.level] >= 0 ? s[f.level].toFixed(0) + '%' : '-'],
                    ['locator', s[f.sure] ? 'sure' : 'unsure'], ['route', s[f.route] >= 0 ? s[f.route] : '-']]);
  const cur = $('#charts .cursor');
  if (cur) { const x = s[f.t]; cur.setAttribute('x1', x); cur.setAttribute('x2', x); }
}
function drawCharts(res, f) {
  const svg = $('#charts');
  svg.replaceChildren();
  const T = Math.max(1, res.durationS), maxV = Math.max(10, ...res.states.map(s => s[f.speed] || 0), ...res.states.map(s => s[f.level] || 0));
  svg.setAttribute('viewBox', `0 0 ${T} ${maxV * 1.05}`);
  const line = (idx, color) => {
    const pts = res.states.filter(s => s[idx] != null && s[idx] >= 0).map(s => `${s[f.t]},${maxV * 1.05 - s[idx]}`).join(' ');
    svg.append(sv('polyline', { points: pts, fill: 'none', stroke: color, 'stroke-width': 1.5, 'vector-effect': 'non-scaling-stroke' }));
  };
  line(f.speed, 'var(--k1)');
  line(f.level, 'var(--k2)');
  svg.append(sv('line', { class: 'cursor', x1: 0, x2: 0, y1: 0, y2: maxV * 1.05, stroke: 'var(--fg)', 'stroke-width': 1, 'vector-effect': 'non-scaling-stroke' }));
  svg.parentElement.querySelector('.legend')?.remove();
  svg.insertAdjacentElement('afterend', el('div', { class: 'note legend' }, 'speed (cm/s) in blue, drive level (%) in orange'));
}
let timer = null;
function stopPlay() { if (timer) clearInterval(timer); timer = null; $('#rp-play').textContent = 'Play'; }
$('#rp-play').onclick = () => {
  if (timer) return stopPlay();
  if (!rp) return;
  if (rp.i >= rp.res.states.length - 1) seek(0);
  $('#rp-play').textContent = 'Pause';
  timer = setInterval(() => {
    const speed = Number($('#rp-speed').value);
    seek(rp.pos + speed * 50 / (rp.res.stepS * 1000));
    if (rp.i >= rp.res.states.length - 1) stopPlay();
  }, 50);
};
$('#rp-slider').oninput = e => { stopPlay(); seek(Number(e.target.value)); };

// Keep the CoreS3 awake only while the user does something here: the live view itself reads
// with X-No-Wake, so an open but unused tab lets it go to standby. At most every 20 s.
let lastWake = 0;
function userActive() {
  const now = Date.now();
  if (now - lastWake < 20000) return;
  lastWake = now;
  fetch('/api/wake', { method: 'POST' }).catch(() => {});
}
for (const ev of ['pointerdown', 'keydown', 'wheel', 'touchstart'])
  window.addEventListener(ev, userActive, { passive: true, capture: true });
