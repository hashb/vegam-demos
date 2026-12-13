import glass from '../assets/workpieces/glass.js';
import { parts, onGlass } from './parts.js';
import { interpolate, jointsAt } from './planner.js';

const byId = id => document.getElementById(id);
const all = selector => document.querySelectorAll(selector);
const seek = byId('seek'), target = byId('target'), chart = byId('chart');
const editor = byId('editor'), about = byId('about'), pad = byId('pad');
const worker = new Worker(new URL('./worker.js', import.meta.url), { type:'module' });
let scene, result, run, pending, mode = 'tool', name = 'perimeter', sketch = [];
let part = 'glass';
const speeds = { glass:300, gearbox:100 };
const drawings = {};
let time = 0, playing = !matchMedia('(prefers-reduced-motion: reduce)').matches;
let last, drawnTime, fraction = 0, plotWidth = 0;

function state() {
  document.body.classList.toggle('paused', !playing);
  byId('state').textContent = pending ? 'Planning…' : !playing ? 'Paused' :
    time >= run?.duration ? 'Pass complete' : 'Dispensing';
  const label = playing ? 'Pause' : 'Play';
  byId('play').title = label + ' (space)';
  byId('play').setAttribute('aria-label',label);
  byId('playIcon').setAttribute('d',playing ? 'M7 5h3v14H7zm7 0h3v14h-3z' : 'M7 4l13 8-13 8Z');
}

function updateTarget() {
  byId('value').textContent = target.value + ' mm/s';
  byId('flow').textContent = (target.value * parts[part].area / 1000).toFixed(2) + ' mL/s';
  target.style.setProperty('--fill', (target.value-target.min)/(target.max-target.min)*100+'%');
}
target.oninput = updateTarget;
target.onchange = () => request(name,sketch);
updateTarget();

function request(pattern, points, workpiece = part) {
  pending = { part:workpiece, name:pattern, sketch:points, target:(part === workpiece ? target.value : speeds[workpiece])/1000 };
  for (const el of all('[data-part], #custom, #pattern, #target, #editor button')) el.disabled = true;
  byId('error').hidden = true;
  byId('feedback').textContent = 'Planning…';
  worker.postMessage(pending);
  state();
}

function failure(message) {
  const error = byId('error');
  error.hidden = false;
  error.textContent = message;
  byId('state').textContent = run ? 'Previous path' : 'Unable to start';
}

worker.onerror = () => failure('Could not start the planner. Reload the demo and try again.');
worker.onmessage = ({ data }) => {
  const request = pending;
  pending = null;
  for (const el of all('[data-part], #custom, #pattern, #target, #editor button')) el.disabled = false;
  if (data.error) {
    if (editor.open) redraw();
    if (result) target.value = result.target*1000;
    byId('pattern').value = name;
    updateTarget();
    state();
    if (editor.open) byId('feedback').textContent = data.error;
    else failure(data.error);
    return;
  }
  const first = !result;
  const changed = name !== request.name || part !== request.part || editor.open;
  const switchPart = part !== request.part;
  part = request.part;
  const gear = part === 'gearbox';
  speeds[part] = Math.round(data.target*1000);
  target.min = gear ? 50 : 150;
  target.max = gear ? 150 : 450;
  target.value = speeds[part];
  updateTarget();
  byId('areaTarget').textContent = parts[part].area;
  byId('dimensions').textContent = gear ? 'Gearbox CAD model · 558 × 326 × 201 mm' : '2010 Toyota Yaris · 1,313 × 913 mm';
  name = request.name;
  sketch = request.sketch;
  result = data;
  if (editor.open) {
    drawings[part] = sketch;
    editor.close();
    playing = true;
  }
  for (const button of all('[data-part]'))
    button.setAttribute('aria-pressed', button.dataset.part === part);
  const choices = { ...parts[part].patterns };
  if (drawings[part]) choices.custom = 'Custom stroke';
  byId('pattern').replaceChildren(...Object.entries(choices).map(([key,title]) => new Option(title,key)));
  byId('pattern').value = name;
  byId('custom').hidden = part === 'gearbox';
  byId('custom').setAttribute('aria-pressed',name === 'custom');
  byId('hint').textContent = part === 'gearbox' ?
    `Follow the rim ${name === 'inner' ? 5 : 8} mm from its inner edge, inside all 16 bolt holes. The nozzle stays 4 mm above the flange.` :
    'Sketch on the curved glass without teaching individual robot poses.';
  byId('custom').querySelector('span').textContent = name === 'custom' ? 'Edit custom pattern' : 'Draw custom pattern';
  byId('summary').textContent = result.tool.length.toFixed(2) + ' m · ' + result.count + ' poses';
  for (const key of ['tool','joint']) {
    const row = byId(key), { uniformity,ratio } = result[key];
    row.querySelector('strong').textContent = (100*uniformity).toFixed(1)+'%';
    const ribbon = sign => Array.from(ratio,(v,i) =>
      (600*i/(ratio.length-1)).toFixed(2)+','+(22+sign*Math.min(22,9*Math.sqrt(v))).toFixed(2));
    row.querySelector('path').setAttribute('d','M'+ribbon(1).concat(ribbon(-1).reverse()).join(' ')+'Z');
  }
  drawChart();
  selectRun(first ? (gear ? .79 : .59) : changed ? 0 : fraction);
  if (switchPart) document.querySelector(gear ? '[data-view=detail]' : '[data-view=cell]').click();
};

function selectRun(at) {
  drawnTime = null;
  run = result[mode];
  scene.setTrace(run,mode,part);
  byId('duration').textContent = run.duration.toFixed(2);
  jump(at);
  state();
}

byId('limits').onclick = () => {
  const joint = mode === 'tool';
  mode = joint ? 'joint' : 'tool';
  document.body.classList.toggle('joint',joint);
  byId('limits').setAttribute('aria-checked', !joint);
  byId('explanation').textContent = joint ?
    'Only joint limits apply. A single speed adjustment matches cycle time, but nozzle speed varies.' :
    'vegam limits nozzle speed, acceleration and jerk to keep the bead even through turns.';
  if (result) selectRun(fraction);
};
for (const button of all('[data-view]')) button.onclick = () => {
  scene?.setView(button.dataset.view);
  byId('viewport').dataset.view = button.dataset.view;
  for (const el of all('[data-view]')) el.setAttribute('aria-pressed',el === button);
};
for (const button of all('[data-part]')) button.onclick = () => request('perimeter',[],button.dataset.part);
byId('pattern').onchange = e => request(e.target.value,drawings[part] || []);
byId('explain').onclick = () => about.showModal();

function jump(position) {
  fraction = Math.min(1,Math.max(0,position));
  time = interpolate(run.s,run.t,fraction*run.length);
}
byId('play').onclick = () => {
  playing = !playing;
  if (playing && time >= run?.duration) time = 0;
  state();
};
byId('restart').onclick = () => { time = 0; playing = true; state(); };
seek.oninput = () => {
  if (!run) return;
  time = seek.value*run.duration;
  playing = false;
  state();
};
window.addEventListener('keydown',e => {
  if (e.code !== 'Space' || e.repeat || editor.open || about.open ||
    e.target.matches('button,select,input')) return;
  e.preventDefault();
  byId('play').click();
});

const left = 37;
function drawChart() {
  if (!result) return;
  const w = chart.clientWidth, h = chart.clientHeight, dpr = devicePixelRatio;
  chart.width = w*dpr;
  chart.height = h*dpr;
  const ctx = chart.getContext('2d');
  ctx.scale(dpr,dpr);
  const style = getComputedStyle(document.body);
  const color = key => style.getPropertyValue('--'+key).trim();
  const { tool, joint } = result;
  const peak = Math.max(tool.speed.reduce((a,b) => Math.max(a,b)), joint.speed.reduce((a,b) => Math.max(a,b)));
  const tick = part === 'gearbox' ? .05 : .2;
  const max = Math.ceil(peak/tick)*tick;
  const bottom = h-24;
  plotWidth = w-left-22;
  drawnTime = null;
  const x = f => left+plotWidth*f, y = v => bottom-(bottom-8)*v/max;
  ctx.font = '11px system-ui';
  ctx.fillStyle = color('muted');
  ctx.strokeStyle = color('line');
  ctx.textAlign = 'right';
  const ticks = bottom > 93 ? 4 : 2;
  for (let i=0;i<=ticks;i++) {
    const v = max*i/ticks;
    ctx.fillText(Math.round(v*1000),left-9,y(v)+4);
    ctx.beginPath();
    ctx.moveTo(left,y(v));
    ctx.lineTo(x(1),y(v));
    ctx.stroke();
  }
  const steps = Math.max(2,Math.floor(plotWidth/88));
  ctx.textAlign = 'center';
  for (let i=0;i<=steps;i++)
    ctx.fillText(part === 'gearbox' ? Math.round(1000*i*tool.length/steps)+' mm' : (i*tool.length/steps).toFixed(2)+' m',x(i/steps),h-4);
  ctx.save();
  ctx.strokeStyle = color('muted');
  ctx.setLineDash([5, 4]);
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(left, y(result.target));
  ctx.lineTo(x(1), y(result.target));
  ctx.stroke();
  ctx.restore();
  for (const series of [joint, tool]) {
    ctx.beginPath();
    ctx.strokeStyle = color(series === tool ? 'blue' : 'orange');
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    series.speed.forEach((v,i) => ctx.lineTo(x(series.s[i]/series.length),y(v)));
    ctx.stroke();
  }
}
new ResizeObserver(drawChart).observe(chart);
window.addEventListener('themechange',drawChart);
function scrub(e) {
  if (!run) return;
  playing = false;
  jump((e.clientX-chart.getBoundingClientRect().left-left)/plotWidth);
  state();
}
chart.onpointerdown = e => { chart.setPointerCapture(e.pointerId); scrub(e); };
chart.onpointermove = e => { if (chart.hasPointerCapture(e.pointerId)) scrub(e); };

// Sketch coordinates are local to the workpiece. Undo removes a complete drag or tap.
let points = [], history = [];
function redraw() {
  pad.querySelector('polyline').setAttribute('points',points.map(([x,y]) => [1000*x,-1000*y]).join(' '));
  const dot = pad.querySelector('circle');
  dot.setAttribute('visibility',points.length ? 'visible' : 'hidden');
  if (points.length) {
    dot.setAttribute('cx',1000*points[0][0]);
    dot.setAttribute('cy',-1000*points[0][1]);
  }
  byId('apply').disabled = points.length < 2;
  byId('undo').disabled = !history.length;
  byId('clear').disabled = !points.length;
  byId('feedback').textContent = '';
}
function add(e) {
  if (pending) return;
  const p = new DOMPoint(e.clientX,e.clientY).matrixTransform(pad.getScreenCTM().inverse());
  const [x,y] = onGlass(p.x/1000,-p.y/1000);
  const prev = points.at(-1);
  if (prev && Math.hypot(prev[0]-x, prev[1]-y) < .015) return;
  points.push([x,y]);
  redraw();
}
pad.onpointerdown = e => {
  if (pending || !e.isPrimary) return;
  history.push(points.length);
  pad.setPointerCapture(e.pointerId);
  add(e);
};
pad.onpointermove = e => { if (pad.hasPointerCapture(e.pointerId)) add(e); };
byId('custom').onclick = () => {
  byId('drawingPart').textContent = parts[part].title;
  byId('outline').setAttribute('points',glass.drawing.map(([x,y]) => [x*1000,-y*1000]).join(' '));
  points = (drawings[part] || []).slice();
  history = points.length ? [0] : [];
  redraw();
  editor.showModal();
};
byId('undo').onclick = () => { points.length = history.pop(); redraw(); };
byId('clear').onclick = () => { points = []; history = []; redraw(); };
byId('cancel').onclick = () => editor.close();
editor.oncancel = e => { if (pending) e.preventDefault(); };
byId('apply').onclick = () => request('custom',points);

function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min(.1,(now-last)/1000 || 0);
  last = now;
  if (run) {
    if (playing && !pending && !editor.open && !about.open) {
      const previous = time;
      time += dt*Number(byId('rate').value);
      if (time > run.duration+1.1) time = 0;
      if ((previous >= run.duration) !== (time >= run.duration)) state();
    }
    const t = Math.min(time,run.duration);
    fraction = interpolate(run.t,run.s,t)/run.length;
    if (drawnTime === t) return;
    scene.draw(jointsAt(run,t),fraction);
    drawnTime = t;
    seek.value = t/run.duration;
    seek.style.setProperty('--fill',100*t/run.duration+'%');
    byId('elapsed').textContent = t.toFixed(2);
    byId('speed').textContent = Math.round(1000*interpolate(run.t,run.speed,t))+' mm/s';
    const bin = Math.min(run.ratio.length-1,Math.floor(fraction*run.ratio.length));
    byId('tilt').textContent = 'Nozzle tilt '+interpolate(run.t,run.tilt,t).toFixed(1)+'°';
    byId('area').textContent = 'Bead '+(parts[part].area*run.ratio[bin]).toFixed(1)+' mm²';
    byId('cursor').style.left = (left+plotWidth*fraction)+'px';
  }
}

for (const el of all('[data-part], #custom, #pattern, #target, [data-view]')) el.disabled = true;
try {
  const { createScene } = await import('./scene.js');
  scene = await createScene(byId('scene'));
  for (const el of all('[data-view]')) el.disabled = false;
  request(name,sketch,location.hash === '#gearbox' ? 'gearbox' : 'glass');
  requestAnimationFrame(animate);
} catch (error) {
  failure('The scene needs WebGL 2 and access to the Three.js CDN. '+error.message);
}
