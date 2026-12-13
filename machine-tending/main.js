import { HOME } from '../bin-picking/cell.js';
import { DOF } from '../bin-picking/kinematics.js';
import { CONTROLLER_TICK, CYCLE_RANGE, DEFAULT_SETTINGS, MASS_RANGE, POSES } from './cell.js';
import { createScene } from './scene.js';

const $ = (id) => document.getElementById(id);
const colors = () => getComputedStyle(document.documentElement).getPropertyValue('--joints').trim().split(/\s+/);
const jointNames = ['Base', 'Shoulder', 'Elbow', 'Wrist 1', 'Wrist 2', 'Wrist 3'];
const controls = [
  [$('mass'), $('mass-value'), MASS_RANGE, DEFAULT_SETTINGS.mass, 'kg'],
  [$('cycle'), $('cycle-value'), CYCLE_RANGE, DEFAULT_SETTINGS.machineCycle, 's'],
];
const clamp = (x, lo, hi) => Math.min(hi, Math.max(lo, x));
const percentage = (value) => `${(100 * value).toFixed(0)}%`;
const seconds = (value) => `${value.toFixed(2)} s`;
const chart = $('torque');
const ctx = chart.getContext('2d');
const backdrop = document.createElement('canvas');
const backdropCtx = backdrop.getContext('2d');
const joints = jointNames.map(name => {
  const row = document.createElement('div');
  const value = document.createElement('strong');
  value.textContent = '—';
  row.append(name, value);
  $('joints').append(row);
  return { row, value };
});
const tracks = [$('robot-track'), $('cnc-track')];
const renderPose = new Float64Array(DOF);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });

let plan, scene, time = 0, playing = false, drawingDirty = true, renderedTime;
let requestId = 0, pending = false, requestedAgain = false, debounce;

for (const [input, output, range, initial, unit] of controls) {
  [input.min, input.max] = range;
  input.value = initial;
  function updateLabel() { output.value = `${input.value} ${unit}`; }
  input.addEventListener('input', () => {
    updateLabel();
    clearTimeout(debounce);
    debounce = setTimeout(requestPlan, 140);
  });
  updateLabel();
}

function setPlaying(value) {
  playing = value;
  const button = $('play');
  button.title = value ? 'Pause' : 'Play';
  button.setAttribute('aria-label', button.title);
  button.querySelector('use').setAttribute('href', value ? '#icon-pause' : '#icon-play');
}

function requestPlan() {
  if (pending) { requestedAgain = true; return; }
  pending = true;
  setPlaying(false);
  $('play').disabled = true;
  $('status').textContent = 'Planning the robot cycle…';
  worker.postMessage({
    id: ++requestId,
    settings: { mass: Number($('mass').value), machineCycle: Number($('cycle').value) },
  });
}

worker.onmessage = ({ data }) => {
  if (data.id !== requestId) return;
  pending = false;
  if (requestedAgain || (data.plan && (Number($('mass').value) !== data.plan.mass || Number($('cycle').value) !== data.plan.machineCycle))) {
    requestedAgain = false;
    clearTimeout(debounce);
    requestPlan();
    return;
  }
  if (data.error) {
    $('status').textContent = data.error;
    return;
  }
  plan = data.plan;
  time = 0;
  scene?.setPaths(plan.moves);
  $('scrub').max = plan.duration.toFixed(3);
  $('scrub').disabled = $('play').disabled = $('restart').disabled = false;
  $('total').textContent = seconds(plan.duration);
  const peak = plan.moves.reduce((p, move) => move.torque.reduce((a, b) => Math.max(a, b), p), 0);
  $('peak').textContent = percentage(peak);
  $('status').textContent = plan.delay > CONTROLLER_TICK
    ? `CNC cuts in ${seconds(plan.machineCycle)}. The robot needs ${seconds(plan.delay)} more before the shutter can open.`
    : `The robot paces its return to the CNC. Motion is rounded to ${CONTROLLER_TICK * 1000} ms controller ticks.`;
  setTimeline();
  drawingDirty = true;
};
worker.onerror = (event) => { $('status').textContent = event.message || 'The planner worker could not start.'; };

function addBlock(track, label, start, end, style = '') {
  if (end - start < 0.001) return;
  const block = document.createElement('div');
  const text = document.createElement('span');
  block.className = `block ${style}`;
  block.style.setProperty('--start', `${100 * start / plan.duration}%`);
  block.style.setProperty('--width', `${100 * (end - start) / plan.duration}%`);
  block.title = `${label}, ${seconds(start)} to ${seconds(end)}`;
  text.textContent = label;
  block.append(text);
  track.append(block);
}

function setTimeline() {
  tracks.forEach(track => track.replaceChildren());
  plan.moves.forEach((move, i) => addBlock(tracks[0], move.name, move.start, move.end, move.loaded ? 'loaded' : i === 2 ? 'sync' : ''));
  addBlock(tracks[1], 'Closing', plan.closeStart, plan.machineStart, 'door');
  addBlock(tracks[1], 'Cutting', plan.machineStart, plan.machineEnd, 'cutting');
  addBlock(tracks[1], 'Waiting for robot', plan.machineEnd, plan.openStart, 'delay');
  addBlock(tracks[1], 'Opening', plan.openStart, plan.openEnd, 'door');
}

const plot = { left: 30, right: 6, top: 7, bottom: 15 };
let plotWidth = 0, plotHeight = 0;
function drawChart() {
  const { width, height } = chart.getBoundingClientRect();
  const dpr = Math.min(devicePixelRatio, 2);
  chart.width = backdrop.width = Math.round(width * dpr);
  chart.height = backdrop.height = Math.round(height * dpr);
  plotWidth = Math.max(1, width - plot.left - plot.right);
  plotHeight = Math.max(1, height - plot.top - plot.bottom);
  backdropCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const style = getComputedStyle(document.documentElement);
  backdropCtx.font = '10px system-ui';
  backdropCtx.fillStyle = style.getPropertyValue('--muted');
  backdropCtx.strokeStyle = style.getPropertyValue('--border');
  for (const value of [0, 0.5, 1]) {
    const y = plot.top + (1 - value) * plotHeight;
    backdropCtx.setLineDash(value === 1 ? [4, 3] : []);
    backdropCtx.beginPath();
    backdropCtx.moveTo(plot.left, y);
    backdropCtx.lineTo(plot.left + plotWidth, y);
    backdropCtx.stroke();
    backdropCtx.fillText(percentage(value), 0, y + 4);
  }
  const xAt = (time) => plot.left + plotWidth * time / plan.duration;
  backdropCtx.setLineDash([]);
  backdropCtx.save();
  backdropCtx.beginPath();
  backdropCtx.rect(plot.left, plot.top, plotWidth, plotHeight);
  backdropCtx.clip();
  backdropCtx.fillStyle = `${style.getPropertyValue('--series-toppra').trim()}18`;
  for (const move of plan.moves) {
    for (const [start, end] of move.windows) {
      backdropCtx.fillRect(xAt(move.start + start), plot.top, xAt(end) - xAt(start), plotHeight);
    }
  }
  colors().forEach((color, joint) => {
    joints[joint].row.style.setProperty('--joint', color);
    backdropCtx.strokeStyle = color;
    backdropCtx.lineWidth = 1.15;
    for (const move of plan.moves) {
      backdropCtx.beginPath();
      backdropCtx.moveTo(xAt(move.start), plot.top + (1 - move.torque[joint]) * plotHeight);
      const step = Math.max(1, Math.floor(move.t.length * plan.duration / move.duration / 600));
      for (let i = step; i < move.t.length; i += step) {
        backdropCtx.lineTo(xAt(move.start + move.t[i]), plot.top + (1 - move.torque[i * DOF + joint]) * plotHeight);
      }
      backdropCtx.stroke();
    }
  });
  backdropCtx.restore();
  backdropCtx.textAlign = 'right';
  backdropCtx.fillStyle = style.getPropertyValue('--muted');
  backdropCtx.fillText(seconds(plan.duration), plot.left + plotWidth, height - 1);
  drawingDirty = false;
}

function showFrame() {
  const move = plan.moves.findLast(m => time >= m.start) ?? plan.moves[0];
  const local = clamp(time - move.start, 0, move.duration);
  const sample = clamp(Math.floor(local / CONTROLLER_TICK), 0, move.t.length - 1);
  const next = Math.min(sample + 1, move.t.length - 1);
  const mix = sample === next ? 0 : clamp((local - move.t[sample]) / (move.t[next] - move.t[sample]), 0, 1);
  for (let j = 0; j < DOF; ++j) {
    const a = move.q[sample * DOF + j], b = move.q[next * DOF + j];
    renderPose[j] = a + mix * (b - a);
  }
  const closing = time >= plan.closeStart && time < plan.machineStart;
  const cutting = time >= plan.machineStart && time < plan.machineEnd;
  const waiting = time >= plan.machineEnd && time < plan.openStart;
  const opening = time >= plan.openStart && time < plan.openEnd;
  let openness = 1;
  if (closing) openness = (plan.machineStart - time) / (plan.machineStart - plan.closeStart);
  if (cutting || waiting) openness = 0;
  if (opening) openness = (time - plan.openStart) / (plan.openEnd - plan.openStart);
  const carrying = move.loaded && time < move.end;
  const part = carrying ? null : time < plan.moves[4].end ? POSES.seat : POSES.drop;
  scene?.setFrame(renderPose, part, time >= plan.machineEnd, openness, cutting);
  $('robot-state').textContent = move.name;
  $('machine-state').textContent = closing ? 'Shutter closing' : cutting ? 'CNC cutting' : waiting ? 'Waiting for robot' : opening ? 'Shutter opening' : 'Shutter open';
  $('lamp').classList.toggle('active', cutting);
  $('elapsed').textContent = seconds(time);
  $('scrub').value = time;
  tracks.forEach(track => track.style.setProperty('--cursor', `${100 * time / plan.duration}%`));

  let highest = 0;
  const loads = move.torque.subarray(sample * DOF, (sample + 1) * DOF);
  for (let j = 1; j < DOF; ++j) if (loads[j] > loads[highest]) highest = j;
  joints.forEach(({ row, value }, i) => {
    value.textContent = percentage(loads[i]);
    row.classList.toggle('active', i === highest);
  });
  if (drawingDirty) drawChart();
  ctx.clearRect(0, 0, chart.width, chart.height);
  ctx.drawImage(backdrop, 0, 0);
  ctx.save();
  ctx.scale(chart.width / chart.clientWidth, chart.height / chart.clientHeight);
  ctx.strokeStyle = getComputedStyle(document.documentElement).getPropertyValue('--text');
  const x = plot.left + plotWidth * time / plan.duration;
  ctx.beginPath();
  ctx.moveTo(x, plot.top);
  ctx.lineTo(x, plot.top + plotHeight);
  ctx.stroke();
  ctx.restore();
  renderedTime = time;
}

function seek(value) {
  if (!plan) return;
  setPlaying(false);
  time = clamp(value, 0, plan.duration);
  showFrame();
}
$('scrub').addEventListener('input', event => seek(Number(event.target.value)));
$('restart').addEventListener('click', () => seek(0));
$('view').addEventListener('click', () => scene?.resetView());
$('play').addEventListener('click', () => {
  if (time >= plan.duration) time = 0;
  setPlaying(!playing);
});
for (const track of tracks) track.addEventListener('click', event => {
  if (plan) seek((event.clientX - track.getBoundingClientRect().left) / track.clientWidth * plan.duration);
});
chart.addEventListener('click', event => {
  if (plan) seek((event.offsetX - plot.left) / plotWidth * plan.duration);
});
new ResizeObserver(() => { drawingDirty = true; }).observe(chart);
window.addEventListener('themechange', () => { drawingDirty = true; });

let previous = performance.now();
function frame(now) {
  if (playing && plan) {
    time = Math.min(plan.duration, time + (now - previous) / 1000);
    if (time === plan.duration) setPlaying(false);
  }
  previous = now;
  if (plan && (time !== renderedTime || drawingDirty)) showFrame();
  scene?.render();
  requestAnimationFrame(frame);
}

createScene($('scene')).then(view => {
  scene = view;
  view.setFrame(HOME, POSES.pick, false, 1, false);
  if (plan) {
    view.setPaths(plan.moves);
    showFrame();
  }
}).catch(error => {
  const message = document.createElement('p');
  message.className = 'scene-error';
  message.textContent = `3D cell unavailable. ${error.message}`;
  $('scene').parentElement.append(message);
});
requestPlan();
requestAnimationFrame(frame);
