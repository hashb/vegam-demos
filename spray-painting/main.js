import { plot } from '../lab-transport/plot.js';
import { DEFAULT_SETTINGS, JERK_LIMIT, RANGES, SAMPLE_DT } from './cell.js';
import { COLORS, paintPixels } from './coating.js';
import { createScene } from './scene.js';

const $ = id => document.getElementById(id);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });
const names = { controlled: 'Tool speed', joint: 'Joint only' };
document.querySelector('.scale').style.setProperty('--scale', 'linear-gradient(90deg, ' + COLORS.join(', ') + ')');
const buttons = [...document.querySelectorAll('[data-mode]')];
const seconds = value => `${value.toFixed(2)} s`;
const peak = values => values.reduce((max, v) => Math.max(max, v), 0);
const formats = {
  spacing: v => v + ' mm',
  speed: v => v + ' mm/s',
  tolerance: v => v + ' mm',
};
let scene, plan, profile = 'controlled', time = 0, playing = false;
let id = 0, debounce, pending = false, requested, chart, lastRender;
const settings = { ...DEFAULT_SETTINGS };

for (const [key, [lo, hi]] of Object.entries(RANGES)) {
  const input = $(key), label = $(`${key}-value`);
  input.min = lo;
  input.max = hi;
  input.value = DEFAULT_SETTINGS[key];
  label.value = formats[key](DEFAULT_SETTINGS[key]);
  input.addEventListener('input', () => {
    settings[key] = Number(input.value);
    label.value = formats[key](settings[key]);
    clearTimeout(debounce);
    debounce = setTimeout(requestPlan, 170);
  });
}

function setPlaying(value) {
  playing = value;
  const button = $('play');
  button.title = value ? 'Pause' : 'Play';
  button.setAttribute('aria-label', button.title);
  button.querySelector('use').setAttribute('href', value ? '#icon-pause' : '#icon-play');
}

function requestPlan() {
  if (pending) return;
  pending = true;
  requested = { ...settings };
  $('status').textContent = 'Planning spray passes…';
  worker.postMessage({ id: ++id, settings: requested });
}

$('map').addEventListener('change', invalidate);

function timeAtS(move, s) {
  let lo = 0, hi = move.s.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (move.s[mid] < s) lo = mid;
    else hi = mid;
  }
  const width = move.s[hi] - move.s[lo];
  const ratio = width > 0 ? (s - move.s[lo]) / width : 0;
  return move.t[lo] + Math.max(0, Math.min(1, ratio)) * (move.t[hi] - move.t[lo]);
}

function invalidate() { chart = undefined; lastRender = undefined; }
function selectProfile(next) {
  if (plan && profile !== next) {
    const old = plan[profile];
    time = timeAtS(plan[next], old.s[Math.min(old.s.length - 1, Math.round(time / SAMPLE_DT))]);
  }
  profile = next;
  buttons.forEach(button => button.setAttribute('aria-pressed', button.dataset.mode === next));
  $('active-mode').textContent = names[profile];
  if (plan) {
    $('scrub').max = plan[profile].duration.toFixed(3);
    const move = plan[profile];
    scene?.setProfile(move);
    const ctx = $('film').getContext('2d');
    const img = ctx.createImageData(ctx.canvas.width, ctx.canvas.height);
    paintPixels(move.film, img.data, true);
    ctx.putImageData(img, 0, 0);
    $('mean').textContent = 'Mean ' + move.mean.toFixed(1) + ' µm';
  }
  invalidate();
}
buttons.forEach(button => button.addEventListener('click', () => selectProfile(button.dataset.mode)));

function updateComparison() {
  const rows = Object.entries(names).map(([key, label]) => {
    const row = document.createElement('tr');
    const title = document.createElement('th');
    title.scope = 'row';
    title.textContent = label;
    const duration = document.createElement('td');
    duration.textContent = seconds(plan[key].duration);
    const variation = document.createElement('td');
    variation.textContent = plan[key].variation.toFixed(1) + '%';
    const inBand = document.createElement('td');
    inBand.textContent = plan[key].inBand.toFixed(1) + '%';
    row.append(title, duration, variation, inBand);
    return row;
  });
  $('comparison').replaceChildren(...rows);
}

worker.onmessage = ({ data }) => {
  if (data.id !== id) return;
  pending = false;
  if (Object.keys(settings).some(key => settings[key] !== requested[key])) { requestPlan(); return; }
  if (data.error) { $('status').textContent = data.error; return; }
  const first = !plan;
  plan = data.plan;
  updateComparison();
  const area = m => Math.round(m.inBand) + '%';
  $('status').textContent = 'At a constant spray speed, ' + area(plan.controlled) +
    ' of the door spray area falls within 54–66 µm, compared with ' + area(plan.joint) + ' under joint limits alone.';
  // Open on a partially coated panel with the valve on. Replans start at zero.
  const [on, off] = plan[profile].passes[2];
  time = first ? on + (off - on) * 0.35 : 0;
  setPlaying(false);
  $('play').disabled = $('scrub').disabled = false;
  selectProfile(profile);
};
worker.onerror = (event) => { $('status').textContent = event.message || 'The planner worker could not start.'; };

function makeCharts(move) {
  const style = getComputedStyle(document.documentElement);
  const theme = key => style.getPropertyValue(key).trim();
  const target = move.t.map(t => move.passes.some(([on, off]) => t >= on && t <= off) ? plan.settings.speed / 1000 : 0);
  const ymax = key => Math.max(peak(plan.joint[key]), peak(plan.controlled[key])) * 1.1;
  return [
    plot($('feed'), move, ymax('feed'), [
      { color: '--series-vegam', values: move.feed },
      { color: '--series-toppra', values: target, dashed: true },
    ], theme),
    plot($('jerk'), move, ymax('jerk'), [
      { color: '--series-vegam', values: move.jerk },
      { color: '--series-toppra', values: new Float64Array(move.t.length).fill(JERK_LIMIT), dashed: true },
    ], theme),
  ];
}

function showFrame() {
  const move = plan[profile];
  const sample = Math.min(move.t.length - 1, Math.round(time / SAMPLE_DT));
  const pass = move.passes.findIndex(([a, b]) => time >= a && time <= b);
  $('robot-state').textContent = pass >= 0 ? `Spraying pass ${pass + 1} of ${move.passes.length}` : 'Spray off';
  $('lamp').classList.toggle('active', pass >= 0);
  $('elapsed').textContent = `${time.toFixed(2)} / ${seconds(move.duration)}`;
  $('scrub').value = time;
  $('scene-legend').textContent = Math.round(move.feed[sample] * 1000) + ' mm/s along pass · 180 mm standoff';
  scene?.setFrame(move, sample, pass >= 0, $('map').checked);
  chart ??= makeCharts(move);
  chart.forEach(draw => draw(time));
  lastRender = time;
}

new ResizeObserver(invalidate).observe($('plots'));
window.addEventListener('themechange', invalidate);
$('view').addEventListener('click', () => scene?.setView());
$('closeup').addEventListener('click', () => scene?.setView(true));
$('scrub').addEventListener('input', event => { time = Number(event.target.value); setPlaying(false); });
$('play').addEventListener('click', () => {
  if (time >= plan[profile].duration) time = 0;
  setPlaying(!playing);
});

let previous = performance.now();
function frame(now) {
  if (playing && plan) {
    time = Math.min(plan[profile].duration, time + (now - previous) / 1000 * Number($('playback').value));
    if (time === plan[profile].duration) setPlaying(false);
  }
  previous = now;
  if (plan && time !== lastRender) showFrame();
  scene?.render();
  requestAnimationFrame(frame);
}
createScene($('scene')).then(view => { scene = view; selectProfile(profile); }).catch(error => {
  const message = document.createElement('p');
  message.className = 'scene-error';
  message.textContent = `3D cell unavailable. ${error.message}`;
  $('viewport').append(message);
});
requestPlan();
requestAnimationFrame(frame);
