import { DOF } from '../bin-picking/kinematics.js';
import { plot } from '../lab-transport/plot.js';
import { DEFAULT_SETTINGS, MAX_FEED, RANGES } from './cell.js';
import { SAMPLE_DT } from './planner-core.js';
import { createScene } from './scene.js';

const $ = id => document.getElementById(id);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });
const names = { adaptive: 'Adaptive', fixedSafe: 'Conservative', fixedFast: 'Fast fixed' };
const buttons = [...document.querySelectorAll('[data-mode]')];
const seconds = value => `${value.toFixed(2)} s`;
const peak = values => values.reduce((max, v) => Math.max(max, v), 0);
const formats = {
  tolerance: value => `${value.toFixed(3)} mm`,
  cuttingCoefficient: value => `${value} N·s/m`,
  stiffnessScale: value => `${value.toFixed(2)}×`,
};
let scene, plan, profile = 'adaptive', time = 0, playing = false;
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
  $('status').textContent = 'Planning the milling passes…';
  worker.postMessage({ id: ++id, settings: requested });
}

function layers() {
  const map = $('map').checked;
  if (plan) scene?.showLayers(!map, map, $('compliance').checked);
  $('scene-legend').classList.toggle('error-map', map);
  $('scene-legend').textContent = map ? 'Predicted error · low to high' : 'Feed rate · slow to fast';
}
$('map').addEventListener('change', layers);
$('compliance').addEventListener('change', layers);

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
    scene?.setProfile(plan[profile], plan.settings.tolerance / 1000);
  }
  layers();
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
    const error = document.createElement('td');
    const mm = peak(plan[key].error) * 1000;
    error.textContent = `${mm.toFixed(3)} mm`;
    error.classList.toggle('over-tolerance', mm > plan.settings.tolerance * 1.001);
    row.append(title, duration, error);
    return row;
  });
  $('comparison').replaceChildren(...rows);
}

worker.onmessage = ({ data }) => {
  if (data.id !== id) return;
  pending = false;
  if (Object.keys(settings).some(key => settings[key] !== requested[key])) { requestPlan(); return; }
  if (data.error) { $('status').textContent = data.error; return; }
  plan = data.plan;
  updateComparison();
  const gain = plan.fixedSafe.duration - plan.adaptive.duration;
  $('status').textContent = gain > 0.1
    ? `Adaptive feed saves ${seconds(gain)} against the conservative feed at this tolerance.`
    : 'The maximum feed fits within the selected tolerance across this path.';
  time = 0;
  setPlaying(false);
  $('play').disabled = $('scrub').disabled = false;
  selectProfile(profile);
};
worker.onerror = (event) => { $('status').textContent = event.message || 'The planner worker could not start.'; };

function makeCharts(move) {
  const style = getComputedStyle(document.documentElement);
  const theme = key => style.getPropertyValue(key).trim();
  const feed = move.speed.map((v, i) => move.contact[i] > 0.99 ? v * 1000 : 0);
  const errors = move.error.map(value => value * 1000);
  const ymax = 0.15 * Math.ceil(1.08 * Math.max(plan.settings.tolerance, ...Object.keys(names).map(key => peak(plan[key].error) * 1000)) / 0.15);
  return [
    plot($('feed'), move, MAX_FEED * 1000 * 1.1, [{ color: '--series-vegam', values: feed }], theme),
    plot($('error'), move, ymax, [
      { color: '--series-vegam', values: errors },
      { color: '--series-toppra', values: new Float64Array(move.t.length).fill(plan.settings.tolerance), dashed: true },
    ], theme),
  ];
}

function showFrame() {
  const move = plan[profile];
  const sample = Math.min(move.t.length - 1, Math.round(time / SAMPLE_DT));
  const pass = move.passes.findIndex(([a, b]) => time >= a && time <= b);
  $('robot-state').textContent = pass >= 0 ? `Cutting pass ${pass + 1} of ${move.passes.length}` : 'Air move';
  $('lamp').classList.toggle('active', pass >= 0);
  $('elapsed').textContent = `${time.toFixed(2)} / ${seconds(move.duration)}`;
  $('scrub').value = time;
  scene?.setFrame(move.q.subarray(sample * DOF, (sample + 1) * DOF), move.xyz.subarray(3 * sample, 3 * sample + 3), move.compliance.subarray(9 * sample, 9 * sample + 9));
  chart ??= makeCharts(move);
  chart.forEach(draw => draw(time));
  lastRender = time;
}

new ResizeObserver(invalidate).observe($('plots'));
window.addEventListener('themechange', invalidate);
$('view').addEventListener('click', () => scene?.setView());
$('overhead').addEventListener('click', () => scene?.setView(true));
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
