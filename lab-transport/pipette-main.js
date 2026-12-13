import { DOF } from '../bin-picking/kinematics.js';
import { ASPIRATE_SECONDS, DISPENSE_SECONDS, PIPETTE } from './pipette-cell.js';
import { DEFAULT_TIP_JERK, PIPETTE_SAMPLE_DT, TIP_JERK_RANGE } from './pipette-planner.js';
import { plot } from './plot.js';
import { createScene } from './scene.js';

const $ = id => document.getElementById(id);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });
const modes = { protected: 'Tip jerk limit', baseline: 'Joint limits' };
const buttons = [...document.querySelectorAll('[data-mode]')];
const seconds = value => `${value.toFixed(2)} s`;
const peakJerk = move => move.jerk.reduce((peak, v) => Math.max(peak, v), 0);
const phaseNames = { aspirate: 'Aspirate', transfer: 'Transfer', dispense: 'Dispense', return: 'Return' };
const control = $('tip-jerk');
[control.min, control.max] = TIP_JERK_RANGE;
control.value = DEFAULT_TIP_JERK;
$('tip-jerk-value').textContent = `${control.value} m/s³`;

let scene, profiles, mode = 'protected', time = 0, playing = false, backingChart;
let lastFrame, request = 0, busy = false, requestedCap, delay;
const buttonsByPhase = Object.entries(phaseNames).map(([key, label]) => {
  const button = document.createElement('button');
  button.type = 'button';
  button.textContent = label;
  button.disabled = true;
  button.addEventListener('click', () => seek(cycle(profiles[mode]).starts[key]));
  $('phase-track').append(button);
  return { key, button };
});

function cycle(move) {
  const dispense = ASPIRATE_SECONDS + move.duration;
  const returning = dispense + DISPENSE_SECONDS;
  return {
    starts: { aspirate: 0, transfer: ASPIRATE_SECONDS, dispense, return: returning },
    duration: returning + profiles.returnMove.duration,
  };
}

function setPlaying(value) {
  playing = value;
  const button = $('play');
  button.title = value ? 'Pause' : 'Play';
  button.setAttribute('aria-label', button.title);
  button.querySelector('use').setAttribute('href', value ? '#icon-pause' : '#icon-play');
}

function seek(next) {
  time = Math.max(0, Math.min(next, cycle(profiles[mode]).duration));
  setPlaying(false);
}

// Preserve position on the shared path when switching timing profiles.
function timeAtPosition(move, s) {
  let lo = 0, hi = move.s.length - 1;
  while (hi - lo > 1) {
    const mid = (hi + lo) >> 1;
    if (move.s[mid] < s) lo = mid;
    else hi = mid;
  }
  const span = move.s[hi] - move.s[lo];
  const u = span > 0 ? Math.max(0, Math.min(1, (s - move.s[lo]) / span)) : 0;
  return move.t[lo] + u * (move.t[hi] - move.t[lo]);
}

function invalidate() { lastFrame = undefined; backingChart = undefined; }
function selectMode(value) {
  if (profiles && value !== mode && time >= ASPIRATE_SECONDS) {
    const old = profiles[mode], next = profiles[value];
    const local = time - ASPIRATE_SECONDS;
    if (local >= old.duration) time += next.duration - old.duration;
    else {
      const i = Math.min(old.s.length - 1, Math.round(local / PIPETTE_SAMPLE_DT));
      time = ASPIRATE_SECONDS + timeAtPosition(next, old.s[i]);
    }
  }
  mode = value;
  buttons.forEach(button => button.setAttribute('aria-pressed', button.dataset.mode === mode));
  $('active-mode').textContent = modes[mode];
  if (profiles) $('scrub').max = cycle(profiles[mode]).duration.toFixed(3);
  invalidate();
}
buttons.forEach(button => button.addEventListener('click', () => selectMode(button.dataset.mode)));

function requestPlan() {
  if (busy) return;
  busy = true;
  requestedCap = Number(control.value);
  $('status').textContent = 'Planning pipette motion…';
  worker.postMessage({ id: ++request, cap: requestedCap });
}
control.addEventListener('input', () => {
  $('tip-jerk-value').textContent = `${control.value} m/s³`;
  clearTimeout(delay);
  delay = setTimeout(requestPlan, 140);
});
worker.onmessage = ({ data }) => {
  if (data.id !== request) return;
  busy = false;
  if (Number(control.value) !== requestedCap) { requestPlan(); return; }
  if (data.error) { $('status').textContent = data.error; return; }
  profiles = data.profiles;
  for (const [prefix, move] of [['safe', profiles.protected], ['fast', profiles.baseline]]) {
    $(`${prefix}-time`).textContent = seconds(move.duration);
    $(`${prefix}-jerk`).textContent = `${peakJerk(move).toFixed(1)} m/s³`;
    $(`${prefix}-drip`).textContent = move.drip ? 'Triggered' : 'Clear';
  }
  $('status').textContent = 'vegam caps translational jerk at the glass tip during the loaded move. Both profiles follow the same path.';
  $('play').disabled = $('scrub').disabled = false;
  buttonsByPhase.forEach(({ button }) => { button.disabled = false; });
  setPlaying(false);
  time = 0;
  selectMode(mode);
};
worker.onerror = event => { $('status').textContent = event.message || 'The planner worker could not start.'; };

function chart(move) {
  const style = getComputedStyle(document.documentElement);
  const theme = name => style.getPropertyValue(name).trim();
  return plot($('tip-plot'), move, 6 * Math.ceil(1.10 * Math.max(peakJerk(move), profiles.cap) / 6), [
    { color: '--series-vegam', values: move.jerk },
    { color: '--return', values: new Float64Array(move.t.length).fill(profiles.cap), dashed: true },
  ], theme);
}

function showFrame() {
  const transfer = profiles[mode], returning = profiles.returnMove;
  const { starts, duration } = cycle(transfer);
  const phase = time < starts.transfer ? 'aspirate' : time < starts.dispense ? 'transfer' : time < starts.return ? 'dispense' : 'return';
  let q, aspirated = PIPETTE.capacity, delivered = 0;
  const dripAge = transfer.drip ? time - starts.transfer - transfer.drip.time : -1;
  const lost = dripAge >= 0 ? 0.03 : 0; // mL represented by the illustrative drop
  if (phase === 'aspirate') {
    q = transfer.q.subarray(0, DOF);
    aspirated *= time / ASPIRATE_SECONDS;
  } else if (phase === 'transfer') {
    const i = Math.min(transfer.t.length - 1, Math.round((time - starts.transfer) / PIPETTE_SAMPLE_DT));
    q = transfer.q.subarray(i * DOF, (i + 1) * DOF);
  } else if (phase === 'dispense') {
    q = transfer.q.subarray(-DOF);
    delivered = (PIPETTE.capacity - lost) * (time - starts.dispense) / DISPENSE_SECONDS;
  } else {
    const i = Math.min(returning.t.length - 1, Math.round((time - starts.return) / PIPETTE_SAMPLE_DT));
    q = returning.q.subarray(i * DOF, (i + 1) * DOF);
    delivered = PIPETTE.capacity - lost;
  }
  scene?.setFrame({ q, aspirated, delivered, volume: aspirated - delivered - lost, phase, drip: transfer.drip, dripAge });
  $('robot-state').textContent = { aspirate: 'Draw from source', transfer: 'Carry filled pipette', dispense: 'Dispense into receiver', return: 'Return empty' }[phase];
  $('lamp').classList.toggle('active', phase === 'aspirate' || phase === 'dispense');
  $('elapsed').textContent = `${time.toFixed(2)} / ${seconds(duration)}`;
  $('scrub').value = time;
  for (const { key, button } of buttonsByPhase) {
    if (key === phase) button.setAttribute('aria-current', 'step');
    else button.removeAttribute('aria-current');
  }
  const held = Math.max(0, aspirated - delivered - lost).toFixed(1);
  $('phase-detail').textContent = phase === 'transfer' && dripAge >= 0 && dripAge < 0.7
    ? 'Illustrative drop triggered during loaded transit.'
    : `${held} mL in pipette · ${delivered.toFixed(1)} mL in receiver`;
  backingChart ??= chart(transfer);
  backingChart(Math.max(0, Math.min(transfer.duration, time - starts.transfer)));
  lastFrame = time;
}

new ResizeObserver(invalidate).observe($('plots'));
window.addEventListener('themechange', invalidate);
const inspect = $('inspect-tip');
$('view').addEventListener('click', () => { inspect.setAttribute('aria-pressed', 'false'); scene?.resetView(); });
inspect.addEventListener('click', () => {
  if (!scene) return;
  const active = inspect.getAttribute('aria-pressed') !== 'true';
  inspect.setAttribute('aria-pressed', active);
  if (active) scene.inspectTip();
  else scene.resetView();
});
$('scrub').addEventListener('input', event => seek(Number(event.target.value)));
$('play').addEventListener('click', () => {
  if (time >= cycle(profiles[mode]).duration) time = 0;
  setPlaying(!playing);
});

let previous = performance.now();
function frame(now) {
  if (playing && profiles) {
    const end = cycle(profiles[mode]).duration;
    time = Math.min(end, time + (now - previous) / 1000);
    if (time === end) setPlaying(false);
  }
  previous = now;
  if (profiles && time !== lastFrame) showFrame();
  scene?.render();
  requestAnimationFrame(frame);
}
createScene($('scene'), { pipette: true }).then(view => { scene = view; lastFrame = undefined; }).catch(error => {
  const message = document.createElement('p');
  message.className = 'scene-error';
  message.textContent = `3D cell unavailable. ${error.message}`;
  $('viewport').append(message);
});
requestPlan();
requestAnimationFrame(frame);
