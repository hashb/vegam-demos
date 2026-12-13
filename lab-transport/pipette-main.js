import { DOF } from '../bin-picking/kinematics.js';
import { bindTrack, createChart, cssVar, drawOverlays, sampleIndexAt } from '../shared/plots.js';
import { ASPIRATE_SECONDS, DISPENSE_SECONDS, PIPETTE } from './pipette-cell.js';
import { DEFAULT_TIP_JERK, DRIP_CUE_THRESHOLD, PIPETTE_SAMPLE_DT, TIP_JERK_RANGE } from './pipette-planner.js';
import { createScene } from './scene.js';

const $ = (id) => document.getElementById(id);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });
const MODES = { protected: 'Tip jerk limit', baseline: 'Joint limits' };
const PHASE_NAMES = { aspirate: 'Aspirate', transfer: 'Transfer', dispense: 'Dispense', return: 'Return' };
const sec = (v) => `${v.toFixed(2)} s`;
const peak = (arr) => arr.reduce((p, v) => Math.max(p, v), 0);

const control = $('tip-jerk');
[control.min, control.max] = TIP_JERK_RANGE;
control.value = DEFAULT_TIP_JERK;
$('tip-jerk-value').textContent = `${control.value} m/s³`;

let scene = null, profiles = null, mode = 'protected';
let time = 0, hold = 0, playback = 1;
let playing = !matchMedia('(prefers-reduced-motion: reduce)').matches;
let lastFrame = -1, lastPathKey = null, request = 0, busy = false, requestedCap, delay;
let plotTransfer = null, plotOther = null;

const phaseButtons = Object.entries(PHASE_NAMES).map(([key, label]) => {
  const button = document.createElement('button');
  button.type = 'button';
  button.textContent = label;
  button.disabled = true;
  button.addEventListener('click', () => {
    if (!profiles) return;
    seek(cycle(profiles[mode]).starts[key]);
  });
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
  const btn = $('pause');
  btn.title = value ? 'Pause (space)' : 'Play (space)';
  btn.setAttribute('aria-label', value ? 'Pause' : 'Play');
  btn.querySelector('use').setAttribute('href', value ? '#i-pause' : '#i-play');
}

function seek(next) {
  if (!profiles) return;
  time = Math.max(0, Math.min(next, cycle(profiles[mode]).duration));
  hold = 0;
  setPlaying(false);
  lastFrame = -1;
}

function seekTransfer(tLocal) {
  if (!profiles) return;
  seek(ASPIRATE_SECONDS + Math.max(0, Math.min(profiles[mode].duration, tLocal)));
}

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

// Resample comparison acceleration onto the active transfer's time grid (padded with null past its end).
function alignedAccel(active, other) {
  const out = new Array(active.t.length);
  for (let i = 0; i < active.t.length; ++i) {
    const t = active.t[i];
    if (t > other.duration) { out[i] = null; continue; }
    const k = Math.min(other.accel.length - 1, Math.round(t / PIPETTE_SAMPLE_DT));
    out[i] = other.accel[k];
  }
  return out;
}

const jerkChart = createChart($('plot-jerk'), {
  height: 152,
  ySize: 42,
  yFormat: (v) => String(Math.round(v)),
  yRange: (_, lo, hi) => {
    const cap = profiles?.cap ?? DEFAULT_TIP_JERK;
    const top = Math.max(hi, cap * 1.15, DRIP_CUE_THRESHOLD * 1.12);
    const step = top > 60 ? 25 : 10;
    return [0, Math.ceil(top / step) * step];
  },
  series: [
    { label: 'Tip jerk', stroke: '--series', width: 1.7 },
  ],
  decorate: (u, colors) => {
    if (!plotTransfer || !profiles) return;
    const vlines = [];
    if (plotTransfer.drip) {
      vlines.push({ at: plotTransfer.drip.time, color: colors.error, width: 1.6 });
    }
    // Red danger shading above the illustrative drip cue threshold
    drawOverlays(u, {
      limit: { value: DRIP_CUE_THRESHOLD, color: colors.error, dash: [4, 4], width: 1.1 },
      overShade: true,
      vlines,
      colors,
    });
    // Selected tip jerk cap line
    drawOverlays(u, {
      limit: { value: profiles.cap, color: cssVar('--return'), dash: [5, 3], width: 1.4 },
      colors,
    });
  },
  onSeek: seekTransfer,
  tipFormat: (t) => {
    if (!plotTransfer) return '';
    const i = sampleIndexAt(plotTransfer.t, t);
    return `<b>${t.toFixed(2)} s</b> · ${plotTransfer.jerk[i].toFixed(1)} m/s³`;
  },
});

const accelChart = createChart($('plot-accel'), {
  height: 152,
  ySize: 40,
  yFormat: (v) => v.toFixed(v >= 10 || v === 0 ? 0 : 1),
  yRange: (_, lo, hi) => [0, Math.max(4, Math.ceil(hi / 2) * 2)],
  series: [
    { label: 'Comparison', stroke: () => cssVar('--muted') + '80', width: 1.2, dash: [4, 3] },
    { label: 'Active', stroke: '--series', width: 1.8 },
  ],
  decorate: (u, colors) => {
    if (!plotTransfer?.drip) return;
    drawOverlays(u, { vlines: [{ at: plotTransfer.drip.time, color: colors.error, width: 1.4 }], colors });
  },
  onSeek: seekTransfer,
  tipFormat: (t) => {
    if (!plotTransfer) return '';
    const i = sampleIndexAt(plotTransfer.t, t);
    return `<b>${t.toFixed(2)} s</b> · ${plotTransfer.accel[i].toFixed(2)} m/s²`;
  },
});

function updateTrackDecorations(move) {
  const track = $('track');
  for (const el of track.querySelectorAll('.band, .mark')) el.remove();
  const { starts, duration } = cycle(move);
  const addBand = (a, b, bg, title) => {
    const el = document.createElement('div');
    el.className = 'band';
    el.style.left = `${(100 * a) / duration}%`;
    el.style.width = `${(100 * (b - a)) / duration}%`;
    el.style.background = bg;
    el.title = title;
    track.prepend(el);
  };
  addBand(starts.aspirate, starts.transfer, 'color-mix(in srgb, var(--return) 30%, transparent)', 'Aspirate');
  addBand(starts.dispense, starts.return, 'color-mix(in srgb, var(--return) 30%, transparent)', 'Dispense');
  if (move.drip) {
    const m = document.createElement('div');
    m.className = 'mark';
    m.style.left = `${(100 * (starts.transfer + move.drip.time)) / duration}%`;
    m.style.background = 'var(--error)';
    m.title = `Illustrative drip cue (${move.drip.time.toFixed(2)} s into transfer)`;
    track.append(m);
  }
}

function updateTable() {
  if (!profiles) return;
  const safe = profiles.protected, fast = profiles.baseline;
  const setCell = (id, text, isActive, cls = '') => {
    const el = $(id);
    el.textContent = text;
    el.className = (isActive ? 'active ' : '') + cls;
  };
  setCell('safe-time', sec(safe.duration), mode === 'protected');
  setCell('fast-time', sec(fast.duration), mode === 'baseline');
  setCell('safe-jerk', `${peak(safe.jerk).toFixed(1)} m/s³`, mode === 'protected');
  setCell('fast-jerk', `${peak(fast.jerk).toFixed(1)} m/s³`, mode === 'baseline', peak(fast.jerk) > DRIP_CUE_THRESHOLD ? 'over' : '');
  setCell('safe-accel', `${peak(safe.accel).toFixed(1)} m/s²`, mode === 'protected');
  setCell('fast-accel', `${peak(fast.accel).toFixed(1)} m/s²`, mode === 'baseline');
  setCell('safe-drip', safe.drip ? 'Triggered' : 'Clear', mode === 'protected', safe.drip ? 'over' : 'ok');
  setCell('fast-drip', fast.drip ? 'Triggered' : 'Clear', mode === 'baseline', fast.drip ? 'over' : 'ok');

  const dropPct = Math.round((1 - peak(safe.jerk) / peak(fast.jerk)) * 100);
  const dt = safe.duration - fast.duration;
  if (mode === 'protected') {
    $('insight').innerHTML = `<b>Tip jerk limit</b> caps 3D nozzle jerk at <b>${profiles.cap} m/s³</b> (${dropPct}% lower than joint limits alone) for <b>+${dt.toFixed(2)} s</b> of transfer time, smoothing tip acceleration into clean S-curves.`;
  } else {
    $('insight').innerHTML = `<b>Joint limits</b> ignore the 515 mm glass pipette lever arm: tip jerk spikes to <b>${peak(fast.jerk).toFixed(1)} m/s³</b> with sharp acceleration peaks, triggering the drip cue above the bench.`;
  }
}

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
  document.body.dataset.tone = mode === 'protected' ? 'primary' : 'alt';
  for (const btn of document.querySelectorAll('#modes button')) {
    btn.setAttribute('aria-pressed', String(btn.dataset.mode === mode));
  }
  $('active-mode').textContent = MODES[mode];
  $('accel-ref-label').textContent = mode === 'protected' ? 'Joint limits' : 'Tip jerk limit';
  scene?.applyTheme();
  if (profiles) {
    plotTransfer = profiles[mode];
    plotOther = profiles[mode === 'protected' ? 'baseline' : 'protected'];
    $('duration').textContent = cycle(plotTransfer).duration.toFixed(2);
    updateTrackDecorations(plotTransfer);
    updateTable();
    lastPathKey = null;
    jerkChart.setData([Array.from(plotTransfer.t), Array.from(plotTransfer.jerk)], plotTransfer.duration);
    accelChart.setData([
      Array.from(plotTransfer.t),
      alignedAccel(plotTransfer, plotOther),
      Array.from(plotTransfer.accel),
    ], plotTransfer.duration);
  }
  lastFrame = -1;
}

for (const btn of document.querySelectorAll('#modes button')) {
  btn.addEventListener('click', () => selectMode(btn.dataset.mode));
}

function requestPlan() {
  if (busy) return;
  busy = true;
  requestedCap = Number(control.value);
  $('note').textContent = profiles ? 'Replanning with updated tip jerk cap…' : '';
  if (!profiles) $('status').textContent = 'Planning pipette motion…';
  worker.postMessage({ id: ++request, cap: requestedCap });
}

control.addEventListener('input', () => {
  $('tip-jerk-value').textContent = `${control.value} m/s³`;
  clearTimeout(delay);
  delay = setTimeout(requestPlan, 140);
});
$('settings').addEventListener('submit', (e) => e.preventDefault());
$('settings').addEventListener('reset', () => {
  queueMicrotask(() => {
    control.value = DEFAULT_TIP_JERK;
    $('tip-jerk-value').textContent = `${control.value} m/s³`;
    requestPlan();
  });
});

worker.onmessage = ({ data }) => {
  if (data.id !== request) return;
  busy = false;
  if (Number(control.value) !== requestedCap) { requestPlan(); return; }
  if (data.error) { $('insight').textContent = data.error; return; }
  const first = !profiles;
  profiles = data.profiles;
  $('pause').disabled = $('restart').disabled = false;
  phaseButtons.forEach(({ button }) => { button.disabled = false; });
  $('note').textContent = '';
  if (first) {
    // Start mid-aspirate so the pipette fills and immediately lifts into the loaded transfer.
    time = Math.max(0, ASPIRATE_SECONDS - 0.6);
    setPlaying(!matchMedia('(prefers-reduced-motion: reduce)').matches);
  } else {
    time = Math.min(time, cycle(profiles[mode]).duration);
  }
  selectMode(mode);
};
worker.onerror = (event) => { $('insight').textContent = event.message || 'The planner worker could not start.'; };

function showFrame() {
  const transfer = profiles[mode], returning = profiles.returnMove;
  const { starts, duration } = cycle(transfer);
  const phase = time < starts.transfer ? 'aspirate' : time < starts.dispense ? 'transfer' : time < starts.return ? 'dispense' : 'return';
  let q, aspirated = PIPETTE.capacity, delivered = 0;
  let curJerk = 0;
  const dripAge = transfer.drip ? time - starts.transfer - transfer.drip.time : -1;
  const lost = dripAge >= 0 ? 0.03 : 0;
  if (phase === 'aspirate') {
    q = transfer.q.subarray(0, DOF);
    aspirated *= time / ASPIRATE_SECONDS;
  } else if (phase === 'transfer') {
    const i = Math.min(transfer.t.length - 1, Math.round((time - starts.transfer) / PIPETTE_SAMPLE_DT));
    q = transfer.q.subarray(i * DOF, (i + 1) * DOF);
    curJerk = transfer.jerk[i];
  } else if (phase === 'dispense') {
    q = transfer.q.subarray(-DOF);
    delivered = (PIPETTE.capacity - lost) * (time - starts.dispense) / DISPENSE_SECONDS;
  } else {
    const i = Math.min(returning.t.length - 1, Math.round((time - starts.return) / PIPETTE_SAMPLE_DT));
    q = returning.q.subarray(i * DOF, (i + 1) * DOF);
    delivered = PIPETTE.capacity - lost;
  }

  const pathKey = phase === 'return' ? 'return' : phase === 'transfer' || phase === 'aspirate' ? 'transfer' : 'none';
  if (pathKey !== lastPathKey) {
    if (pathKey === 'transfer') scene?.setPath(transfer.tool, null, 12);
    else if (pathKey === 'return') scene?.setPath(null, returning.tool, 12);
    else scene?.setPath(null, null, 12);
    lastPathKey = pathKey;
  }
  scene?.setFrame({ q, aspirated, delivered, volume: aspirated - delivered - lost, phase, drip: transfer.drip, dripAge });
  $('status').textContent = {
    aspirate: 'Drawing 20 mL from source',
    transfer: `Carrying filled pipette · ${curJerk.toFixed(1)} m/s³`,
    dispense: 'Dispensing into receiver',
    return: 'Returning empty (unthrottled)',
  }[phase];
  const lamp = $('lamp');
  lamp.classList.toggle('active', phase === 'aspirate' || phase === 'dispense');
  lamp.classList.toggle('warn', phase === 'transfer' && dripAge >= 0);

  $('time').textContent = time.toFixed(2);
  $('elapsed').style.width = `${(100 * time) / duration}%`;
  for (const { key, button } of phaseButtons) {
    if (key === phase) button.setAttribute('aria-current', 'step');
    else button.removeAttribute('aria-current');
  }
  const held = Math.max(0, aspirated - delivered - lost).toFixed(1);
  $('phase-detail').innerHTML = phase === 'transfer' && dripAge >= 0 && dripAge < 1.1
    ? '<b class="over">Illustrative drop triggered above bench</b>'
    : `<b>${held} mL</b> in pipette · <b>${delivered.toFixed(1)} mL</b> in receiver`;

  const tPlot = phase === 'transfer' ? time - starts.transfer : phase === 'aspirate' ? 0 : transfer.duration;
  jerkChart.setTime(tPlot);
  accelChart.setTime(tPlot);
  lastFrame = time;
}

bindTrack($('track'), () => (profiles ? cycle(profiles[mode]).duration : 0), seek);
$('pause').addEventListener('click', () => {
  if (!profiles) return;
  if (time >= cycle(profiles[mode]).duration) time = 0;
  setPlaying(!playing);
});
$('playback').addEventListener('change', (e) => { playback = Number(e.target.value); });
$('restart').addEventListener('click', () => { time = 0; hold = 0; setPlaying(true); lastFrame = -1; });
const inspect = $('inspect-tip');
$('orbit').addEventListener('click', () => { inspect.setAttribute('aria-pressed', 'false'); scene?.resetView(); });
inspect.addEventListener('click', () => {
  if (!scene) return;
  const active = inspect.getAttribute('aria-pressed') !== 'true';
  inspect.setAttribute('aria-pressed', String(active));
  if (active) scene.inspectTip();
  else scene.resetView();
});
$('show-path').addEventListener('change', (e) => scene?.showPath(e.target.checked));
$('explain').addEventListener('click', () => $('method').showModal());
for (const d of document.querySelectorAll('dialog')) d.querySelector('.close').addEventListener('click', () => d.close());
addEventListener('keydown', (e) => {
  if (e.code === 'Space' && !e.target.closest('input, select, button, dialog')) {
    e.preventDefault();
    $('pause').click();
  }
});

let previous = performance.now();
function frame(now) {
  const dt = Math.min(0.1, (now - previous) / 1000);
  previous = now;
  if (playing && profiles) {
    const end = cycle(profiles[mode]).duration;
    if (time >= end) {
      hold += dt;
      if (hold > 1.2) { time = 0; hold = 0; }
    } else {
      time = Math.min(end, time + dt * playback);
    }
  }
  if (profiles && time !== lastFrame) showFrame();
  scene?.render();
  requestAnimationFrame(frame);
}

createScene($('scene'), { pipette: true }).then((view) => {
  scene = view;
  if (profiles) {
    lastPathKey = null;
    lastFrame = -1;
  }
}).catch((error) => {
  const message = document.createElement('p');
  message.className = 'scene-error';
  message.textContent = `3D cell unavailable. ${error.message}`;
  $('viewport').append(message);
});

requestPlan();
requestAnimationFrame(frame);
