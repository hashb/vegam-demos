import { HOME } from '../bin-picking/cell.js';
import { DOF } from '../bin-picking/kinematics.js';
import { bindTrack, createChart, cssVar, drawOverlays, sampleIndexAt } from '../shared/plots.js';
import { CONTROLLER_TICK, CYCLE_RANGE, DEFAULT_SETTINGS, MASS_RANGE, POSES, TCP_LIMITS } from './cell.js';
import { createScene } from './scene.js';

const $ = (id) => document.getElementById(id);
const JOINT_NAMES = ['Base', 'Shoulder', 'Elbow', 'W1', 'W2', 'W3'];
const clamp = (x, lo, hi) => Math.min(hi, Math.max(lo, x));
const pct = (v) => `${Math.round(100 * v)}%`;
const sec = (v) => `${v.toFixed(2)} s`;
const peak = (arr) => arr.reduce((a, b) => Math.max(a, b), 0);
const jointColors = () => cssVar('--joints').split(/\s+/);

const massInput = $('mass'), cycleInput = $('cycle');
[massInput.min, massInput.max] = MASS_RANGE;
[cycleInput.min, cycleInput.max] = CYCLE_RANGE;
massInput.value = DEFAULT_SETTINGS.mass;
cycleInput.value = DEFAULT_SETTINGS.machineCycle;

const tracks = [$('robot-track'), $('cnc-track')];
const renderPose = new Float64Array(DOF);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });

let plans = null;
let mode = 'paced';
let scene = null;
let time = 0, hold = 0;
let playing = !matchMedia('(prefers-reduced-motion: reduce)').matches;
let playback = 1;
let renderedTime = -1;
let renderedMoveIdx = -1;
let requestId = 0, pending = false, requestedAgain = false, debounce;
let seriesData = null;

// Joint torque legend elements
const jointEls = JOINT_NAMES.map((name, j) => {
  const el = document.createElement('span');
  el.className = 'key';
  const val = document.createElement('strong');
  val.textContent = '–';
  el.append(name + ' ', val);
  $('joints').append(el);
  return { el, val, j };
});

function refreshJointLegendColors() {
  const cols = jointColors();
  jointEls.forEach(({ el }, j) => el.style.setProperty('--key', cols[j]));
}
refreshJointLegendColors();
window.addEventListener('themechange', refreshJointLegendColors);

function activePlan() {
  return plans?.[mode] ?? null;
}

function setPlaying(value) {
  playing = value;
  const btn = $('pause');
  btn.title = value ? 'Pause (space)' : 'Play (space)';
  btn.setAttribute('aria-label', value ? 'Pause' : 'Play');
  btn.querySelector('use').setAttribute('href', value ? '#i-pause' : '#i-play');
}

function updateLabels() {
  const m = Number(massInput.value);
  const c = Number(cycleInput.value);
  $('mass-value').value = `${m % 0.5 ? m.toFixed(2) : m.toFixed(1)} kg`;
  $('cycle-value').value = `${c % 0.5 ? c.toFixed(2) : c.toFixed(1)} s`;
}
updateLabels();

function onSettingInput() {
  updateLabels();
  clearTimeout(debounce);
  debounce = setTimeout(requestPlan, 150);
}
massInput.addEventListener('input', onSettingInput);
cycleInput.addEventListener('input', onSettingInput);
$('settings').addEventListener('submit', (e) => e.preventDefault());
$('settings').addEventListener('reset', () => {
  queueMicrotask(() => {
    massInput.value = DEFAULT_SETTINGS.mass;
    cycleInput.value = DEFAULT_SETTINGS.machineCycle;
    onSettingInput();
  });
});

// Build flat time-series arrays over the full cycle for uPlot (including dwells & idle wait).
function buildPlotSeries(plan) {
  const tArr = [], spdArr = [], accArr = [];
  const tqArr = Array.from({ length: DOF }, () => []);
  const slowBands = [];
  const sampleStep = 4; // 16 ms resolution for crisp responsive plots

  for (const move of plan.moves) {
    for (const [w0, w1] of move.windows) {
      slowBands.push({ from: move.start + w0, to: move.start + w1 });
    }
    const n = move.t.length;
    for (let i = 0; i < n; i += sampleStep) {
      tArr.push(move.start + move.t[i]);
      spdArr.push(move.speed[i]);
      accArr.push(move.acceleration[i]);
      for (let j = 0; j < DOF; ++j) tqArr[j].push(move.torque[i * DOF + j]);
    }
    const last = n - 1;
    if (last % sampleStep !== 0) {
      tArr.push(move.start + move.t[last]);
      spdArr.push(move.speed[last]);
      accArr.push(move.acceleration[last]);
      for (let j = 0; j < DOF; ++j) tqArr[j].push(move.torque[last * DOF + j]);
    }
    // If robot pauses during idleWait (Rush mode), hold zero speed and static torque cleanly.
    if (move.idleWait > 0.02) {
      const waitEnd = move.end + move.idleWait - 0.004;
      for (const wt of [move.end + 0.004, waitEnd]) {
        tArr.push(wt);
        spdArr.push(0);
        accArr.push(0);
        for (let j = 0; j < DOF; ++j) tqArr[j].push(move.torque[last * DOF + j]);
      }
    }
  }
  if (tArr.at(-1) < plan.duration) {
    tArr.push(plan.duration);
    spdArr.push(0);
    accArr.push(0);
    const lastMove = plan.moves.at(-1);
    const li = lastMove.t.length - 1;
    for (let j = 0; j < DOF; ++j) tqArr[j].push(lastMove.torque[li * DOF + j]);
  }
  return {
    t: tArr,
    speed: spdArr,
    accel: accArr,
    torque: tqArr,
    slowBands,
    cutBand: { from: plan.machineStart, to: plan.machineEnd },
    duration: plan.duration,
  };
}

function seek(t) {
  const plan = activePlan();
  if (!plan) return;
  setPlaying(false);
  hold = 0;
  time = clamp(t, 0, plan.duration);
  showFrame();
}

const speedChart = createChart($('plot-speed'), {
  height: 146,
  ySize: 40,
  yFormat: (v) => v.toFixed(v >= 1 || v === 0 ? 1 : 2),
  yRange: (_, lo, hi) => [0, Math.max(1.5, Math.ceil(hi * 4) / 4)],
  series: [
    { label: 'TCP speed', stroke: '--series', width: 1.8 },
  ],
  decorate: (u, colors) => {
    if (!seriesData) return;
    const orange = cssVar('--series-toppra');
    drawOverlays(u, {
      bands: seriesData.slowBands.map((b) => ({ ...b, color: orange + '20' })),
      limit: { value: TCP_LIMITS.slowSpeed, color: orange, dash: [5, 4], width: 1.2 },
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    if (!seriesData) return '';
    const i = sampleIndexAt(seriesData.t, t);
    const inSlow = seriesData.slowBands.some((b) => t >= b.from && t <= b.to);
    return `<b>${t.toFixed(2)} s</b> · ${seriesData.speed[i].toFixed(2)} m/s` +
      (inSlow ? ' <span class="m-alt">(slow zone)</span>' : '');
  },
});

const torqueChart = createChart($('plot-torque'), {
  height: 146,
  ySize: 42,
  yFormat: (v) => Math.round(v * 100) + '%',
  yRange: (_, lo, hi) => [0, Math.max(1.12, hi * 1.06)],
  series: JOINT_NAMES.map((label, j) => ({
    label,
    stroke: () => jointColors()[j],
    width: 1.35,
  })),
  decorate: (u, colors) => {
    if (!seriesData) return;
    const orange = cssVar('--series-toppra');
    drawOverlays(u, {
      bands: seriesData.slowBands.map((b) => ({ ...b, color: orange + '1a' })),
      limit: { value: 1, color: colors.limit, dash: [5, 4] },
      overShade: true,
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    if (!seriesData) return '';
    const i = sampleIndexAt(seriesData.t, t);
    let hi = 0;
    for (let j = 1; j < DOF; ++j) if (seriesData.torque[j][i] > seriesData.torque[hi][i]) hi = j;
    return `<b>${t.toFixed(2)} s</b> · ${JOINT_NAMES[hi]} <b>${pct(seriesData.torque[hi][i])}</b>`;
  },
});

function setTimeline(plan) {
  tracks.forEach((tr) => tr.replaceChildren());
  const addBlock = (track, label, start, end, cls = '') => {
    if (end - start < 0.002) return;
    const block = document.createElement('div');
    const text = document.createElement('span');
    block.className = `block ${cls}`;
    block.style.setProperty('--start', `${(100 * start) / plan.duration}%`);
    block.style.setProperty('--width', `${(100 * (end - start)) / plan.duration}%`);
    block.title = `${label}: ${sec(start)} – ${sec(end)} (${sec(end - start)})`;
    text.textContent = label;
    block.append(text);
    track.append(block);
  };
  plan.moves.forEach((move, i) => {
    const label = i === 5 ? 'Return' : move.name;
    addBlock(tracks[0], label, move.start, move.end, move.loaded ? 'loaded' : i === 2 ? 'sync-phase' : '');
    if (move.idleWait > 0.01) {
      addBlock(tracks[0], 'Idle wait', move.end, move.end + move.idleWait, 'idle');
    }
  });
  addBlock(tracks[1], 'Close', plan.closeStart, plan.machineStart, 'door');
  addBlock(tracks[1], 'Cutting', plan.machineStart, plan.machineEnd, 'cutting');
  addBlock(tracks[1], 'Wait for robot', plan.machineEnd, plan.openStart, 'idle');
  addBlock(tracks[1], 'Open', plan.openStart, plan.openEnd, 'door');

  // Update scrub track markers for CNC cutting window
  const track = $('track');
  for (const el of track.querySelectorAll('.band, .mark')) el.remove();
  const cutBand = document.createElement('div');
  cutBand.className = 'band';
  cutBand.style.left = `${(100 * plan.machineStart) / plan.duration}%`;
  cutBand.style.width = `${(100 * (plan.machineEnd - plan.machineStart)) / plan.duration}%`;
  cutBand.style.background = 'color-mix(in srgb, var(--return) 38%, transparent)';
  cutBand.title = 'CNC cutting';
  track.prepend(cutBand);
}

function updateComparison() {
  if (!plans) return;
  for (const m of ['paced', 'rush']) {
    const p = plans[m];
    const ext = p.moves[2];
    const peakAll = p.moves.reduce((acc, mv) => Math.max(acc, peak(mv.torque)), 0);
    const setCell = (id, text) => {
      const el = $(`${id}-${m}`);
      el.textContent = text;
      el.classList.toggle('active', m === mode);
    };
    setCell('c-cycle', sec(p.duration));
    setCell('c-wait', sec(p.idleWait));
    setCell('c-acc', `${peak(ext.acceleration).toFixed(2)} m/s²`);
    setCell('c-extq', pct(peak(ext.torque)));
    setCell('c-peak', pct(peakAll));
  }
  const p = plans.paced, r = plans.rush;
  const pAcc = peak(p.moves[2].acceleration), rAcc = peak(r.moves[2].acceleration);
  const accDrop = rAcc > 0 ? Math.round((1 - pAcc / rAcc) * 100) : 0;
  if (p.delay > CONTROLLER_TICK) {
    $('insight').innerHTML = `CNC cuts in <b>${sec(p.machineCycle)}</b>, shorter than the robot's <b>${sec(p.moves[2].minimum)}</b> exterior move. Both modes run at minimum time and the CNC waits <b>${sec(p.delay)}</b> before reopening.`;
  } else if (mode === 'paced') {
    $('insight').innerHTML = `<b>Paced to CNC</b> stretches the exterior move to match the <b>${sec(p.machineCycle)}</b> cut, eliminating <b>${sec(r.idleWait)}</b> of idle waiting and cutting exterior acceleration by <b>${accDrop}%</b> at the same cycle time.`;
  } else {
    $('insight').innerHTML = `<b>Rush &amp; wait</b> finishes the exterior move in <b>${sec(r.moves[2].duration)}</b> then sits idle for <b>${sec(r.idleWait)}</b> outside the closed shutter—burning <b>${rAcc.toFixed(2)} m/s²</b> peak acceleration for zero cycle-time gain.`;
  }
}

function applyMode(nextMode, preserveTime = true) {
  const prev = activePlan();
  mode = nextMode;
  document.body.dataset.tone = mode === 'paced' ? 'primary' : 'alt';
  for (const btn of document.querySelectorAll('#modes button')) {
    btn.setAttribute('aria-pressed', String(btn.dataset.mode === mode));
  }
  const plan = activePlan();
  if (!plan) return;
  if (preserveTime && prev) {
    time = clamp((time / prev.duration) * plan.duration, 0, plan.duration);
  } else {
    time = 0;
  }
  hold = 0;
  $('duration').textContent = plan.duration.toFixed(2);
  renderedMoveIdx = -1;
  setTimeline(plan);
  seriesData = buildPlotSeries(plan);
  speedChart.setData([seriesData.t, seriesData.speed], plan.duration);
  torqueChart.setData([seriesData.t, ...seriesData.torque], plan.duration);
  updateComparison();
  renderedTime = -1;
  showFrame();
}

for (const btn of document.querySelectorAll('#modes button')) {
  btn.addEventListener('click', () => applyMode(btn.dataset.mode, true));
}

function requestPlan() {
  if (pending) { requestedAgain = true; return; }
  pending = true;
  $('note').textContent = plans ? 'Replanning with updated settings…' : '';
  if (!plans) $('status').textContent = 'Planning the robot cycle…';
  worker.postMessage({
    id: ++requestId,
    settings: { mass: Number(massInput.value), machineCycle: Number(cycleInput.value) },
  });
}

worker.onmessage = ({ data }) => {
  if (data.id !== requestId) return;
  pending = false;
  if (requestedAgain || (data.plans && (
    Number(massInput.value) !== data.plans.paced.mass ||
    Number(cycleInput.value) !== data.plans.paced.machineCycle
  ))) {
    requestedAgain = false;
    clearTimeout(debounce);
    requestPlan();
    return;
  }
  if (data.error) {
    $('insight').textContent = data.error;
    $('status').textContent = 'Planning failed';
    return;
  }
  const first = !plans;
  plans = data.plans;
  $('pause').disabled = $('restart').disabled = false;
  $('note').textContent = '';
  $('plan-info').textContent = `UR5 · RNEA · VAMP · TOPPRA3 · planned in ${(data.ms / 1000).toFixed(2)} s`;
  applyMode(mode, !first);
  if (first) setPlaying(!matchMedia('(prefers-reduced-motion: reduce)').matches);
};
worker.onerror = (event) => { $('insight').textContent = event.message || 'The planner worker could not start.'; };

function showFrame() {
  const plan = activePlan();
  if (!plan) return;
  const moveIndex = Math.max(0, plan.moves.findLastIndex((m) => time >= m.start));
  const move = plan.moves[moveIndex];
  if (moveIndex !== renderedMoveIdx) {
    scene?.setPaths([move]);
    renderedMoveIdx = moveIndex;
  }
  const waitingAtDoor = moveIndex === 2 && move.idleWait > 0 && time > move.end;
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
  const waitingRobot = time >= plan.machineEnd && time < plan.openStart;
  const opening = time >= plan.openStart && time < plan.openEnd;
  let openness = 1;
  if (closing) openness = (plan.machineStart - time) / (plan.machineStart - plan.closeStart);
  if (cutting || waitingRobot) openness = 0;
  if (opening) openness = (time - plan.openStart) / (plan.openEnd - plan.openStart);

  const carrying = move.loaded && time < move.end;
  const part = carrying ? null : time < plan.moves[4].end ? POSES.seat : POSES.drop;
  scene?.setFrame(renderPose, part, time >= plan.machineEnd, openness, cutting, closing || opening);

  const curSpeed = waitingAtDoor ? 0 : move.speed[sample];
  const inSlow = !waitingAtDoor && !!move.slow[sample];
  $('status').textContent = waitingAtDoor ? 'Waiting idle at shutter' : move.name;
  $('machine-state').textContent =
    (closing ? 'Shutter closing' : cutting ? 'CNC cutting' : waitingRobot ? 'CNC waiting for robot' : opening ? 'Shutter opening' : 'Shutter open') +
    ` · ${(curSpeed * 1000).toFixed(0)} mm/s` + (inSlow ? ' · slow zone' : '');
  const lamp = $('lamp');
  lamp.classList.toggle('active', cutting);
  lamp.classList.toggle('warn', inSlow || waitingAtDoor);

  $('time').textContent = time.toFixed(2);
  $('elapsed').style.width = `${(100 * time) / plan.duration}%`;
  tracks.forEach((tr) => tr.style.setProperty('--cursor', `${(100 * time) / plan.duration}%`));

  const loads = move.torque.subarray(sample * DOF, (sample + 1) * DOF);
  let highest = 0;
  for (let j = 1; j < DOF; ++j) if (loads[j] > loads[highest]) highest = j;
  jointEls.forEach(({ el, val }, j) => {
    val.textContent = pct(loads[j]);
    el.classList.toggle('binding', j === highest);
  });

  speedChart.setTime(time);
  torqueChart.setTime(time);
  renderedTime = time;
}

bindTrack($('track'), () => activePlan()?.duration || 0, seek);
for (const tr of tracks) {
  bindTrack(tr, () => activePlan()?.duration || 0, seek);
}
$('pause').addEventListener('click', () => {
  const plan = activePlan();
  if (!plan) return;
  if (time >= plan.duration) time = 0;
  setPlaying(!playing);
});
$('playback').addEventListener('change', (e) => { playback = Number(e.target.value); });
$('restart').addEventListener('click', () => { time = 0; hold = 0; setPlaying(true); showFrame(); });
$('orbit').addEventListener('click', () => scene?.setView('orbit'));
$('closeup').addEventListener('click', () => scene?.setView('closeup'));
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
  const plan = activePlan();
  if (playing && plan) {
    if (time >= plan.duration) {
      hold += dt;
      if (hold > 1.2) { time = 0; hold = 0; }
    } else {
      time = Math.min(plan.duration, time + dt * playback);
    }
  }
  if (plan && time !== renderedTime) showFrame();
  scene?.render();
  requestAnimationFrame(frame);
}

createScene($('scene')).then((view) => {
  scene = view;
  view.setFrame(HOME, POSES.pick, false, 1, false, false);
  const plan = activePlan();
  if (plan) {
    renderedMoveIdx = -1;
    renderedTime = -1;
    showFrame();
  }
}).catch((error) => {
  const msg = document.createElement('p');
  msg.className = 'scene-error';
  msg.textContent = `3D cell unavailable. ${error.message}`;
  $('viewport').append(msg);
});

requestPlan();
requestAnimationFrame(frame);
