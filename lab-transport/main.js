import { DOF } from '../bin-picking/kinematics.js';
import { bindTrack, createChart, cssVar, drawOverlays, sampleIndexAt } from '../shared/plots.js';
import { DEFAULT_FRICTION, FRICTION_RANGE, SAMPLE_DT } from './planner-core.js';
import { CUP } from './liquid.js';
import { createScene } from './scene.js';

const $ = (id) => document.getElementById(id);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });
const MODES = { protected: 'Jerk + friction', jointOnly: 'Joint limits' };
const FREEBOARD_MM = (CUP.height - CUP.fillDepth) * 1000;
const RELEASE_TIME = 0.18;
const volumePerMetre = Math.PI * CUP.radius ** 2 * 1e6;
const sec = (v) => `${v.toFixed(2)} s`;
const ml = (v) => `${v.toFixed(2)} mL`;
const peak = (arr) => arr.reduce((a, b) => Math.max(a, b), 0);

const friction = $('friction');
[friction.min, friction.max] = FRICTION_RANGE;
friction.value = DEFAULT_FRICTION;
$('friction-value').value = Number(friction.value).toFixed(2);

let scene = null, profiles = null, mode = 'protected';
let time = 0, hold = 0, playback = 1;
let playing = !matchMedia('(prefers-reduced-motion: reduce)').matches;
let id = 0, debounce, busy = false, requestedFriction, lastRender = -1, lastPathKey = null;
let activeCarry = null, activeWave = null, activeSpill = null, activeSpillEvents = [];

const cycleTime = (p) => p.carry.duration + RELEASE_TIME + p.empty.duration;

function computeWave(carry) {
  const n = carry.t.length;
  const wave = new Float64Array(n);
  const spill = new Float64Array(n);
  const events = [];
  let prevDepth = CUP.fillDepth;
  for (let i = 0; i < n; ++i) {
    const sx = carry.liquid.tilt[2 * i], sy = carry.liquid.tilt[2 * i + 1];
    wave[i] = CUP.radius * Math.hypot(sx, sy) * 1000;
    const d = carry.liquid.depth[i];
    spill[i] = (CUP.fillDepth - d) * volumePerMetre;
    if (prevDepth - d > 0.00018 && events.length < 6) {
      events.push({
        t: carry.t[i],
        x: carry.xyz[3 * i] + (Math.sin(i * 1.7) * 0.03),
        y: carry.xyz[3 * i + 1] + (Math.cos(i * 2.3) * 0.03),
        scale: Math.min(1.3, 0.55 + (prevDepth - d) * 450),
      });
      prevDepth = d;
    }
  }
  return { wave, spill, events };
}

function setPlaying(value) {
  playing = value;
  const btn = $('pause');
  btn.title = value ? 'Pause (space)' : 'Play (space)';
  btn.setAttribute('aria-label', value ? 'Pause' : 'Play');
  btn.querySelector('use').setAttribute('href', value ? '#i-pause' : '#i-play');
}

function seek(t) {
  if (!profiles) return;
  time = Math.max(0, Math.min(t, cycleTime(profiles[mode])));
  hold = 0;
  setPlaying(false);
  lastRender = -1;
}

const accelChart = createChart($('plot-accel'), {
  height: 152,
  ySize: 40,
  yFormat: (v) => v.toFixed(v >= 10 || v === 0 ? 0 : 1),
  yRange: (_, lo, hi) => [0, Math.max(3, Math.ceil(hi * 1.1))],
  series: [
    { label: 'Along tray', stroke: '--series', width: 1.8 },
    { label: 'Friction cone', stroke: '--return', width: 1.4, dash: [5, 4] },
  ],
  decorate: (u, colors) => {
    if (!activeCarry) return;
    // Shade intervals where lateral acceleration exceeds the moving tray friction limit
    const { ctx, bbox: { left, top, width, height } } = u;
    ctx.save();
    ctx.beginPath();
    ctx.rect(left, top, width, height);
    ctx.clip();
    ctx.fillStyle = colors.error + '1c';
    const { t, planar, limit } = activeCarry;
    let open = -1;
    for (let i = 0; i <= t.length; ++i) {
      const over = i < t.length && planar[i] > limit[i] * 1.01;
      if (over && open < 0) open = i;
      if (!over && open >= 0) {
        const x0 = u.valToPos(t[open], 'x', true);
        const x1 = u.valToPos(t[Math.min(i, t.length - 1)], 'x', true);
        ctx.fillRect(x0, top, Math.max(1.5, x1 - x0), height);
        open = -1;
      }
    }
    ctx.restore();
  },
  onSeek: (t) => seek(t),
  tipFormat: (t) => {
    if (!activeCarry) return '';
    const i = sampleIndexAt(activeCarry.t, t);
    const ratio = activeCarry.limit[i] > 0 ? Math.round((100 * activeCarry.planar[i]) / activeCarry.limit[i]) : 0;
    return `<b>${t.toFixed(2)} s</b> · ${activeCarry.planar[i].toFixed(2)} / ${activeCarry.limit[i].toFixed(2)} m/s² (${ratio}%)`;
  },
});

const waveChart = createChart($('plot-wave'), {
  height: 152,
  ySize: 42,
  yFormat: (v) => v.toFixed(v === 0 ? 0 : 1),
  yRange: (_, lo, hi) => [0, Math.max(5, Math.ceil(Math.max(hi, FREEBOARD_MM * 1.25)))],
  series: [
    { label: 'Wave rise at rim', stroke: '--series', width: 1.8 },
  ],
  decorate: (u, colors) => {
    drawOverlays(u, {
      limit: { value: FREEBOARD_MM, color: colors.error, dash: [5, 4], width: 1.3 },
      overShade: true,
      colors,
    });
  },
  onSeek: (t) => seek(t),
  tipFormat: (t) => {
    if (!activeCarry || !activeWave) return '';
    const i = sampleIndexAt(activeCarry.t, t);
    return `<b>${t.toFixed(2)} s</b> · wave ${activeWave[i].toFixed(2)} mm · spilled ${activeSpill[i].toFixed(2)} mL`;
  },
});

function updateTrackDecorations(profile) {
  const track = $('track');
  for (const el of track.querySelectorAll('.band, .mark')) el.remove();
  const dur = cycleTime(profile);
  const rel = document.createElement('div');
  rel.className = 'mark';
  rel.style.left = `${(100 * profile.carry.duration) / dur}%`;
  rel.style.background = 'var(--release)';
  rel.title = `Dock & release rack (${sec(profile.carry.duration)})`;
  track.append(rel);
}

function updateTable() {
  if (!profiles) return;
  const stats = {};
  for (const key of ['protected', 'jointOnly']) {
    const p = profiles[key];
    let maxRatio = 0;
    for (let i = 0; i < p.carry.t.length; ++i) {
      if (p.carry.limit[i] > 0) maxRatio = Math.max(maxRatio, p.carry.planar[i] / p.carry.limit[i]);
    }
    const { wave } = computeWave(p.carry);
    stats[key] = {
      carry: p.carry.duration,
      empty: p.empty.duration,
      fric: maxRatio,
      wave: peak(wave),
      spill: p.carry.liquid.spilledMl,
    };
  }
  const setCell = (id, text, active, cls = '') => {
    const el = $(id);
    el.textContent = text;
    el.className = (active ? 'active ' : '') + cls;
  };
  for (const [key, prefix] of [['protected', 'safe'], ['jointOnly', 'fast']]) {
    const s = stats[key], act = mode === key;
    setCell(`${prefix}-time`, sec(s.carry), act);
    setCell(`${prefix}-return`, sec(s.empty), act);
    setCell(`${prefix}-fric`, `${Math.round(s.fric * 100)}%`, act, s.fric > 1.02 ? 'over' : '');
    setCell(`${prefix}-wave`, `${s.wave.toFixed(1)} mm`, act, s.wave > FREEBOARD_MM ? 'over' : '');
    setCell(`${prefix}-spill`, ml(s.spill), act, s.spill > 0.005 ? 'over' : 'ok');
  }
  if (mode === 'protected') {
    $('insight').innerHTML = `<b>Jerk + friction</b> holds lateral specific force within the tilted <b>μ = ${profiles.friction.toFixed(2)}</b> cone (peak wave <b>${stats.protected.wave.toFixed(1)} mm</b> &lt; 3.5 mm rim, <b>0.00 mL</b> spilled), then relaxes on the empty return.`;
  } else {
    $('insight').innerHTML = `<b>Joint limits</b> exceed the tray friction cone by <b>${Math.round(stats.jointOnly.fric * 100)}%</b>, driving a <b>${stats.jointOnly.wave.toFixed(1)} mm</b> slosh wave past the 3.5 mm rim and spilling <b>${ml(stats.jointOnly.spill)}</b> per tube.`;
  }
}

function selectMode(selected) {
  const old = profiles?.[mode];
  const next = profiles?.[selected];
  if (old && next && old !== next) {
    if (time <= old.carry.duration) time = (time / old.carry.duration) * next.carry.duration;
    else {
      const afterCarry = time - old.carry.duration;
      const emptyTime = Math.max(0, afterCarry - RELEASE_TIME);
      time = next.carry.duration + Math.min(RELEASE_TIME, afterCarry) + (emptyTime / old.empty.duration) * next.empty.duration;
    }
  }
  mode = selected;
  document.body.dataset.tone = mode === 'protected' ? 'primary' : 'alt';
  for (const btn of document.querySelectorAll('#modes button')) {
    btn.setAttribute('aria-pressed', String(btn.dataset.mode === mode));
  }
  $('active-mode').textContent = MODES[mode];
  scene?.applyTheme();
  if (next) {
    activeCarry = next.carry;
    const computed = computeWave(activeCarry);
    activeWave = computed.wave;
    activeSpill = computed.spill;
    activeSpillEvents = computed.events;
    $('duration').textContent = cycleTime(next).toFixed(2);
    updateTrackDecorations(next);
    updateTable();
    lastPathKey = null;
    accelChart.setData([Array.from(activeCarry.t), Array.from(activeCarry.planar), Array.from(activeCarry.limit)], activeCarry.duration);
    waveChart.setData([Array.from(activeCarry.t), Array.from(activeWave)], activeCarry.duration);
  }
  lastRender = -1;
}

for (const btn of document.querySelectorAll('#modes button')) {
  btn.addEventListener('click', () => selectMode(btn.dataset.mode));
}

function requestPlan() {
  if (busy) return;
  requestedFriction = Number(friction.value);
  busy = true;
  $('note').textContent = profiles ? 'Replanning with updated tray friction…' : '';
  if (!profiles) $('status').textContent = 'Planning the transfer…';
  worker.postMessage({ id: ++id, friction: requestedFriction });
}

friction.addEventListener('input', () => {
  $('friction-value').value = Number(friction.value).toFixed(2);
  clearTimeout(debounce);
  debounce = setTimeout(requestPlan, 140);
});
$('settings').addEventListener('submit', (e) => e.preventDefault());
$('settings').addEventListener('reset', () => {
  queueMicrotask(() => {
    friction.value = DEFAULT_FRICTION;
    $('friction-value').value = DEFAULT_FRICTION.toFixed(2);
    requestPlan();
  });
});

worker.onmessage = ({ data }) => {
  if (data.id !== id) return;
  busy = false;
  if (Number(friction.value) !== requestedFriction) { requestPlan(); return; }
  if (data.error) { $('insight').textContent = data.error; return; }
  const first = !profiles;
  profiles = data.profiles;
  scene?.setDockPoses(profiles.protected.carry.q.subarray(0, DOF), profiles.protected.carry.q.subarray(-DOF));
  $('pause').disabled = $('restart').disabled = false;
  $('note').textContent = '';
  if (first) {
    time = 0;
    setPlaying(!matchMedia('(prefers-reduced-motion: reduce)').matches);
  } else {
    time = Math.min(time, cycleTime(profiles[mode]));
  }
  selectMode(mode);
};
worker.onerror = (event) => { $('insight').textContent = event.message || 'The planner worker could not start.'; };

function showFrame() {
  const profile = profiles[mode];
  const { carry, empty } = profile;
  const dur = cycleTime(profile);
  const isCarrying = time <= carry.duration;
  const releasing = !isCarrying && time < carry.duration + RELEASE_TIME;
  const afterCarry = Math.max(0, time - carry.duration);
  const move = isCarrying ? carry : empty;
  const local = isCarrying ? time : Math.max(0, afterCarry - RELEASE_TIME);
  const i = Math.min(move.t.length - 1, Math.round(local / SAMPLE_DT));
  const q = move.q.subarray(i * DOF, (i + 1) * DOF);
  const liquidAt = isCarrying ? i : carry.t.length - 1;
  const settling = Math.exp(-12 * afterCarry);
  const visibleSpots = activeSpillEvents.filter((ev) => time >= ev.t);

  const pathKey = isCarrying ? 'carry' : releasing ? 'none' : 'empty';
  if (pathKey !== lastPathKey) {
    if (pathKey === 'carry') scene?.setPath(carry.xyz, null, 3);
    else if (pathKey === 'empty') scene?.setPath(null, empty.xyz, 3);
    else scene?.setPath(null, null, 3);
    lastPathKey = pathKey;
  }
  scene?.setFrame(
    q,
    isCarrying ? null : carry.q.subarray(-DOF),
    carry.liquid.depth[liquidAt],
    carry.liquid.tilt[liquidAt * 2] * settling,
    carry.liquid.tilt[liquidAt * 2 + 1] * settling,
    Math.min(1, afterCarry / RELEASE_TIME),
    visibleSpots,
  );

  const curWave = isCarrying ? activeWave[i] : activeWave[liquidAt] * settling;
  const spilledNow = activeSpill[liquidAt];
  $('status').textContent = isCarrying
    ? `Carrying rack · wave ${curWave.toFixed(1)} mm`
    : releasing ? 'Releasing rack at analyzer' : 'Returning empty (constraints relaxed)';
  const lamp = $('lamp');
  lamp.classList.toggle('active', !isCarrying);
  lamp.classList.toggle('warn', isCarrying && (carry.planar[i] > carry.limit[i] * 1.01 || spilledNow > 0.005));

  $('time').textContent = time.toFixed(2);
  $('elapsed').style.width = `${(100 * time) / dur}%`;
  const tPlot = Math.min(time, carry.duration);
  accelChart.setTime(tPlot);
  waveChart.setTime(tPlot);
  lastRender = time;
}

bindTrack($('track'), () => (profiles ? cycleTime(profiles[mode]) : 0), seek);
$('pause').addEventListener('click', () => {
  if (!profiles) return;
  if (time >= cycleTime(profiles[mode])) time = 0;
  setPlaying(!playing);
});
$('playback').addEventListener('change', (e) => { playback = Number(e.target.value); });
$('restart').addEventListener('click', () => { time = 0; hold = 0; setPlaying(true); lastRender = -1; });
const inspect = $('inspect-rack');
$('orbit').addEventListener('click', () => { inspect.setAttribute('aria-pressed', 'false'); scene?.resetView(); });
inspect.addEventListener('click', () => {
  if (!scene) return;
  const zoom = inspect.getAttribute('aria-pressed') !== 'true';
  inspect.setAttribute('aria-pressed', String(zoom));
  if (zoom) scene.inspectRack();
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
    const end = cycleTime(profiles[mode]);
    if (time >= end) {
      hold += dt;
      if (hold > 1.2) { time = 0; hold = 0; }
    } else {
      time = Math.min(end, time + dt * playback);
    }
  }
  if (profiles && time !== lastRender) showFrame();
  scene?.render();
  requestAnimationFrame(frame);
}

createScene($('scene')).then((view) => {
  scene = view;
  if (profiles) {
    scene.setDockPoses(profiles.protected.carry.q.subarray(0, DOF), profiles.protected.carry.q.subarray(-DOF));
    lastPathKey = null;
    lastRender = -1;
  }
}).catch((error) => {
  const p = document.createElement('p');
  p.className = 'scene-error';
  p.textContent = `3D cell unavailable. ${error.message}`;
  $('viewport').append(p);
});

requestPlan();
requestAnimationFrame(frame);
