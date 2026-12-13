import { bindTrack, createChart, cssVar, drawOverlays } from '../shared/plots.js';
import { DEFAULT_SETTINGS, PANEL, RANGES } from './cell.js';
import { createScene } from './scene.js';

const MODES = {
  coupled: { label: 'Coupled 12-DOF', tone: 'primary' },
  stepSynced: { label: 'Step-synced', tone: 'primary' },
  endSynced: { label: 'End-synced', tone: 'muted' },
  independent: { label: 'Independent', tone: 'alt' },
};

const $ = (id) => document.getElementById(id);
const els = {
  scene: $('scene'),
  lamp: $('lamp'),
  activeMode: $('active-mode'),
  status: $('status'),
  note: $('note'),
  pause: $('pause'),
  playback: $('playback'),
  track: $('track'),
  elapsed: $('elapsed'),
  time: $('time'),
  duration: $('duration'),
  restart: $('restart'),
  insight: $('insight'),
  modes: $('modes'),
  settings: $('settings'),
  syncList: $('sync-list'),
  showPath: $('show-path'),
  orbit: $('orbit'),
  overhead: $('overhead'),
  explain: $('explain'),
  method: $('method'),
};

const controls = {
  armBSpeed: { input: $('armBSpeed'), out: $('armBSpeed-value'), fmt: (v) => `${Math.round(v)}%` },
  blend: { input: $('blend'), out: $('blend-value'), fmt: (v) => `${(v * 1000).toFixed(0)} mrad` },
};
for (const [k, c] of Object.entries(controls)) {
  const [lo, hi] = RANGES[k];
  c.input.min = lo;
  c.input.max = hi;
  c.input.value = DEFAULT_SETTINGS[k];
  c.out.textContent = c.fmt(DEFAULT_SETTINGS[k]);
}

let state = {
  mode: 'coupled',
  plan: null,
  time: 0,
  paused: false,
  speed: Number(els.playback.value),
  requestId: 0,
  planning: false,
};

function currentProfile() {
  return state.plan ? state.plan[state.mode] : null;
}

function sampleIndexAt(profile, t) {
  const times = profile.t;
  if (!times.length) return 0;
  let lo = 0, hi = times.length - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (times[mid] <= t) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

function seek(t) {
  const prof = currentProfile();
  if (!prof) return;
  state.time = Math.max(0, Math.min(prof.duration, t));
  syncFrame();
}

// ---------------------------------------------------------------------------
// uPlot Telemetry Charts

const timelineChart = createChart($('plot-timeline'), {
  height: 152,
  series: [
    { label: 'Arm A', stroke: '--vegam', width: 2.0 },
    { label: 'Arm B', stroke: '--return', width: 1.8, dash: [6, 3] },
  ],
  yRange: () => [0, 104],
  yFormat: (v) => `${Math.round(v)}%`,
  decorate: (u, colors) => {
    const prof = currentProfile();
    if (!prof) return;
    const vlines = [];
    // Draw sync waypoint times for Arm A (blue) and Arm B (teal) on intermediate stations
    for (let k = 1; k < prof.syncTimesA.length - 1; ++k) {
      vlines.push({ at: prof.syncTimesA[k], color: cssVar('--vegam') + '55', width: 1.1, dash: [3, 3] });
      if (Math.abs(prof.syncTimesB[k] - prof.syncTimesA[k]) > 0.015) {
        vlines.push({ at: prof.syncTimesB[k], color: cssVar('--return') + '66', width: 1.1, dash: [3, 3] });
      }
    }
    drawOverlays(u, { vlines, colors });
  },
  onSeek: seek,
  tipFormat: (t) => {
    const prof = currentProfile();
    if (!prof) return null;
    const i = sampleIndexAt(prof, t);
    return `<b>${t.toFixed(2)} s</b> · Arm A ${prof.progA[i].toFixed(0)}% · Arm B ${prof.progB[i].toFixed(0)}%`;
  },
});

const errorChart = createChart($('plot-error'), {
  height: 152,
  series: [{ label: 'Span error', stroke: '--series', width: 1.8 }],
  yRange: (_, lo, hi) => [0, Math.max(12, Math.ceil((hi * 1.15) / 5) * 5)],
  yFormat: (v) => `${Math.round(v)}`,
  decorate: (u, colors) => {
    const prof = currentProfile();
    if (!prof) return;
    const vlines = prof.syncTimesA.slice(1, -1).map((at) => ({
      at, color: colors.limit + '44', width: 1.0, dash: [3, 3],
    }));
    drawOverlays(u, {
      vlines,
      limit: { value: PANEL.toleranceMm, color: cssVar('--error') },
      overShade: true,
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    const prof = currentProfile();
    if (!prof) return null;
    const i = sampleIndexAt(prof, t);
    return `<b>${t.toFixed(2)} s</b> · separation error ${prof.spanErrMm[i].toFixed(1)} mm`;
  },
});

bindTrack(els.track, () => currentProfile()?.duration || 0, seek);

// ---------------------------------------------------------------------------
// Scene & Worker

const scene = await createScene(els.scene);
const worker = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });

function readSettings() {
  return {
    armBSpeed: Number(controls.armBSpeed.input.value),
    blend: Number(controls.blend.input.value),
  };
}

function requestPlan() {
  const id = ++state.requestId;
  state.planning = true;
  els.status.textContent = 'Planning dual-arm trajectories…';
  els.note.textContent = 'Solving independent, duration-stretched and coupled 12-DOF plans';
  els.pause.disabled = els.restart.disabled = true;
  worker.postMessage({ type: 'plan', id, settings: readSettings() });
}

function renderSegmentList(notes) {
  els.syncList.innerHTML = '';
  if (!notes) return;
  for (const seg of notes) {
    const row = document.createElement('div');
    row.className = 'sync-row';
    const limLabel = seg.bottleneck === 'A' ? 'Arm A paces' : 'Arm B paces';
    row.innerHTML =
      `<span>Seg ${seg.segment} (${state.plan.syncNames[seg.segment]})</span>` +
      `<span>A ${seg.tA.toFixed(2)}s · B ${seg.tB.toFixed(2)}s → <b>${seg.synced.toFixed(2)}s</b> (${limLabel})</span>`;
    els.syncList.append(row);
  }
}

function updateComparison() {
  const p = state.plan;
  if (!p) return;
  const rows = [
    ['t', (m) => `${m.duration.toFixed(2)}s`],
    ['g', (m) => `${Math.round(m.arrivalGap * 1000)}ms`],
    ['e', (m) => `${m.peakSpanErrMm.toFixed(1)}mm`],
    ['k', (m) => `${Math.round(m.maxSyncSkewMs)}ms`],
  ];
  for (const mode of ['coupled', 'stepSynced', 'endSynced', 'independent']) {
    const prof = p[mode];
    for (const [prefix, fmt] of rows) {
      const td = $(`${prefix}-${mode}`);
      td.textContent = fmt(prof);
      td.classList.toggle('active', mode === state.mode);
      if (prefix === 'e') {
        td.classList.toggle('ok', prof.peakSpanErrMm <= PANEL.toleranceMm);
        td.classList.toggle('over', prof.peakSpanErrMm > 15);
      }
      if (prefix === 'k') {
        td.classList.toggle('ok', prof.maxSyncSkewMs < 5);
        td.classList.toggle('over', prof.maxSyncSkewMs > 80);
      }
    }
  }
  renderSegmentList(p.stepSynced.segmentNotes);

  if (state.mode === 'coupled') {
    els.insight.innerHTML =
      `One <b>12-joint blended path</b> keeps both arms in continuous lockstep: peak panel separation is only <b class="ok">${p.coupled.peakSpanErrMm.toFixed(1)} mm</b> ` +
      `with <b>0 ms</b> waypoint skew and smooth blended corners (${p.coupled.duration.toFixed(2)} s).`;
  } else if (state.mode === 'stepSynced') {
    els.insight.innerHTML =
      `Each segment takes <code>max(T_A, T_B)</code> and stretches the faster arm with <code>duration</code>—hitting every sync waypoint with <b class="ok">0 ms skew</b>, ` +
      `leaving ${p.stepSynced.peakSpanErrMm.toFixed(1)} mm mid-segment drift.`;
  } else if (state.mode === 'endSynced') {
    els.insight.innerHTML =
      `Stretching the faster arm to match total duration closes the arrival gap to <b>0 ms</b>, ` +
      `but intermediate waypoints still skew by <b class="over">${Math.round(p.endSynced.maxSyncSkewMs)} ms</b> (${p.endSynced.peakSpanErrMm.toFixed(1)} mm strain).`;
  } else {
    els.insight.innerHTML =
      `Independent time-optimal plans finish <b class="over">${Math.round(p.independent.arrivalGap * 1000)} ms</b> apart ` +
      `and rip the shared panel <b class="over">${p.independent.peakSpanErrMm.toFixed(1)} mm</b> out of span mid-transfer.`;
  }
}

function loadActiveMode(resetTime = true) {
  const prof = currentProfile();
  if (!prof || !state.plan) return;
  const meta = MODES[state.mode];
  document.body.dataset.tone = meta.tone;
  els.activeMode.textContent = meta.label;
  for (const btn of els.modes.querySelectorAll('button'))
    btn.setAttribute('aria-pressed', String(btn.dataset.mode === state.mode));

  scene.loadProfile(state.plan, prof);
  els.duration.textContent = prof.duration.toFixed(2);

  // Sync waypoint markers along transport bar
  els.track.querySelectorAll('.mark').forEach((n) => n.remove());
  for (let k = 1; k < prof.syncTimesA.length - 1; ++k) {
    const mk = document.createElement('div');
    mk.className = 'mark';
    mk.style.left = `${(prof.syncTimesA[k] / prof.duration) * 100}%`;
    mk.style.background = cssVar('--vegam');
    els.track.append(mk);
  }

  const xs = Array.from(prof.t);
  timelineChart.setData([xs, Array.from(prof.progA), Array.from(prof.progB)], prof.duration);
  errorChart.setData([xs, Array.from(prof.spanErrMm)], prof.duration);

  if (resetTime) state.time = 0;
  else state.time = Math.min(state.time, prof.duration);
  updateComparison();
  syncFrame();
}

function syncFrame() {
  const prof = currentProfile();
  if (!prof || !state.plan) return;
  const i = sampleIndexAt(prof, state.time);
  const qA = prof.qA.subarray(i * 6, (i + 1) * 6);
  const qB = prof.qB.subarray(i * 6, (i + 1) * 6);
  const errMm = prof.spanErrMm[i];
  scene.setFrame(qA, qB, errMm);

  const strained = errMm > 8;
  els.lamp.className = 'dot' + (strained ? ' warn' : ' active');
  els.status.textContent = strained
    ? `Panel strained · ${errMm.toFixed(1)} mm separation error`
    : `Synchronized · ${errMm.toFixed(1)} mm span error`;
  els.note.textContent = `Arm A ${prof.progA[i].toFixed(0)}% (${prof.durationA.toFixed(2)} s) · Arm B ${prof.progB[i].toFixed(0)}% (${prof.durationB.toFixed(2)} s)`;

  els.time.textContent = state.time.toFixed(2);
  els.elapsed.style.width = `${prof.duration > 0 ? (state.time / prof.duration) * 100 : 0}%`;
  timelineChart.setTime(state.time);
  errorChart.setTime(state.time);
}

worker.onmessage = ({ data }) => {
  if (data.id !== state.requestId) return;
  state.planning = false;
  if (data.type === 'error') {
    els.status.textContent = 'Planning error';
    els.note.textContent = data.message;
    return;
  }
  state.plan = data.plan;
  els.pause.disabled = els.restart.disabled = false;
  loadActiveMode(true);
};

// ---------------------------------------------------------------------------
// UI wiring

els.modes.addEventListener('click', (e) => {
  const btn = e.target.closest('button[data-mode]');
  if (!btn || btn.dataset.mode === state.mode) return;
  state.mode = btn.dataset.mode;
  loadActiveMode(true);
});

let debounce = null;
for (const [k, c] of Object.entries(controls)) {
  c.input.addEventListener('input', () => {
    c.out.textContent = c.fmt(Number(c.input.value));
    clearTimeout(debounce);
    debounce = setTimeout(requestPlan, 120);
  });
}

els.settings.addEventListener('reset', (e) => {
  e.preventDefault();
  for (const [k, c] of Object.entries(controls)) {
    c.input.value = DEFAULT_SETTINGS[k];
    c.out.textContent = c.fmt(DEFAULT_SETTINGS[k]);
  }
  requestPlan();
});

els.showPath.onchange = () => scene.setShowPath(els.showPath.checked);
els.orbit.onclick = () => scene.setView(false);
els.overhead.onclick = () => scene.setView(true);

function setPaused(p) {
  state.paused = p;
  els.pause.innerHTML = `<svg><use href="#i-${p ? 'play' : 'pause'}"/></svg>`;
  els.pause.title = p ? 'Play (space)' : 'Pause (space)';
  els.pause.setAttribute('aria-label', p ? 'Play' : 'Pause');
}
els.pause.onclick = () => setPaused(!state.paused);
els.playback.onchange = () => { state.speed = Number(els.playback.value); };
els.restart.onclick = () => { state.time = 0; setPaused(false); syncFrame(); };

window.addEventListener('keydown', (e) => {
  if (e.code === 'Space' && !e.target.closest('input, select, button, textarea')) {
    e.preventDefault();
    if (!els.pause.disabled) setPaused(!state.paused);
  }
});

els.explain.onclick = () => els.method.showModal();
els.method.querySelector('.close').onclick = () => els.method.close();
els.method.addEventListener('click', (e) => { if (e.target === els.method) els.method.close(); });

let lastTs = performance.now();
function tick(now) {
  requestAnimationFrame(tick);
  const dt = Math.min(0.05, (now - lastTs) / 1000);
  lastTs = now;
  const prof = currentProfile();
  if (prof && !state.paused && !state.planning) {
    state.time += dt * state.speed;
    if (state.time > prof.duration) state.time = 0;
    syncFrame();
  }
  scene.render();
}
requestAnimationFrame(tick);
requestPlan();
