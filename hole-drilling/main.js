import { bindTrack, createChart, cssVar, drawOverlays } from '../shared/plots.js';
import { DEFAULT_SETTINGS, RANGES } from './cell.js';
import { createScene } from './scene.js';

const JOINT_LABELS = ['base', 'shoulder', 'elbow', 'wrist 1', 'wrist 2', 'wrist 3'];
const MODES = {
  blended: { label: 'Blended + wrench', tone: 'primary', colorVar: '--series-vegam' },
  restToRest: { label: 'Rest-to-rest', tone: 'muted', colorVar: '--fixed' },
  noWrench: { label: 'Joints only', tone: 'alt', colorVar: '--series-toppra' },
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
  patterns: $('patterns'),
  settings: $('settings'),
  deflectionCap: $('deflectionCap'),
  showPath: $('show-path'),
  orbit: $('orbit'),
  closeup: $('closeup'),
  explain: $('explain'),
  method: $('method'),
};

const controls = {
  thrustForce: { input: $('thrustForce'), out: $('thrustForce-value'), fmt: (v) => `${Math.round(v)} N` },
  plungeFeed: { input: $('plungeFeed'), out: $('plungeFeed-value'), fmt: (v) => `${Math.round(v)} mm/s` },
};
for (const [k, c] of Object.entries(controls)) {
  const [lo, hi] = RANGES[k];
  c.input.min = lo;
  c.input.max = hi;
  c.input.value = DEFAULT_SETTINGS[k];
  c.out.textContent = c.fmt(DEFAULT_SETTINGS[k]);
}

let state = {
  mode: 'blended',
  pattern: DEFAULT_SETTINGS.pattern,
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

function drilledCountAt(profile, t) {
  let count = 0;
  for (const tc of profile.holeCompleteTimes) {
    if (tc <= t) ++count;
    else break;
  }
  return count;
}

function seek(t) {
  const prof = currentProfile();
  if (!prof) return;
  state.time = Math.max(0, Math.min(prof.duration, t));
  syncFrame();
}

// ---------------------------------------------------------------------------
// uPlot Telemetry Charts

const torqueChart = createChart($('plot-torque'), {
  height: 152,
  series: [
    { label: 'Total torque', stroke: '--series', width: 1.7 },
    { label: 'Thrust JᵀF', stroke: '--warn', width: 1.3 },
  ],
  yRange: (_, lo, hi) => [0, Math.max(115, Math.ceil((hi * 1.1) / 10) * 10)],
  yFormat: (v) => `${Math.round(v)}%`,
  decorate: (u, colors) => {
    const prof = currentProfile();
    if (!prof) return;
    drawOverlays(u, {
      bands: prof.plungeWindows.map(([from, to]) => ({ from, to, color: '#d96b1f24' })),
      limit: { value: 100, color: cssVar('--error') },
      overShade: true,
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    const prof = currentProfile();
    if (!prof) return null;
    const i = sampleIndexAt(prof, t);
    const tot = (prof.torqueRatio[i] * 100).toFixed(1);
    const thr = (prof.thrustRatio[i] * 100).toFixed(1);
    const jn = JOINT_LABELS[prof.worstJoint[i]];
    return `<b>${t.toFixed(2)} s</b> · total ${tot}% (${jn}) · thrust ${thr}%`;
  },
});

const feedChart = createChart($('plot-feed'), {
  height: 152,
  series: [{ label: 'Drill-axis feed', stroke: '--series', width: 1.6 }],
  yRange: (_, lo, hi) => {
    const loB = Math.min(-200, Math.floor((lo * 1.1) / 50) * 50);
    const hiB = Math.max(120, Math.ceil((hi * 1.15) / 50) * 50);
    return [loB, hiB];
  },
  yFormat: (v) => `${Math.round(v)}`,
  decorate: (u, colors) => {
    const prof = currentProfile();
    if (!prof || !state.plan) return;
    drawOverlays(u, {
      bands: prof.plungeWindows.map(([from, to]) => ({ from, to, color: '#d96b1f22' })),
      limit: { value: state.plan.settings.plungeFeed, color: cssVar('--sharp') },
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    const prof = currentProfile();
    if (!prof) return null;
    const i = sampleIndexAt(prof, t);
    const vz = (prof.feedZ[i] * 1000).toFixed(1);
    return `<b>${t.toFixed(2)} s</b> · axial ${vz} mm/s`;
  },
});

bindTrack(els.track, () => currentProfile()?.duration || 0, seek);

// ---------------------------------------------------------------------------
// Scene & Worker

const scene = await createScene(els.scene);
const worker = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });

function readSettings() {
  return {
    pattern: state.pattern,
    thrustForce: Number(controls.thrustForce.input.value),
    plungeFeed: Number(controls.plungeFeed.input.value),
    deflectionCap: els.deflectionCap.checked,
  };
}

function requestPlan() {
  const id = ++state.requestId;
  state.planning = true;
  els.status.textContent = 'Planning rivet grid…';
  els.note.textContent = 'Solving tool-frame plunge feed and process wrench torque in WebAssembly';
  els.pause.disabled = els.restart.disabled = true;
  worker.postMessage({ type: 'plan', id, settings: readSettings() });
}

function updateComparison() {
  const p = state.plan;
  if (!p) return;
  const rows = [
    ['t', (m) => `${m.duration.toFixed(2)} s`],
    ['h', (m) => `${m.perHole.toFixed(2)} s`],
    ['q', (m) => `${Math.round(m.maxTorqueRatio * 100)}%`],
    ['f', (m) => `${Math.round(m.maxPlungeFeed * 1000)} mm/s`],
  ];
  for (const mode of ['blended', 'restToRest', 'noWrench']) {
    const prof = p[mode];
    for (const [prefix, fmt] of rows) {
      const td = $(`${prefix}-${mode}`);
      td.textContent = fmt(prof);
      td.classList.toggle('active', mode === state.mode);
      if (prefix === 'q') {
        td.classList.toggle('over', prof.maxTorqueRatio > 1.015);
        td.classList.toggle('ok', prof.maxTorqueRatio <= 1.015);
      }
      if (prefix === 'f') {
        td.classList.toggle('over', prof.maxPlungeFeed * 1000 > p.settings.plungeFeed * 1.15);
        td.classList.toggle('ok', prof.maxPlungeFeed * 1000 <= p.settings.plungeFeed * 1.05);
      }
    }
  }
  const saved = (1 - p.blended.duration / p.restToRest.duration) * 100;
  if (state.mode === 'blended') {
    els.insight.innerHTML =
      `<b class="ok">${saved.toFixed(0)}% faster</b> than rest-to-rest (${p.blended.perHole.toFixed(2)} s vs ${p.restToRest.perHole.toFixed(2)} s per hole), ` +
      `holding plunge feed at <b>${p.settings.plungeFeed} mm/s</b> and motor torque within <b class="ok">${Math.round(p.blended.maxTorqueRatio * 100)}%</b> under ${p.settings.thrustForce} N thrust.`;
  } else if (state.mode === 'restToRest') {
    els.insight.innerHTML =
      `Stopping at every approach, bottom and retract adds <b>+${(p.restToRest.duration - p.blended.duration).toFixed(2)} s</b> ` +
      `across ${p.holes.length} holes—the short moves between holes dominate total cycle time.`;
  } else {
    els.insight.innerHTML =
      `Without tool-frame feed or process wrench limits, the drill plunges at <b class="over">${Math.round(p.noWrench.maxPlungeFeed * 1000)} mm/s</b> ` +
      `and motor torque surges to <b class="over">${Math.round(p.noWrench.maxTorqueRatio * 100)}%</b> under thrust.`;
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

  scene.loadPlan(state.plan.holes, prof, cssVar(meta.colorVar));
  els.duration.textContent = prof.duration.toFixed(2);

  // Add plunge bands onto the transport scrub bar
  els.track.querySelectorAll('.band').forEach((n) => n.remove());
  for (const [from, to] of prof.plungeWindows) {
    const band = document.createElement('div');
    band.className = 'band';
    band.style.left = `${(from / prof.duration) * 100}%`;
    band.style.width = `${Math.max(0.4, ((to - from) / prof.duration) * 100)}%`;
    band.style.background = '#d96b1f88';
    els.track.append(band);
  }

  const stride = Math.max(1, Math.floor(prof.t.length / 1800));
  const xs = [], tot = [], thr = [], fz = [];
  for (let i = 0; i < prof.t.length; i += stride) {
    xs.push(prof.t[i]);
    tot.push(prof.torqueRatio[i] * 100);
    thr.push(prof.thrustRatio[i] * 100);
    fz.push(prof.feedZ[i] * 1000);
  }
  torqueChart.setData([xs, tot, thr], prof.duration);
  feedChart.setData([xs, fz], prof.duration);

  if (resetTime) state.time = 0;
  else state.time = Math.min(state.time, prof.duration);
  updateComparison();
  syncFrame();
}

function syncFrame() {
  const prof = currentProfile();
  if (!prof || !state.plan) return;
  const i = sampleIndexAt(prof, state.time);
  const q = prof.q.subarray(i * 6, (i + 1) * 6);
  const tcp = prof.xyz.subarray(i * 3, i * 3 + 3);
  const engaged = prof.engagement[i] > 0.15;
  const drilled = drilledCountAt(prof, state.time);
  scene.setFrame(q, drilled, engaged, tcp, state.time);

  const over = prof.torqueRatio[i] > 1.015;
  els.lamp.className = 'dot' + (over ? ' warn' : engaged ? ' active' : '');
  const totPct = Math.round(prof.torqueRatio[i] * 100);
  const feedMm = Math.round(prof.feedZ[i] * 1000);
  els.status.textContent = engaged
    ? `Plunging · ${feedMm} mm/s · ${totPct}% torque`
    : `Transferring · ${Math.round(prof.speed[i] * 1000)} mm/s`;
  els.note.textContent = `${drilled} / ${state.plan.holes.length} holes drilled · ${prof.perHole.toFixed(2)} s/hole · ${state.plan.settings.thrustForce} N thrust`;

  els.time.textContent = state.time.toFixed(2);
  els.elapsed.style.width = `${prof.duration > 0 ? (state.time / prof.duration) * 100 : 0}%`;
  torqueChart.setTime(state.time);
  feedChart.setTime(state.time);
}

worker.onmessage = ({ data }) => {
  if (data.id !== state.requestId) return;
  state.planning = false;
  if (data.type === 'error') {
    els.status.textContent = 'Infeasible under thrust load';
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

els.patterns.addEventListener('click', (e) => {
  const btn = e.target.closest('button[data-pattern]');
  if (!btn || btn.dataset.pattern === state.pattern) return;
  state.pattern = btn.dataset.pattern;
  for (const b of els.patterns.querySelectorAll('button'))
    b.setAttribute('aria-pressed', String(b === btn));
  requestPlan();
});

let debounce = null;
for (const [k, c] of Object.entries(controls)) {
  c.input.addEventListener('input', () => {
    c.out.textContent = c.fmt(Number(c.input.value));
    clearTimeout(debounce);
    debounce = setTimeout(requestPlan, 120);
  });
}
els.deflectionCap.onchange = () => requestPlan();

els.settings.addEventListener('reset', (e) => {
  e.preventDefault();
  state.pattern = DEFAULT_SETTINGS.pattern;
  for (const b of els.patterns.querySelectorAll('button'))
    b.setAttribute('aria-pressed', String(b.dataset.pattern === state.pattern));
  for (const [k, c] of Object.entries(controls)) {
    c.input.value = DEFAULT_SETTINGS[k];
    c.out.textContent = c.fmt(DEFAULT_SETTINGS[k]);
  }
  els.deflectionCap.checked = DEFAULT_SETTINGS.deflectionCap;
  requestPlan();
});

els.showPath.onchange = () => scene.setShowPath(els.showPath.checked);
els.orbit.onclick = () => scene.setView(false);
els.closeup.onclick = () => scene.setView(true);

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
