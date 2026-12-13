import { bindTrack, createChart, cssVar, drawOverlays } from '../shared/plots.js';
import { DEFAULT_SETTINGS, RANGES } from './cell.js';
import { createScene } from './scene.js';
import { imageToStrokes } from './strokes.js';

const MODES = {
  blended: { label: 'Blended', tone: 'primary', colorVar: '--series-vegam' },
  restToRest: { label: 'Rest-to-rest', tone: 'muted', colorVar: '--fixed' },
  jointsOnly: { label: 'Joints only', tone: 'alt', colorVar: '--series-toppra' },
};

const $ = (id) => document.getElementById(id);
const els = {
  scene: $('scene'),
  lamp: $('lamp'),
  activeMode: $('active-mode'),
  status: $('status'),
  note: $('note'),
  sceneKey: $('scene-key'),
  pause: $('pause'),
  playback: $('playback'),
  track: $('track'),
  elapsed: $('elapsed'),
  time: $('time'),
  duration: $('duration'),
  restart: $('restart'),
  insight: $('insight'),
  modes: $('modes'),
  presets: $('presets'),
  settings: $('settings'),
  showPath: $('show-path'),
  heatmap: $('heatmap'),
  orbit: $('orbit'),
  boardView: $('board-view'),
  explain: $('explain'),
  method: $('method'),
  pad: $('sketch-pad'),
  padHint: $('pad-hint'),
  padClear: $('pad-clear'),
  padPlan: $('pad-plan'),
  imgUpload: $('img-upload'),
};

const controls = {
  drawSpeed: { input: $('drawSpeed'), out: $('drawSpeed-value'), fmt: (v) => `${Math.round(v)} mm/s` },
  toolJerk: { input: $('toolJerk'), out: $('toolJerk-value'), fmt: (v) => `${Math.round(v)} m/s³` },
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
  mode: 'blended',
  preset: DEFAULT_SETTINGS.preset,
  customStrokes: null,
  customLabel: null,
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

// ---------------------------------------------------------------------------
// Interactive sketch pad + image upload

const padCtx = els.pad.getContext('2d');
let userStrokes = [];
let activeStroke = null;

function renderPad(strokes, isUserSketch = false) {
  const W = els.pad.width, H = els.pad.height;
  padCtx.fillStyle = '#faf8f3';
  padCtx.fillRect(0, 0, W, H);
  padCtx.strokeStyle = 'rgba(130, 142, 158, 0.25)';
  padCtx.lineWidth = 1.5;
  padCtx.strokeRect(14, 14, W - 28, H - 28);
  if (!strokes || !strokes.length) return;
  padCtx.save();
  padCtx.lineCap = 'round';
  padCtx.lineJoin = 'round';
  padCtx.strokeStyle = isUserSketch ? '#1f5fbf' : '#26303d';
  padCtx.lineWidth = isUserSketch ? 3.2 : 2.2;
  for (const st of strokes) {
    if (st.length < 2) continue;
    padCtx.beginPath();
    for (let i = 0; i < st.length; ++i) {
      const x = (0.5 + st[i][0] * 0.5) * W;
      const y = (0.5 - st[i][1] * 0.5) * H;
      if (i === 0) padCtx.moveTo(x, y);
      else padCtx.lineTo(x, y);
    }
    padCtx.stroke();
  }
  padCtx.restore();
}

function padPoint(e) {
  const r = els.pad.getBoundingClientRect();
  const u = ((e.clientX - r.left) / r.width) * 2 - 1;
  const v = 1 - ((e.clientY - r.top) / r.height) * 2;
  return [Math.max(-0.92, Math.min(0.92, u)), Math.max(-0.92, Math.min(0.92, v))];
}

els.pad.addEventListener('pointerdown', (e) => {
  els.pad.setPointerCapture(e.pointerId);
  if (!userStrokes.length && state.customStrokes !== userStrokes) {
    // Starting a fresh hand sketch
    userStrokes = [];
  }
  activeStroke = [padPoint(e)];
  userStrokes.push(activeStroke);
  els.padHint.textContent = `${userStrokes.length} stroke${userStrokes.length > 1 ? 's' : ''} — click Draw sketch`;
  els.padPlan.disabled = false;
  renderPad(userStrokes, true);
});
els.pad.addEventListener('pointermove', (e) => {
  if (!activeStroke) return;
  const p = padPoint(e);
  const last = activeStroke.at(-1);
  if (Math.hypot(p[0] - last[0], p[1] - last[1]) > 0.022) {
    activeStroke.push(p);
    renderPad(userStrokes, true);
  }
});
const endStroke = () => {
  if (!activeStroke) return;
  if (activeStroke.length < 2) userStrokes.pop();
  activeStroke = null;
  els.padPlan.disabled = userStrokes.length === 0;
  renderPad(userStrokes, true);
};
els.pad.addEventListener('pointerup', endStroke);
els.pad.addEventListener('pointercancel', endStroke);

els.padClear.onclick = () => {
  userStrokes = [];
  activeStroke = null;
  els.padPlan.disabled = true;
  els.padHint.textContent = 'Sketch here, then click Draw sketch';
  renderPad([], true);
};

els.padPlan.onclick = () => {
  if (!userStrokes.length) return;
  state.customStrokes = userStrokes.map((s) => s.map((p) => [...p]));
  state.customLabel = 'Custom sketch';
  for (const b of els.presets.querySelectorAll('button')) b.setAttribute('aria-pressed', 'false');
  requestPlan();
};

els.imgUpload.onchange = async () => {
  const file = els.imgUpload.files?.[0];
  if (!file) return;
  try {
    const bmp = await createImageBitmap(file);
    const size = 180;
    const off = document.createElement('canvas');
    off.width = size; off.height = size;
    const octx = off.getContext('2d');
    octx.fillStyle = '#ffffff';
    octx.fillRect(0, 0, size, size);
    const scale = Math.min(size / bmp.width, size / bmp.height) * 0.92;
    const dw = bmp.width * scale, dh = bmp.height * scale;
    octx.drawImage(bmp, (size - dw) / 2, (size - dh) / 2, dw, dh);
    const imgData = octx.getImageData(0, 0, size, size);
    const extracted = imageToStrokes(imgData.data, size, size, { maxStrokes: 60 });
    if (!extracted.length) {
      els.status.textContent = 'No edges found in image';
      return;
    }
    userStrokes = [];
    els.padPlan.disabled = true;
    state.customStrokes = extracted;
    state.customLabel = file.name.replace(/\.[^.]+$/, '');
    for (const b of els.presets.querySelectorAll('button')) b.setAttribute('aria-pressed', 'false');
    els.padHint.textContent = `${extracted.length} edge strokes from photo`;
    renderPad(extracted, false);
    requestPlan();
  } catch (err) {
    els.status.textContent = 'Could not read image';
    els.note.textContent = err.message;
  } finally {
    els.imgUpload.value = '';
  }
};

// ---------------------------------------------------------------------------
// Charts (uPlot)

function seek(t) {
  const prof = currentProfile();
  if (!prof) return;
  state.time = Math.max(0, Math.min(prof.duration, t));
  syncFrame();
}

const speedChart = createChart($('plot-speed'), {
  height: 152,
  series: [{ label: 'Pen speed', stroke: '--series' }],
  yRange: (_, lo, hi) => [0, Math.max(300, Math.ceil((hi * 1.12) / 50) * 50)],
  yFormat: (v) => `${Math.round(v)}`,
  decorate: (u, colors) => {
    const prof = currentProfile();
    if (!prof || !state.plan) return;
    const bandColor = cssVar('--series') + '18';
    drawOverlays(u, {
      bands: prof.windows.map(([from, to]) => ({ from, to, color: bandColor })),
      limit: { value: state.plan.settings.drawSpeed, color: cssVar('--sharp') },
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    const prof = currentProfile();
    if (!prof) return null;
    const i = sampleIndexAt(prof, t);
    const stateTxt = prof.penDown[i] ? 'pen down' : 'pen up';
    return `<b>${t.toFixed(2)} s</b> · ${(prof.speed[i] * 1000).toFixed(0)} mm/s (${stateTxt})`;
  },
});

const jerkChart = createChart($('plot-jerk'), {
  height: 152,
  series: [{ label: 'Tool jerk', stroke: '--series' }],
  yRange: (_, lo, hi) => {
    const cap = state.plan ? state.plan.settings.toolJerk : 55;
    return [0, Math.max(cap * 1.25, hi * 1.1)];
  },
  yFormat: (v) => `${Math.round(v)}`,
  decorate: (u, colors) => {
    const prof = currentProfile();
    if (!prof || !state.plan) return;
    const bandColor = cssVar('--series') + '14';
    drawOverlays(u, {
      bands: prof.windows.map(([from, to]) => ({ from, to, color: bandColor })),
      limit: { value: state.plan.settings.toolJerk, color: cssVar('--error') },
      overShade: true,
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    const prof = currentProfile();
    if (!prof) return null;
    const i = sampleIndexAt(prof, t);
    return `<b>${t.toFixed(2)} s</b> · ${prof.jerk[i].toFixed(1)} m/s³`;
  },
});

bindTrack(els.track, () => currentProfile()?.duration || 0, seek);

// ---------------------------------------------------------------------------
// Scene & Worker

const scene = await createScene(els.scene);
const worker = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });

function readSettings() {
  return {
    preset: state.preset,
    strokes: state.customStrokes || undefined,
    drawSpeed: Number(controls.drawSpeed.input.value),
    toolJerk: Number(controls.toolJerk.input.value),
    blend: Number(controls.blend.input.value),
  };
}

function requestPlan() {
  const id = ++state.requestId;
  state.planning = true;
  els.status.textContent = 'Planning strokes…';
  els.note.textContent = 'Solving blended, rest-to-rest and joint-only trajectories in WebAssembly';
  els.pause.disabled = els.restart.disabled = true;
  worker.postMessage({ type: 'plan', id, settings: readSettings() });
}

function updateComparison() {
  const p = state.plan;
  if (!p) return;
  const rows = [
    ['t', (m) => `${m.duration.toFixed(1)} s`],
    ['u', (m) => `${Math.round(m.uniformity * 100)}%`],
    ['j', (m) => `${m.peakPenJerk.toFixed(0)} m/s³`],
    ['s', (m) => m.solveMs >= 1000 ? `${(m.solveMs / 1000).toFixed(2)} s` : `${Math.round(m.solveMs)} ms`],
  ];
  for (const mode of ['blended', 'restToRest', 'jointsOnly']) {
    const prof = p[mode];
    for (const [prefix, fmt] of rows) {
      const td = $(`${prefix}-${mode}`);
      td.textContent = fmt(prof);
      td.classList.toggle('active', mode === state.mode);
      if (prefix === 'u') {
        td.classList.toggle('over', prof.uniformity < 0.5);
        td.classList.toggle('ok', prof.uniformity >= 0.68);
      }
      if (prefix === 'j') {
        td.classList.toggle('over', prof.peakPenJerk > p.settings.toolJerk * 1.15);
      }
    }
  }
  const saved = (1 - p.blended.duration / p.restToRest.duration) * 100;
  const bMs = p.blended.solveMs >= 1000 ? `${(p.blended.solveMs / 1000).toFixed(2)} s` : `${Math.round(p.blended.solveMs)} ms`;
  if (state.mode === 'blended') {
    els.insight.innerHTML =
      `<b class="ok">${saved.toFixed(0)}% faster</b> than rest-to-rest (${p.blended.duration.toFixed(1)} s vs ${p.restToRest.duration.toFixed(1)} s) ` +
      `with <b>${p.strokeCount} strokes</b> planned in one call (${bMs}) and <b>${Math.round(p.blended.uniformity * 100)}%</b> steady ink.`;
  } else if (state.mode === 'restToRest') {
    els.insight.innerHTML =
      `Stopping to lift and lower at every stroke adds <b>+${(p.restToRest.duration - p.blended.duration).toFixed(1)} s</b> ` +
      `and pools heavy ink dots where speed drops to zero at stroke ends.`;
  } else {
    els.insight.innerHTML =
      `Without a pen-speed cap on paper, speed swings freely and only <b class="over">${Math.round(p.jointsOnly.uniformity * 100)}%</b> ` +
      `of ink stays on weight — leaving thin dry streaks across long strokes.`;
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

  const colorHex = cssVar(meta.colorVar);
  scene.loadProfile(prof, state.plan.settings.drawSpeed, colorHex);
  els.duration.textContent = prof.duration.toFixed(2);

  // Downsample gently for snappy uPlot rendering if > 2000 samples.
  const stride = Math.max(1, Math.floor(prof.t.length / 1800));
  const xs = [], vs = [], js = [];
  for (let i = 0; i < prof.t.length; i += stride) {
    xs.push(prof.t[i]);
    vs.push(prof.speed[i] * 1000);
    js.push(prof.jerk[i]);
  }
  speedChart.setData([xs, vs], prof.duration);
  jerkChart.setData([xs, js], prof.duration);

  if (resetTime) state.time = 0;
  else state.time = Math.min(state.time, prof.duration);
  updateComparison();
  syncFrame();
}

function syncFrame() {
  const prof = currentProfile();
  if (!prof) return;
  const i = sampleIndexAt(prof, state.time);
  const q = prof.q.subarray(i * 6, (i + 1) * 6);
  scene.setFrame(q, i);

  const down = prof.penDown[i] === 1;
  els.lamp.className = 'dot' + (down ? ' active' : '');
  const spMm = Math.round(prof.speed[i] * 1000);
  els.status.textContent = down ? `Drawing · ${spMm} mm/s` : `Pen-up arch · ${spMm} mm/s`;
  const artName = state.customLabel || ({ portrait: 'Studio portrait', cat: 'Origami cat', mandala: 'Geometric rose' }[state.preset] || 'Artwork');
  els.note.textContent = `${artName} · ${state.plan.strokeCount} strokes · ${state.plan.waypointCount} waypoints`;

  els.time.textContent = state.time.toFixed(2);
  els.elapsed.style.width = `${prof.duration > 0 ? (state.time / prof.duration) * 100 : 0}%`;
  speedChart.setTime(state.time);
  jerkChart.setTime(state.time);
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
  if (!state.customStrokes) {
    renderPad(state.plan.strokes, false);
    els.padHint.textContent = `${state.plan.strokeCount} strokes — or draw directly on the pad`;
  }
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

els.presets.addEventListener('click', (e) => {
  const btn = e.target.closest('button[data-preset]');
  if (!btn) return;
  state.preset = btn.dataset.preset;
  state.customStrokes = null;
  state.customLabel = null;
  userStrokes = [];
  els.padPlan.disabled = true;
  for (const b of els.presets.querySelectorAll('button'))
    b.setAttribute('aria-pressed', String(b === btn));
  requestPlan();
});

let debounce = null;
for (const [k, c] of Object.entries(controls)) {
  c.input.addEventListener('input', () => {
    c.out.textContent = c.fmt(Number(c.input.value));
    clearTimeout(debounce);
    debounce = setTimeout(requestPlan, 140);
  });
}

els.settings.addEventListener('reset', (e) => {
  e.preventDefault();
  for (const [k, c] of Object.entries(controls)) {
    c.input.value = DEFAULT_SETTINGS[k];
    c.out.textContent = c.fmt(DEFAULT_SETTINGS[k]);
  }
  els.heatmap.checked = false;
  scene.setHeatMap(false);
  requestPlan();
});

els.showPath.onchange = () => scene.setShowPath(els.showPath.checked);
els.heatmap.onchange = () => {
  scene.setHeatMap(els.heatmap.checked);
  els.sceneKey.hidden = false;
};
els.orbit.onclick = () => scene.setView(false);
els.boardView.onclick = () => scene.setView(true);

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

// Animation loop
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
