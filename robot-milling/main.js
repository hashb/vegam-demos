import { DOF } from '../bin-picking/kinematics.js';
import { bindTrack, createChart, cssVar, drawOverlays, sampleIndexAt } from '../shared/plots.js';
import { DEFAULT_SETTINGS, MAX_FEED, RANGES } from './cell.js';
import { SAMPLE_DT } from './planner-core.js';
import { createScene } from './scene.js';

const $ = (id) => document.getElementById(id);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });
const NAMES = { adaptive: 'Adaptive', fixedSafe: 'Conservative', fixedFast: 'Fast fixed' };
const TONES = { adaptive: 'primary', fixedSafe: 'muted', fixedFast: 'alt' };
const sec = (v) => `${v.toFixed(2)} s`;
const peak = (values) => values.reduce((m, v) => Math.max(m, v), 0);
const FORMATS = {
  tolerance: (v) => `${v.toFixed(3)} mm`,
  cuttingCoefficient: (v) => `${v} N·s/m`,
  stiffnessScale: (v) => `${v.toFixed(2)}×`,
};

let scene = null, plan = null, profile = 'adaptive';
let time = 0, hold = 0, playback = 8;
let playing = !matchMedia('(prefers-reduced-motion: reduce)').matches;
let id = 0, debounce, pending = false, requested, lastRender = -1;
let activeMove = null, activeFeedMm = null, activeErrMm = null;
const settings = { ...DEFAULT_SETTINGS };

for (const [key, [lo, hi]] of Object.entries(RANGES)) {
  const input = $(key), label = $(`${key}-value`);
  input.min = lo;
  input.max = hi;
  input.value = DEFAULT_SETTINGS[key];
  label.value = FORMATS[key](DEFAULT_SETTINGS[key]);
  input.addEventListener('input', () => {
    settings[key] = Number(input.value);
    label.value = FORMATS[key](settings[key]);
    clearTimeout(debounce);
    debounce = setTimeout(requestPlan, 170);
  });
}

function setPlaying(value) {
  playing = value;
  const btn = $('pause');
  btn.title = value ? 'Pause (space)' : 'Play (space)';
  btn.setAttribute('aria-label', value ? 'Pause' : 'Play');
  btn.querySelector('use').setAttribute('href', value ? '#i-pause' : '#i-play');
}

function seek(t) {
  if (!plan) return;
  time = Math.max(0, Math.min(t, plan[profile].duration));
  hold = 0;
  setPlaying(false);
  lastRender = -1;
}

const feedChart = createChart($('plot-feed'), {
  height: 152,
  ySize: 42,
  yFormat: (v) => String(Math.round(v)),
  yRange: () => [0, Math.ceil((MAX_FEED * 1000 * 1.1) / 20) * 20],
  series: [
    { label: 'Cutting feed', stroke: '--series', width: 1.75 },
  ],
  decorate: (u, colors) => {
    if (!activeMove || !plan) return;
    const bandColor = cssVar('--series-vegam') + '12';
    drawOverlays(u, {
      bands: activeMove.passes.map(([from, to]) => ({ from, to, color: bandColor })),
      limit: { value: plan.safeFeed * 1000, color: cssVar('--return'), dash: [5, 4], width: 1.2 },
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    if (!activeMove || !activeFeedMm) return '';
    const i = sampleIndexAt(activeMove.t, t);
    const p = activeMove.passes.findIndex(([a, b]) => t >= a && t <= b);
    return `<b>${t.toFixed(1)} s</b> · ` + (p >= 0 ? `Pass ${p + 1}: <b>${activeFeedMm[i].toFixed(1)} mm/s</b>` : 'Air retract');
  },
});

const errorChart = createChart($('plot-error'), {
  height: 152,
  ySize: 44,
  yFormat: (v) => v.toFixed(v === 0 ? 0 : 2),
  yRange: (_, lo, hi) => {
    if (!plan) return [0, 0.3];
    const top = Math.max(plan.settings.tolerance * 1.35, peak(plan.fixedFast.error) * 1000 * 1.08);
    return [0, Math.ceil(top / 0.05) * 0.05];
  },
  series: [
    { label: 'Tool deflection', stroke: '--series', width: 1.75 },
  ],
  decorate: (u, colors) => {
    if (!activeMove || !plan) return;
    const bandColor = cssVar('--series-vegam') + '12';
    drawOverlays(u, {
      bands: activeMove.passes.map(([from, to]) => ({ from, to, color: bandColor })),
      limit: { value: plan.settings.tolerance, color: colors.error, dash: [5, 4], width: 1.3 },
      overShade: true,
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    if (!activeMove || !activeErrMm || !plan) return '';
    const i = sampleIndexAt(activeMove.t, t);
    const pctTol = Math.round((100 * activeErrMm[i]) / plan.settings.tolerance);
    return `<b>${t.toFixed(1)} s</b> · <b>${activeErrMm[i].toFixed(3)} mm</b> (${pctTol}% of tol.)`;
  },
});

function updateLayers() {
  const map = $('map').checked;
  const showFeed = $('show-feed').checked;
  const showComp = $('compliance').checked;
  if (plan) scene?.showLayers(showFeed && !map, map, showComp);
  const bar = $('key-bar');
  bar.classList.toggle('err', map);
  bar.classList.toggle('feed', !map);
  if (map) {
    $('key-lo').textContent = '0 mm';
    $('key-hi').textContent = `>${(plan?.settings.tolerance ?? DEFAULT_SETTINGS.tolerance).toFixed(3)} mm`;
    $('key-caption').textContent = 'predicted deflection';
  } else {
    $('key-lo').textContent = '0';
    $('key-hi').textContent = `${Math.round(MAX_FEED * 1000)} mm/s`;
    $('key-caption').textContent = 'cutting feed';
  }
}
$('map').addEventListener('change', updateLayers);
$('show-feed').addEventListener('change', updateLayers);
$('compliance').addEventListener('change', updateLayers);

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

function meanCutFeed(move) {
  let sum = 0, count = 0;
  for (let i = 0; i < move.t.length; ++i) {
    if (move.contact[i] > 0.99) { sum += move.speed[i] * 1000; ++count; }
  }
  return count ? sum / count : 0;
}

function updateTrackDecorations(move) {
  const track = $('track');
  for (const el of track.querySelectorAll('.band')) el.remove();
  for (const [i, [a, b]] of move.passes.entries()) {
    const el = document.createElement('div');
    el.className = 'band';
    el.style.left = `${(100 * a) / move.duration}%`;
    el.style.width = `${(100 * (b - a)) / move.duration}%`;
    el.style.background = 'color-mix(in srgb, var(--series) 26%, transparent)';
    el.title = `Pass ${i + 1}`;
    track.prepend(el);
  }
}

function updateComparison() {
  if (!plan) return;
  const tol = plan.settings.tolerance;
  for (const key of Object.keys(NAMES)) {
    const m = plan[key];
    const active = key === profile;
    const errMm = peak(m.error) * 1000;
    const over = errMm > tol * 1.002;
    const setCell = (id, text, cls = '') => {
      const el = $(id);
      el.textContent = text;
      el.className = (active ? 'active ' : '') + cls;
    };
    setCell(`t-${key}`, sec(m.duration));
    setCell(`e-${key}`, `${errMm.toFixed(3)} mm`, over ? 'over' : '');
    setCell(`f-${key}`, `${meanCutFeed(m).toFixed(0)} mm/s`);
    setCell(`q-${key}`, `${Math.round(m.maxTorqueRatio * 100)}%`);
  }
  $('safe-feed-label').textContent = `Safe fixed (${(plan.safeFeed * 1000).toFixed(0)} mm/s)`;
  const gain = plan.fixedSafe.duration - plan.adaptive.duration;
  const pctFaster = Math.round((100 * gain) / plan.fixedSafe.duration);
  if (profile === 'adaptive') {
    $('insight').innerHTML = gain > 0.1
      ? `<b>Adaptive</b> saves <b>${sec(gain)}</b> (${pctFaster}% faster) over conservative fixed feed while keeping deflection ≤ <b>${tol.toFixed(3)} mm</b> on every pass.`
      : 'At this tolerance the arm can mill all six passes at maximum feed without exceeding deflection limits.';
  } else if (profile === 'fixedSafe') {
    $('insight').innerHTML = `<b>Conservative</b> fixes feed at <b>${(plan.safeFeed * 1000).toFixed(0)} mm/s</b> for the outstretched Pass 6 reach, leaving stiffness unused on Passes 1–5.`;
  } else {
    const err = peak(plan.fixedFast.error) * 1000;
    $('insight').innerHTML = `<b>Fast fixed</b> cuts at <b>${Math.round(MAX_FEED * 1000)} mm/s</b> everywhere, deflecting to <b class="over">${err.toFixed(3)} mm</b> (${(err / tol).toFixed(1)}× the ${tol.toFixed(3)} mm tolerance).`;
  }
}

function selectProfile(next) {
  if (plan && profile !== next) {
    const old = plan[profile];
    time = timeAtS(plan[next], old.s[Math.min(old.s.length - 1, Math.round(time / SAMPLE_DT))]);
  }
  profile = next;
  document.body.dataset.tone = TONES[profile];
  for (const btn of document.querySelectorAll('#modes button')) {
    btn.setAttribute('aria-pressed', String(btn.dataset.mode === next));
  }
  $('active-mode').textContent = NAMES[profile];
  if (plan) {
    activeMove = plan[profile];
    $('duration').textContent = activeMove.duration.toFixed(2);
    scene?.setProfile(activeMove, plan.settings.tolerance / 1000);
    updateTrackDecorations(activeMove);
    updateComparison();
    // Subsample slightly for super snappy uPlot rendering (~1000 points)
    const step = Math.max(1, Math.floor(activeMove.t.length / 950));
    const xs = [], fs = [], es = [];
    activeFeedMm = activeMove.speed.map((v, i) => (activeMove.contact[i] > 0.99 ? v * 1000 : 0));
    activeErrMm = activeMove.error.map((v) => v * 1000);
    for (let i = 0; i < activeMove.t.length; i += step) {
      xs.push(activeMove.t[i]);
      fs.push(activeFeedMm[i]);
      es.push(activeErrMm[i]);
    }
    if ((activeMove.t.length - 1) % step !== 0) {
      const k = activeMove.t.length - 1;
      xs.push(activeMove.t[k]);
      fs.push(activeFeedMm[k]);
      es.push(activeErrMm[k]);
    }
    feedChart.setData([xs, fs], activeMove.duration);
    errorChart.setData([xs, es], activeMove.duration);
  }
  updateLayers();
  lastRender = -1;
}

for (const btn of document.querySelectorAll('#modes button')) {
  btn.addEventListener('click', () => selectProfile(btn.dataset.mode));
}

function requestPlan() {
  if (pending) return;
  pending = true;
  requested = { ...settings };
  $('note').textContent = plan ? 'Replanning milling passes…' : '';
  if (!plan) $('status').textContent = 'Planning the milling passes…';
  worker.postMessage({ id: ++id, settings: requested });
}

$('settings').addEventListener('submit', (e) => e.preventDefault());
$('settings').addEventListener('reset', () => {
  queueMicrotask(() => {
    for (const [key, val] of Object.entries(DEFAULT_SETTINGS)) {
      settings[key] = val;
      $(key).value = val;
      $(`${key}-value`).value = FORMATS[key](val);
    }
    $('map').checked = false;
    updateLayers();
    requestPlan();
  });
});

worker.onmessage = ({ data }) => {
  if (data.id !== id) return;
  pending = false;
  if (Object.keys(settings).some((key) => settings[key] !== requested[key])) { requestPlan(); return; }
  if (data.error) { $('insight').textContent = data.error; return; }
  const first = !plan;
  plan = data.plan;
  $('pause').disabled = $('restart').disabled = false;
  $('note').textContent = '';
  if (first) {
    // Open just entering pass 1 so the cutter, chip spray, and compliance ellipsoid are immediately active.
    time = plan[profile].passes[0][0] + 0.6;
    setPlaying(!matchMedia('(prefers-reduced-motion: reduce)').matches);
  } else {
    time = Math.min(time, plan[profile].duration);
  }
  selectProfile(profile);
};
worker.onerror = (event) => { $('insight').textContent = event.message || 'The planner worker could not start.'; };

function showFrame() {
  const move = plan[profile];
  const sample = Math.min(move.t.length - 1, Math.round(time / SAMPLE_DT));
  const pass = move.passes.findIndex(([a, b]) => time >= a && time <= b);
  const cutting = pass >= 0;
  const feedNow = cutting ? move.speed[sample] * 1000 : move.speed[sample] * 1000;
  const errNow = move.error[sample] * 1000;
  $('status').textContent = cutting
    ? `Pass ${pass + 1} of ${move.passes.length} · ${feedNow.toFixed(0)} mm/s · ${errNow.toFixed(3)} mm`
    : time >= move.duration ? 'All 6 passes complete' : `Air move · ${feedNow.toFixed(0)} mm/s`;
  const lamp = $('lamp');
  lamp.classList.toggle('active', cutting);
  lamp.classList.toggle('warn', cutting && errNow > plan.settings.tolerance * 1.005);

  $('time').textContent = time.toFixed(2);
  $('elapsed').style.width = `${(100 * time) / move.duration}%`;
  scene?.setFrame(
    move.q.subarray(sample * DOF, (sample + 1) * DOF),
    move.xyz.subarray(3 * sample, 3 * sample + 3),
    move.compliance.subarray(9 * sample, 9 * sample + 9),
    time,
    cutting,
  );
  feedChart.setTime(time);
  errorChart.setTime(time);
  lastRender = time;
}

bindTrack($('track'), () => plan?.[profile]?.duration || 0, seek);
$('pause').addEventListener('click', () => {
  if (!plan) return;
  if (time >= plan[profile].duration) time = 0;
  setPlaying(!playing);
});
$('playback').addEventListener('change', (e) => { playback = Number(e.target.value); });
$('restart').addEventListener('click', () => { time = 0; hold = 0; setPlaying(true); lastRender = -1; });
$('orbit').addEventListener('click', () => scene?.setView(false));
$('overhead').addEventListener('click', () => scene?.setView(true));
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
  if (playing && plan) {
    const end = plan[profile].duration;
    if (time >= end) {
      hold += dt;
      if (hold > 1.4) { time = 0; hold = 0; }
    } else {
      time = Math.min(end, time + dt * playback);
    }
  }
  if (plan && time !== lastRender) showFrame();
  scene?.render();
  requestAnimationFrame(frame);
}

createScene($('scene')).then((view) => {
  scene = view;
  if (plan) selectProfile(profile);
}).catch((error) => {
  const message = document.createElement('p');
  message.className = 'scene-error';
  message.textContent = `3D cell unavailable. ${error.message}`;
  $('viewport').append(message);
});

requestPlan();
requestAnimationFrame(frame);
