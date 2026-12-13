import { bindTrack, createChart, cssVar, drawOverlays, sampleIndexAt } from '../shared/plots.js';
import { DEFAULT_SETTINGS, JERK_LIMIT, RANGES, SAMPLE_DT } from './cell.js';
import { COLORS, paintPixels } from './coating.js';
import { createScene } from './scene.js';

const $ = (id) => document.getElementById(id);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });
const NAMES = { controlled: 'Tool speed', joint: 'Joints only' };
document.querySelector('.scale').style.setProperty('--scale', 'linear-gradient(90deg, ' + COLORS.join(', ') + ')');
const sec = (v) => `${v.toFixed(2)} s`;
const peak = (values) => values.reduce((m, v) => Math.max(m, v), 0);
const FORMATS = {
  spacing: (v) => `${v} mm`,
  speed: (v) => `${v} mm/s`,
  tolerance: (v) => `${v} mm`,
};

let scene = null, plan = null, profile = 'controlled';
let time = 0, hold = 0, playback = 2;
let playing = !matchMedia('(prefers-reduced-motion: reduce)').matches;
let id = 0, debounce, pending = false, requested, lastRender = -1;
let activeMove = null;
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
  yRange: (_, lo, hi) => {
    const top = Math.max(hi, (plan?.settings.speed ?? DEFAULT_SETTINGS.speed) * 1.35);
    return [0, Math.ceil(top / 100) * 100];
  },
  series: [
    { label: 'Turnaround', stroke: () => cssVar('--muted') + '78', width: 1.15 },
    { label: 'Spray on', stroke: '--series', width: 1.9 },
  ],
  decorate: (u, colors) => {
    if (!activeMove || !plan) return;
    const bandColor = cssVar('--series-vegam') + '16';
    drawOverlays(u, {
      bands: activeMove.passes.map(([from, to]) => ({ from, to, color: bandColor })),
      limit: { value: plan.settings.speed, color: cssVar('--return'), dash: [5, 4], width: 1.3 },
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    if (!activeMove) return '';
    const i = sampleIndexAt(activeMove.t, t);
    const p = activeMove.passes.findIndex(([a, b]) => t >= a && t <= b);
    const spd = Math.round(activeMove.feed[i] * 1000);
    return `<b>${t.toFixed(2)} s</b> · <b>${spd} mm/s</b>` + (p >= 0 ? ` (Pass ${p + 1})` : ' (turnaround)');
  },
});

const jerkChart = createChart($('plot-jerk'), {
  height: 152,
  ySize: 40,
  yFormat: (v) => String(Math.round(v)),
  yRange: (_, lo, hi) => {
    if (!plan) return [0, 80];
    const top = Math.max(JERK_LIMIT * 1.35, peak(plan.joint.jerk) * 1.08, hi * 1.05);
    return [0, Math.ceil(top / 20) * 20];
  },
  series: [
    { label: 'Nozzle jerk', stroke: '--series', width: 1.65 },
  ],
  decorate: (u, colors) => {
    if (!activeMove) return;
    const bandColor = cssVar('--series-vegam') + '12';
    drawOverlays(u, {
      bands: activeMove.passes.map(([from, to]) => ({ from, to, color: bandColor })),
      limit: { value: JERK_LIMIT, color: colors.error, dash: [5, 4], width: 1.3 },
      overShade: true,
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    if (!activeMove) return '';
    const i = sampleIndexAt(activeMove.t, t);
    return `<b>${t.toFixed(2)} s</b> · <b>${activeMove.jerk[i].toFixed(1)} m/s³</b>`;
  },
});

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

function updateTrackDecorations(move) {
  const track = $('track');
  for (const el of track.querySelectorAll('.band')) el.remove();
  for (const [i, [a, b]] of move.passes.entries()) {
    const el = document.createElement('div');
    el.className = 'band';
    el.style.left = `${(100 * a) / move.duration}%`;
    el.style.width = `${(100 * (b - a)) / move.duration}%`;
    el.style.background = 'color-mix(in srgb, var(--series) 28%, transparent)';
    el.title = `Pass ${i + 1}`;
    track.prepend(el);
  }
}

function updateComparison() {
  if (!plan) return;
  for (const key of ['controlled', 'joint']) {
    const m = plan[key], active = key === profile;
    const maxJ = peak(m.jerk);
    const setCell = (id, text, cls = '') => {
      const el = $(id);
      el.textContent = text;
      el.className = (active ? 'active ' : '') + cls;
    };
    setCell(`c-dur-${key}`, sec(m.duration));
    setCell(`c-var-${key}`, `${m.variation.toFixed(1)}%`);
    setCell(`c-band-${key}`, `${m.inBand.toFixed(1)}%`, key === 'controlled' ? 'ok' : '');
    setCell(`c-jerk-${key}`, `${maxJ.toFixed(0)} m/s³`, maxJ > JERK_LIMIT * 1.05 ? 'over' : '');
  }
  const c = plan.controlled, j = plan.joint;
  if (profile === 'controlled') {
    $('insight').innerHTML = `<b>Tool speed</b> holds <b>${plan.settings.speed} mm/s</b> across every spray pass, placing <b>${Math.round(c.inBand)}%</b> of the door within 54–66 µm (vs <b>${Math.round(j.inBand)}%</b> under joint limits) and capping turn jerk at <b>${JERK_LIMIT} m/s³</b>.`;
  } else {
    $('insight').innerHTML = `<b>Joints only</b> varies linear gun speed across the door, dropping target coverage to <b>${Math.round(j.inBand)}%</b> (CV <b>${j.variation.toFixed(1)}%</b>) and spiking turnaround jerk to <b class="over">${peak(j.jerk).toFixed(0)} m/s³</b>.`;
  }
}

function selectProfile(next) {
  if (plan && profile !== next) {
    const old = plan[profile];
    time = timeAtS(plan[next], old.s[Math.min(old.s.length - 1, Math.round(time / SAMPLE_DT))]);
  }
  profile = next;
  document.body.dataset.tone = profile === 'controlled' ? 'primary' : 'alt';
  for (const btn of document.querySelectorAll('#modes button')) {
    btn.setAttribute('aria-pressed', String(btn.dataset.mode === next));
  }
  $('active-mode').textContent = NAMES[profile];
  scene?.applyTheme();
  if (plan) {
    activeMove = plan[profile];
    $('duration').textContent = activeMove.duration.toFixed(2);
    scene?.setProfile(activeMove);
    updateTrackDecorations(activeMove);
    updateComparison();

    const ctx = $('film').getContext('2d');
    const img = ctx.createImageData(ctx.canvas.width, ctx.canvas.height);
    paintPixels(activeMove.film, img.data, true);
    ctx.putImageData(img, 0, 0);
    $('mean').textContent = `Mean ${activeMove.mean.toFixed(1)} µm · target 60 ±6 µm`;

    // Split feed cleanly into Spray-on vs Turnaround (meeting at valve transitions)
    const step = Math.max(1, Math.floor(activeMove.t.length / 950));
    const xs = [], feedOff = [], feedOn = [], jerks = [];
    let prevOn = false;
    for (let i = 0; i < activeMove.t.length; i += step) {
      const t = activeMove.t[i];
      const on = activeMove.passes.some(([a, b]) => t >= a && t <= b);
      const edge = i > 0 && on !== prevOn;
      const spd = activeMove.feed[i] * 1000;
      xs.push(t);
      feedOn.push(on || edge ? spd : null);
      feedOff.push(!on || edge ? spd : null);
      jerks.push(activeMove.jerk[i]);
      prevOn = on;
    }
    feedChart.setData([xs, feedOff, feedOn], activeMove.duration);
    jerkChart.setData([xs, jerks], activeMove.duration);
  }
  lastRender = -1;
}

for (const btn of document.querySelectorAll('#modes button')) {
  btn.addEventListener('click', () => selectProfile(btn.dataset.mode));
}

function requestPlan() {
  if (pending) return;
  pending = true;
  requested = { ...settings };
  $('note').textContent = plan ? 'Replanning spray raster…' : '180 mm standoff';
  if (!plan) $('status').textContent = 'Planning spray passes…';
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
  if (first) {
    // Open during pass 2 so paint coverage and mist plume are already visible and animating.
    const [on] = plan[profile].passes[Math.min(1, plan[profile].passes.length - 1)];
    time = on;
    setPlaying(!matchMedia('(prefers-reduced-motion: reduce)').matches);
  } else {
    time = 0;
  }
  selectProfile(profile);
};
worker.onerror = (event) => { $('insight').textContent = event.message || 'The planner worker could not start.'; };

function showFrame() {
  const move = plan[profile];
  const sample = Math.min(move.t.length - 1, Math.round(time / SAMPLE_DT));
  const pass = move.passes.findIndex(([a, b]) => time >= a && time <= b);
  const spraying = pass >= 0;
  const spd = Math.round(move.feed[sample] * 1000);
  $('status').textContent = spraying
    ? `Spraying pass ${pass + 1} of ${move.passes.length} · ${spd} mm/s`
    : time >= move.duration ? 'Door coat complete' : `Turnaround (valve off) · ${spd} mm/s`;
  $('note').textContent = `180 mm standoff · nozzle jerk ${move.jerk[sample].toFixed(1)} m/s³`;
  const lamp = $('lamp');
  lamp.classList.toggle('active', spraying);
  lamp.classList.toggle('warn', move.jerk[sample] > JERK_LIMIT * 1.05);

  $('time').textContent = time.toFixed(2);
  $('elapsed').style.width = `${(100 * time) / move.duration}%`;
  scene?.setFrame(move, sample, spraying, $('map').checked);
  feedChart.setTime(time);
  jerkChart.setTime(time);
  lastRender = time;
}

$('map').addEventListener('change', () => { lastRender = -1; });
$('show-path').addEventListener('change', (e) => scene?.showPath(e.target.checked));
bindTrack($('track'), () => plan?.[profile]?.duration || 0, seek);
$('pause').addEventListener('click', () => {
  if (!plan) return;
  if (time >= plan[profile].duration) time = 0;
  setPlaying(!playing);
});
$('playback').addEventListener('change', (e) => { playback = Number(e.target.value); });
$('restart').addEventListener('click', () => { time = 0; hold = 0; setPlaying(true); lastRender = -1; });
$('orbit').addEventListener('click', () => scene?.setView(false));
$('closeup').addEventListener('click', () => scene?.setView(true));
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
