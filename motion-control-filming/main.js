import { bindTrack, createChart, cssVar, drawOverlays, sampleIndexAt } from '../shared/plots.js';
import { CAMERA_JERK_LIMIT, DEFAULT_CUE, EXPOSURE, PIXEL_LIMIT, SAMPLE_DT } from './cell.js';
import { createScene } from './scene.js';

const $ = (id) => document.getElementById(id);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });
const TONES = { timed: 'primary', fastest: 'muted', joint: 'alt' };
const BLUR_BUDGET = PIXEL_LIMIT * EXPOSURE;
const sec = (t) => `${t.toFixed(2)} s`;
const peak = (arr) => arr.reduce((a, b) => Math.max(a, b), 0);

const cueInput = $('cue');
cueInput.value = DEFAULT_CUE;
$('cue-value').value = sec(DEFAULT_CUE);

let scene = null, takes = null, mode = 'timed';
let time = 0, hold = 0, playback = 0.25;
let playing = !matchMedia('(prefers-reduced-motion: reduce)').matches;
let requestId = 0, debounce, displayed = -1;
let activeTake = null, activeBlurPx = null;

function setPlaying(value) {
  playing = value;
  const btn = $('pause');
  btn.title = value ? 'Pause (space)' : 'Play (space)';
  btn.setAttribute('aria-label', value ? 'Pause' : 'Play');
  btn.querySelector('use').setAttribute('href', value ? '#i-pause' : '#i-play');
}

function seek(value) {
  if (!activeTake) return;
  setPlaying(false);
  hold = 0;
  time = Math.max(0, Math.min(activeTake.duration, value));
  displayed = -1;
}

const blurChart = createChart($('plot-blur'), {
  height: 148,
  ySize: 40,
  yFormat: (v) => v.toFixed(v === 0 ? 0 : 1),
  yRange: (_, lo, hi) => {
    const top = Math.max(BLUR_BUDGET * 1.25, hi * 1.12);
    return [0, Math.ceil(top * 2) / 2];
  },
  series: [
    { label: 'Blur', stroke: '--series', width: 1.8 },
  ],
  decorate: (u, colors) => {
    if (!activeTake) return;
    drawOverlays(u, {
      bands: [{ from: Math.max(0, activeTake.release), to: activeTake.splash, color: cssVar('--series-vegam') + '1c' }],
      vlines: [{ at: activeTake.flash, color: cssVar('--series-toppra'), width: 1.7 }],
      limit: { value: BLUR_BUDGET, color: colors.error, dash: [5, 4], width: 1.3 },
      overShade: true,
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    if (!activeTake || !activeBlurPx) return '';
    const i = sampleIndexAt(activeTake.t, t);
    return `<b>${t.toFixed(3)} s</b> · <b>${activeBlurPx[i].toFixed(2)} px</b>`;
  },
});

const jerkChart = createChart($('plot-jerk'), {
  height: 148,
  ySize: 40,
  yFormat: (v) => String(Math.round(v)),
  yRange: (_, lo, hi) => {
    const top = Math.max(CAMERA_JERK_LIMIT * 1.25, hi * 1.12);
    const step = top > 40 ? 20 : 10;
    return [0, Math.ceil(top / step) * step];
  },
  series: [
    { label: 'Tool jerk', stroke: '--series', width: 1.75 },
  ],
  decorate: (u, colors) => {
    if (!activeTake) return;
    drawOverlays(u, {
      bands: [{ from: Math.max(0, activeTake.release), to: activeTake.splash, color: cssVar('--series-vegam') + '16' }],
      vlines: [{ at: activeTake.flash, color: cssVar('--series-toppra'), width: 1.7 }],
      limit: { value: CAMERA_JERK_LIMIT, color: colors.error, dash: [5, 4], width: 1.3 },
      overShade: true,
      colors,
    });
  },
  onSeek: seek,
  tipFormat: (t) => {
    if (!activeTake) return '';
    const i = sampleIndexAt(activeTake.t, t);
    return `<b>${t.toFixed(3)} s</b> · <b>${activeTake.jerk[i].toFixed(1)} m/s³</b>`;
  },
});

function updateTrackDecorations(take) {
  const track = $('track');
  for (const el of track.querySelectorAll('.band, .mark')) el.remove();
  const drop = document.createElement('div');
  drop.className = 'band';
  const rel = Math.max(0, take.release);
  drop.style.left = `${(100 * rel) / take.duration}%`;
  drop.style.width = `${(100 * (take.splash - rel)) / take.duration}%`;
  drop.style.background = 'color-mix(in srgb, var(--series-vegam) 38%, transparent)';
  drop.title = `Strawberry drop (${sec(rel)} → ${sec(take.splash)})`;
  track.prepend(drop);

  const flash = document.createElement('div');
  flash.className = 'mark';
  flash.style.left = `${(100 * take.flash) / take.duration}%`;
  flash.style.background = 'var(--series-toppra)';
  flash.title = `Hero pose & flash (${sec(take.flash)})`;
  track.append(flash);
}

function updateComparison() {
  if (!takes) return;
  for (const key of ['timed', 'fastest', 'joint']) {
    const t = takes[key], active = key === mode;
    const maxBlur = peak(t.motion) * EXPOSURE;
    const maxJerk = peak(t.jerk);
    const setCell = (id, text, cls = '') => {
      const el = $(id);
      el.textContent = text;
      el.className = (active ? 'active ' : '') + cls;
    };
    setCell(`m-splash-${key}`, sec(t.splash));
    setCell(`m-dur-${key}`, sec(t.duration));
    setCell(`m-blur-${key}`, `${maxBlur.toFixed(2)} px`, maxBlur > BLUR_BUDGET * 1.02 ? 'over' : '');
    setCell(`m-jerk-${key}`, `${maxJerk.toFixed(1)} m/s³`, maxJerk > CAMERA_JERK_LIMIT * 1.03 ? 'over' : '');
  }
  const t = takes[mode];
  $('minimum').textContent = sec(t.minimum);
  $('release').textContent = sec(t.release);
  $('flash').textContent = sec(t.flash);

  if (mode === 'timed') {
    $('insight').innerHTML = t.feasible
      ? `<b>Cue-timed</b> stretches the dolly arc so the hero pose and flash fire at exactly <b>${sec(t.splash)}</b> (release at <b>${sec(t.release)}</b>), keeping blur at <b>${(peak(t.motion) * EXPOSURE).toFixed(2)} px</b>.`
      : `Requested cue is earlier than the <b>${sec(t.minimum)}</b> physical limit; previewing the earliest feasible sharp take.`;
  } else if (mode === 'fastest') {
    $('insight').innerHTML = `<b>Fastest sharp</b> hits the hero pose at the <b>${sec(t.splash)}</b> minimum cue, riding right against the <b>1.72 px</b> image-space blur cap and <b>24 m/s³</b> camera jerk limit.`;
  } else {
    $('insight').innerHTML = `<b>Joints only</b> ignores camera blur and jerk constraints: the lens whips through the splash with <b class="over">${(peak(t.motion) * EXPOSURE).toFixed(2)} px</b> of smear and <b class="over">${peak(t.jerk).toFixed(0)} m/s³</b> peak jerk.`;
  }
}

function selectMode(nextMode, preservePhase = true) {
  const prev = activeTake;
  mode = nextMode;
  document.body.dataset.tone = TONES[mode];
  for (const btn of document.querySelectorAll('#modes button')) {
    btn.setAttribute('aria-pressed', String(btn.dataset.mode === mode));
  }
  scene?.applyTheme();
  if (!takes) return;
  activeTake = takes[mode];
  activeBlurPx = activeTake.motion.map((v) => v * EXPOSURE);
  $('duration').textContent = activeTake.duration.toFixed(2);
  if (preservePhase && prev) {
    // Keep the exact offset relative to the splash impact when switching modes!
    time = Math.max(0, Math.min(activeTake.duration, activeTake.splash + (time - prev.splash)));
  } else {
    // Start slightly after splash or right into the drop so playback shows the splash immediately.
    time = Math.max(0, activeTake.release - 0.12);
  }
  updateTrackDecorations(activeTake);
  updateComparison();
  scene?.setPath(activeTake.xyz, activeTake.heroPose);
  blurChart.setData([Array.from(activeTake.t), Array.from(activeBlurPx)], activeTake.duration);
  jerkChart.setData([Array.from(activeTake.t), Array.from(activeTake.jerk)], activeTake.duration);
  displayed = -1;
}

for (const btn of document.querySelectorAll('#modes button')) {
  btn.addEventListener('click', () => selectMode(btn.dataset.mode, true));
}

function requestTake() {
  $('insight').textContent = 'Planning the camera move…';
  worker.postMessage({ id: ++requestId, cue: Number(cueInput.value) });
}

worker.onmessage = ({ data }) => {
  if (data.id !== requestId) return;
  if (data.error) { $('insight').textContent = data.error; return; }
  const first = !takes;
  takes = data.takes;
  $('pause').disabled = $('restart').disabled = false;
  for (const btn of document.querySelectorAll('[data-event]')) btn.disabled = false;
  selectMode(mode, !first);
  if (first) {
    // Start right as the strawberry drops so the dramatic splash + crown + flash play cleanly on load!
    time = Math.max(0, activeTake.release - 0.05);
    setPlaying(!matchMedia('(prefers-reduced-motion: reduce)').matches);
    displayed = -1;
  }
};
worker.onerror = (event) => { $('insight').textContent = event.message || 'The planner worker could not start.'; };

cueInput.addEventListener('input', () => {
  $('cue-value').value = sec(Number(cueInput.value));
  if (mode !== 'timed') mode = 'timed';
  clearTimeout(debounce);
  debounce = setTimeout(requestTake, 130);
});
$('settings').addEventListener('submit', (e) => e.preventDefault());
$('settings').addEventListener('reset', () => {
  queueMicrotask(() => {
    cueInput.value = DEFAULT_CUE;
    $('cue-value').value = sec(DEFAULT_CUE);
    $('blur').checked = true;
    mode = 'timed';
    requestTake();
  });
});

function showFrame() {
  const take = activeTake;
  if (!take) return;
  const i = Math.min(take.t.length - 2, Math.max(0, Math.floor(time / SAMPLE_DT)));
  const dtStep = take.t[i + 1] - take.t[i] || SAMPLE_DT;
  const u = Math.max(0, Math.min(1, (time - take.t[i]) / dtStep));
  const q = take.q.subarray(6 * i, 6 * i + 6).map((angle, j) => angle + u * (take.q[6 * (i + 1) + j] - angle));
  const sample = u < 0.5 ? i : i + 1;
  const exposure = $('blur').checked ? EXPOSURE : 0;
  scene?.setFrame(q, time, take, exposure, take.drift.subarray(2 * sample, 2 * sample + 2));

  const blurPx = take.motion[sample] * EXPOSURE;
  const isFlash = time >= take.flash && time < take.flash + 0.08;
  const phase = time < take.release ? 'Approach'
    : time < take.splash ? 'Strawberry drop'
    : isFlash ? 'Hero pose & flash'
    : time < take.splash + 0.28 ? 'Milk splash'
    : 'Follow-through';

  const blurOver = blurPx > BLUR_BUDGET * 1.02;
  $('shot-caption').innerHTML =
    `<span>${phase}</span>` +
    `<span class="pill${blurOver ? ' over' : ''}">${blurPx.toFixed(2)} px</span>` +
    (isFlash ? '<span class="pill flash">FLASH</span>' : '');

  $('time').textContent = time.toFixed(2);
  $('elapsed').style.width = `${(100 * time) / take.duration}%`;
  blurChart.setTime(time);
  jerkChart.setTime(time);
  displayed = time;
}

bindTrack($('track'), () => activeTake?.duration || 0, seek);
$('pause').addEventListener('click', () => {
  if (!activeTake) return;
  if (time >= activeTake.duration) time = 0;
  setPlaying(!playing);
});
$('playback').addEventListener('change', (e) => { playback = Number(e.target.value); });
$('restart').addEventListener('click', () => { time = 0; hold = 0; setPlaying(true); displayed = -1; });
for (const btn of document.querySelectorAll('[data-event]')) {
  btn.addEventListener('click', () => {
    if (!activeTake) return;
    const key = btn.dataset.event;
    // Jump right into the visible milk crown (+0.045 s after impact) for "Jump to splash", or exact release!
    seek(key === 'splash' ? Math.min(activeTake.duration, activeTake.splash + 0.045) : Math.max(0, activeTake.release));
  });
}
$('orbit').addEventListener('click', () => scene?.setView());
$('show-path').addEventListener('change', (e) => scene?.showPath(e.target.checked));
$('blur').addEventListener('change', () => { displayed = -1; });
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
  if (activeTake && playing) {
    if (time >= activeTake.duration) {
      hold += dt;
      if (hold > 1.0) { time = 0; hold = 0; }
    } else {
      time = Math.min(activeTake.duration, time + dt * playback);
    }
  }
  if (activeTake && displayed !== time) showFrame();
  scene?.render();
  requestAnimationFrame(frame);
}

createScene($('scene'), $('sensor')).then((view) => {
  scene = view;
  if (activeTake) {
    scene.setPath(activeTake.xyz, activeTake.heroPose);
    displayed = -1;
  }
}).catch((error) => {
  const message = document.createElement('p');
  message.className = 'scene-error';
  message.textContent = '3D view unavailable. ' + error.message;
  $('viewport').append(message);
});

requestTake();
requestAnimationFrame(frame);
