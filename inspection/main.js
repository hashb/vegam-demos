// Fly-by inspection demo: three workers plan the inspection tour with the
// three ways of limiting the motion at the captures, the main thread plays
// the active plan, renders the camera images and plots the blur and the
// limits.
import { createScene } from './scene.js';
import { createPlots, LIMIT_NAMES } from './plots.js';
import { DEFAULT_SETTINGS, MODES, SAMPLE_DT } from './planner-core.js';
import { linkPoses, DOF } from './robot.js';
import { SENSOR } from './cell.js';

const $ = (id) => document.getElementById(id);
const status = (msg, error = false) => {
  $('status').textContent = msg;
  $('status').classList.toggle('error', error);
};
const MODE_NAMES = { image: 'Image speed', tool: 'Camera speed', stop: 'Stop and go' };
const INSIGHT = {
  image: '<b>Image speed</b> limits how fast the scene moves across the sensor at each capture, rotation included. Full speed in between.',
  tool: '<b>Camera speed</b> caps the camera\'s speed at each capture. It misses the blur of a turning camera and slows down where it need not.',
  stop: '<b>Stop and go</b> stops at each capture and waits for the arm to settle. Sharp images, slow tour.',
};
const fmtBlur = (b) => (b < 0.05 ? '0 px' : `${b.toFixed(b < 10 ? 1 : 0)} px`);
const TOLERANCE = 1.005;  // blur within 0.5% of the allowed blur counts as sharp

// ---------------------------------------------------------------------------
// Settings.

function readSettings() {
  return {
    ...DEFAULT_SETTINGS,
    exposure: Number($('exposure').value) / 1e6,
    blur: Number($('blur').value),
    window: Number($('window').value) / 1000,
    cameraAcceleration: Math.max(1, Number($('accel').value)),
    settle: Math.max(0, Number($('settle').value)) / 1000,
  };
}

function bindPanel(onChange) {
  let timer = null;
  const changed = () => {
    $('exposure').nextElementSibling.textContent = `${$('exposure').value} µs`;
    $('blur').nextElementSibling.textContent = `${Number($('blur').value).toFixed(2)} px`;
    $('window').nextElementSibling.textContent = `±${$('window').value} mm`;
    clearTimeout(timer);
    timer = setTimeout(onChange, 300);
  };
  for (const el of document.querySelectorAll('#settings input')) el.addEventListener('input', changed);
  $('settings').onsubmit = (e) => e.preventDefault();
  $('settings').onreset = () => queueMicrotask(changed);
  changed();
  clearTimeout(timer);
}

// ---------------------------------------------------------------------------
// One worker per mode.

function createWorker() {
  const worker = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });
  let nextId = 1;
  const pending = new Map();
  let readyResolve, readyReject;
  const ready = new Promise((res, rej) => { readyResolve = res; readyReject = rej; });
  worker.onmessage = ({ data: m }) => {
    if (m.type === 'ready') return readyResolve(m);
    if (m.type === 'error' && m.id == null) return readyReject(new Error(m.message));
    const p = pending.get(m.id);
    if (!p) return;
    pending.delete(m.id);
    if (m.type === 'error') p.reject(new Error(m.message));
    else p.resolve(m);
  };
  worker.onerror = (e) => readyReject(new Error(e.message || 'the planner failed to load'));
  worker.postMessage({ type: 'init' });
  const call = (msg) => new Promise((resolve, reject) => {
    const id = nextId++;
    pending.set(id, { resolve, reject });
    worker.postMessage({ ...msg, id });
  });
  return { ready, call };
}

// ---------------------------------------------------------------------------
// A plan, ready to play: camera path, captures, plot data.

function prepare(msg) {
  const { profile: p } = msg;
  const s = p.settings;
  const n = p.t.length;
  const step = 2, m = Math.ceil(n / step);
  const pts = new Float32Array(3 * m);
  for (let k = 0; k < m; ++k) {
    const i = Math.min(n - 1, k * step);
    pts.set(p.cam.subarray(3 * i, 3 * i + 3), 3 * k);
  }
  const x = Array.from(p.t), blurIn = [], blurOut = [], ratio = {};
  const keys = Object.keys(LIMIT_NAMES);
  for (const k of keys) ratio[k] = [];
  const binding = Object.fromEntries(keys.map((k) => [k, 0]));
  const windows = [];
  for (let i = 0; i < n; ++i) {
    const b = p.pixel[i] * s.exposure, w = p.inWindow[i];
    // Continuous line: both series meet at the window edges.
    const edge = i > 0 && p.inWindow[i - 1] !== w;
    blurIn.push(w || edge ? b : null);
    blurOut.push(!w || edge ? b : null);
    if (w && (i === 0 || !p.inWindow[i - 1])) windows.push([p.t[i], p.t[i]]);
    if (w) windows.at(-1)[1] = p.t[i];
    for (const k of keys) {
      const windowed = k === 'image' || k === 'cap';
      ratio[k].push(windowed && !w ? null : p.ratio[k][i]);
      if ((!windowed || w) && p.ratio[k][i] > 0.98) binding[k]++;
    }
  }
  const top = Object.entries(binding).sort((u, v) => v[1] - u[1])[0];
  const captures = p.captures.map((c) => ({
    ...c, blurred: c.blur > s.blur * TOLERANCE, pose: linkPoses(c.q).camera, image: null,
  }));
  return {
    ...msg, n, pts, captures, settings: s,
    sharp: captures.filter((c) => !c.blurred).length,
    worst: Math.max(...captures.map((c) => c.blur)),
    plot: { x, blurIn, blurOut, ratio, windows, shots: captures.map((c) => [c.t, c.blur]), allowed: s.blur, binding: top[1] ? top[0] : null },
  };
}

// ---------------------------------------------------------------------------

async function main() {
  status('Loading the robot and the WebAssembly planner…');
  let current = null;      // the plan being played
  let t = 0, hold = 0;     // time in the plan, pause at the end
  let paused = false, playback = 1;
  let taken = -1;          // last capture taken in this run
  const plots = createPlots((at) => {
    if (!current) return;
    t = at;
    hold = 0;
    taken = current.captures.findLastIndex((c) => c.t <= t);
    reveal(taken);
  });
  const workers = Object.fromEntries(MODES.map((m) => [m, createWorker()]));
  const view = await createScene($('scene'));
  const infos = await Promise.all(MODES.map((m) => workers[m].ready));
  console.log(`vegam ${infos[0].version} ready`);

  let settings = readSettings();
  let mode = 'image';
  let plans = {};          // mode -> prepared plan, for the current settings
  let generation = 0;
  let shownStopSeg = -1;
  let pinned = null;       // capture shown in the viewer by a click (null: follow the tour)
  let viewerClosed = false;
  const q = new Array(DOF).fill(0);

  function insight() { $('insight').innerHTML = INSIGHT[mode]; }
  insight();

  function showTable() {
    for (const m of MODES) {
      const p = plans[m];
      const cell = (id, text) => { $(`${id}-${m}`).textContent = text; $(`${id}-${m}`).classList.toggle('active', m === mode); };
      cell('cycle', p ? p.profile.duration.toFixed(2) + ' s' : '…');
      cell('sharp', p ? `${p.sharp} / ${p.captures.length}` : '…');
      cell('worst', p ? fmtBlur(p.worst) : '…');
      cell('ms', p ? (p.ms / 1000).toFixed(1) + ' s' : '…');
    }
  }

  // Thumbnails: one button per capture, revealed as the camera takes it.
  function buildShots(plan) {
    const box = $('shots');
    box.innerHTML = '';
    plan.captures.forEach((c, k) => {
      const b = document.createElement('button');
      b.type = 'button';
      b.title = `${k + 1}. ${c.name}: ${fmtBlur(c.blur)} of blur`;
      b.setAttribute('aria-label', b.title);
      const cv = document.createElement('canvas');
      cv.width = view.overview.w;
      cv.height = view.overview.h;
      if (c.image) cv.getContext('2d').putImageData(c.image.overview, 0, 0);
      const label = document.createElement('b');
      label.textContent = fmtBlur(c.blur);
      label.classList.toggle('blurred', c.blurred);
      const num = document.createElement('span');
      num.textContent = k + 1;
      b.append(cv, num, label);
      b.onclick = () => { pinned = k; viewerClosed = false; showViewer(k); };
      box.append(b);
    });
    $('shot-count').textContent = `${plan.sharp} of ${plan.captures.length} sharp`;
  }

  function showViewer(k) {
    const c = current?.captures[k];
    if (!c || viewerClosed) { $('viewer').hidden = true; return; }
    $('viewer').hidden = false;
    $('viewer-title').textContent = `${k + 1}. ${c.name}`;
    const b = $('viewer-blur');
    b.textContent = `${fmtBlur(c.blur)} blur`;
    b.className = c.blurred ? 'blurred' : 'sharp';
    if (c.image) {
      const g = $('viewer-image').getContext('2d');
      g.putImageData(c.image.overview, 0, 0);
      // The detail's place in the whole image.
      const k = view.overview.w / SENSOR.width;
      g.strokeStyle = '#ffd23f';
      g.lineWidth = 1;
      g.strokeRect(Math.round(c.image.crop.x * k) + 0.5, Math.round(c.image.crop.y * k) + 0.5, Math.round(view.detail.w * k), Math.round(view.detail.h * k));
      $('viewer-detail').getContext('2d').putImageData(c.image.detail, 0, 0);
    }
    const s = current.settings;
    $('viewer-foot').textContent = `${Math.round(c.pixelSpeed)} px/s × ${Math.round(s.exposure * 1e6)} µs, fired at ${c.t.toFixed(3)} s`;
    for (const [i, el] of [...$('shots').children].entries()) el.classList.toggle('now', i === k);
  }

  function showTrack() {
    for (const el of [...$('track').querySelectorAll('i')]) el.remove();
    if (!current) return;
    const d = current.profile.duration;
    for (const c of current.captures) {
      const el = document.createElement('i');
      el.style.left = (100 * c.t / d) + '%';
      el.classList.toggle('blurred', c.blurred);
      $('track').append(el);
    }
    $('duration').textContent = d.toFixed(2);
  }

  function reveal(k) {
    [...$('shots').children].forEach((el, i) => el.classList.toggle('taken', i <= k));
  }

  function setStopSegmentPath(plan, seg) {
    const p = plan.profile;
    const t0 = seg <= 0 ? 0 : plan.captures[seg - 1].t;
    const t1 = seg >= plan.captures.length ? p.duration : plan.captures[seg].t;
    const i0 = Math.max(0, Math.floor(t0 / SAMPLE_DT));
    const i1 = Math.min(plan.n - 1, Math.ceil(t1 / SAMPLE_DT));
    const step = 2, count = Math.max(2, Math.ceil((i1 - i0 + 1) / step));
    const pts = new Float32Array(3 * count);
    for (let k = 0; k < count; ++k) {
      const idx = Math.min(i1, i0 + k * step);
      pts.set(p.cam.subarray(3 * idx, 3 * idx + 3), 3 * k);
    }
    view.setPath(pts);
  }

  // Play `plan` from time t0.
  function play(plan, t0 = 0) {
    current = plan;
    for (const c of plan.captures) if (!c.image) c.image = view.capture(c.q, c.qd, plan.settings.exposure);
    shownStopSeg = -1;
    if (plan.profile.mode === 'stop') {
      const seg = plan.captures.filter((c) => c.t <= t0).length;
      setStopSegmentPath(plan, seg);
      shownStopSeg = seg;
    } else {
      view.setPath(plan.pts);
    }
    view.setMarkers(plan.captures.map((c) => ({ pose: c.pose, points: c.points, blurred: c.blurred })));
    plots.set(plan.plot);
    buildShots(plan);
    t = t0;
    hold = 0;
    taken = plan.captures.findLastIndex((c) => c.t <= t0);
    reveal(taken);
    if (pinned != null) showViewer(pinned);
    else if (taken >= 0) showViewer(taken);
    else $('viewer').hidden = true;
    showTrack();
    showTable();
  }

  // Plan every mode for the current settings; play the active one when it arrives.
  function replan() {
    const gen = ++generation;
    const s = settings;
    plans = {};
    showTable();
    $('note').textContent = current ? 'Planning with the new settings…' : '';
    if (!current) status('Planning the inspection tour…');
    for (const m of MODES) {
      const t0 = performance.now();
      workers[m].call({ type: 'plan', mode: m, settings: s }).then((msg) => {
        if (gen !== generation) return;
        plans[m] = { ...prepare(msg), ms: performance.now() - t0 };
        if (m === mode) {
          play(plans[m]);
          $('note').textContent = '';
        }
        showTable();
      }, (err) => {
        if (gen !== generation) return;
        if (m === mode) status(`Planning failed: ${err.message}`, true);
        $(`cycle-${m}`).textContent = 'failed';
      });
    }
  }

  // Switch mode at the same capture.
  function setMode(m) {
    mode = m;
    document.body.dataset.mode = m;
    for (const o of document.querySelectorAll('#modes button')) o.setAttribute('aria-pressed', String(o.dataset.mode === m));
    insight();
    view.applyTheme();
    const next = plans[m];
    if (!next) { $('note').textContent = `Planning ${MODE_NAMES[m]}…`; showTable(); return; }
    let t0 = 0;
    if (current) {
      const i = Math.min(current.n - 1, Math.round(t / SAMPLE_DT));
      const s = current.profile.s[i];
      const S = next.profile.s;
      let lo = 0, hi = S.length - 1;
      while (hi - lo > 1) { const k = (lo + hi) >> 1; if (S[k] <= s) lo = k; else hi = k; }
      t0 = next.profile.t[lo];
    }
    play(next, t0);
  }
  for (const b of document.querySelectorAll('#modes button')) b.onclick = () => setMode(b.dataset.mode);
  $('show-path').addEventListener('change', (e) => view.showPath(e.target.checked));
  $('orbit').onclick = () => view.setCamera('orbit');
  $('closeup').onclick = () => view.setCamera('closeup');
  $('explain').onclick = () => $('method').showModal();
  $('viewer-close').onclick = () => { viewerClosed = true; pinned = null; $('viewer').hidden = true; };
  for (const d of document.querySelectorAll('dialog')) d.querySelector('.close').onclick = () => d.close();
  $('playback').onchange = (e) => { playback = Number(e.target.value); };
  const togglePause = () => {
    paused = !paused;
    $('pause').querySelector('use').setAttribute('href', paused ? '#i-play' : '#i-pause');
    $('pause').setAttribute('aria-label', paused ? 'Play' : 'Pause');
  };
  $('pause').onclick = togglePause;
  addEventListener('keydown', (e) => {
    if (e.code === 'Space' && !e.target.closest('input, select, button, dialog')) { e.preventDefault(); togglePause(); }
  });
  const restart = () => { t = 0; hold = 0; taken = -1; pinned = null; reveal(-1); if (!viewerClosed) $('viewer').hidden = true; };
  $('restart').onclick = restart;
  $('track').onclick = (e) => {
    if (!current) return;
    const r = $('track').getBoundingClientRect();
    t = Math.max(0, Math.min(1, (e.clientX - r.left) / r.width)) * current.profile.duration;
    taken = current.captures.findLastIndex((c) => c.t <= t);
    reveal(taken);
  };

  bindPanel(() => {
    settings = readSettings();
    replan();
  });
  replan();

  // --- Animation. ---
  let last = performance.now();
  function frame(now) {
    const dt = Math.min(0.1, (now - last) / 1000);
    last = now;
    if (current) {
      const p = current.profile;
      if (!paused) {
        if (t >= p.duration) {
          hold += dt;
          if (hold > 1.5) restart();
        } else t = Math.min(p.duration, t + dt * playback);
      }
      const f = t / SAMPLE_DT;
      const i = Math.min(current.n - 1, Math.floor(f)), j = Math.min(current.n - 1, i + 1), w = Math.min(1, f - i);
      for (let k = 0; k < DOF; ++k) q[k] = p.q[i * DOF + k] * (1 - w) + p.q[j * DOF + k] * w;
      view.robot.setConfiguration(q);
      // Captures up to now.
      const k = current.captures.findLastIndex((c) => c.t <= t);
      if (current.profile.mode === 'stop') {
        const seg = k + 1;
        if (seg !== shownStopSeg) {
          setStopSegmentPath(current, seg);
          shownStopSeg = seg;
        }
      }
      if (k !== taken) {
        if (k > taken) view.flash(k);
        taken = k;
        reveal(k);
        if (pinned == null) showViewer(k);
      }
      const c = current.captures[p.nearest[i]];
      const settling = mode === 'stop' && p.speed[i] < 1e-4 && t > 0 && t < p.duration;
      if (t >= p.duration) {
        $('state').textContent = 'Done';
        status(`${current.sharp} of ${current.captures.length} images sharp in ${p.duration.toFixed(2)} s`);
      } else if (p.inWindow[i] || settling) {
        $('state').textContent = `Capture ${p.nearest[i] + 1} of ${current.captures.length} · ${c.name}`;
        status(settling ? 'Settling' : `${(p.pixel[i] * current.settings.exposure).toFixed(2)} px of blur`);
      } else {
        $('state').textContent = 'Moving';
        status(`${(1000 * p.speed[i]).toFixed(0)} mm/s`);
      }
      $('elapsed').style.width = (100 * t / p.duration) + '%';
      $('time').textContent = t.toFixed(2);
      plots.setTime(t);
    }
    view.render(now);
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
}

main().catch((err) => {
  console.error(err);
  status(`Failed to start: ${err.message}`, true);
});
