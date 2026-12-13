// Arc welding demo: three workers plan the welding program with the three
// travel speed limits, the main thread plays the active plan, lays the beads
// and plots the travel speed and the limits.
import { createScene } from './scene.js';
import { createPlots, LIMIT_NAMES } from './plots.js';
import { DEFAULT_SETTINGS, MODES, SAMPLE_DT, seamFrame } from './planner-core.js';
import { SEAMS } from './cell.js';
import { DOF } from './robot.js';

const $ = (id) => document.getElementById(id);
const status = (msg, error = false) => {
  $('status').textContent = msg;
  $('status').classList.toggle('error', error);
};
const MODE_NAMES = { frame: 'Torch frame', norm: 'TCP speed', joint: 'Joints only' };
const INSIGHT = {
  frame: '<b>Torch frame</b> caps only the speed along the seam. The weave moves freely across it, so travel stays on target.',
  norm: '<b>TCP speed</b> caps the speed of the torch tip. The weave uses part of the cap, so travel slows on every stroke.',
  joint: '<b>Joints only</b> slows the joints on each seam to the same seam time. Travel speed follows the joint motion.',
};
const KIND_NAMES = { lead: 'Lead-in', skip: 'Between stitches' };
const pct = (x) => Math.round(100 * x) + '%';
const FRAMES = SEAMS.map(seamFrame);

// ---------------------------------------------------------------------------
// Settings.

function readSettings() {
  return {
    ...DEFAULT_SETTINGS,
    travel: Number($('travel').value) / 1000,
    weave: $('weave').checked,
    amplitude: Number($('amplitude').value) / 1000,
    frequency: Number($('frequency').value),
    stitch: $('stitch').value,
    jerk: Math.max(1, Number($('jerk').value)),
    skipSpeed: Math.max(20, Number($('skip').value)) / 1000,
  };
}

function bindPanel(onChange) {
  let timer = null;
  const changed = () => {
    $('travel').nextElementSibling.textContent = `${$('travel').value} mm/s`;
    $('amplitude').nextElementSibling.textContent = `±${Number($('amplitude').value).toFixed(1)} mm`;
    $('frequency').nextElementSibling.textContent = `${Number($('frequency').value).toFixed(1)} Hz`;
    $('amplitude').disabled = $('frequency').disabled = !$('weave').checked;
    clearTimeout(timer);
    timer = setTimeout(onChange, 250);
  };
  for (const el of document.querySelectorAll('#settings input, #settings select')) el.addEventListener('input', changed);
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
// A plan, ready to play: bead stations, path, plot data.

// Bead colour by travel speed against the target: slow (more metal) red,
// on target green, fast (thin) blue. ±20% spans the scale.
const STOPS = [[0.8, [0.843, 0.188, 0.122]], [0.9, [0.941, 0.627, 0.235]], [1.0, [0.173, 0.635, 0.373]],
  [1.1, [0.227, 0.561, 0.82]], [1.2, [0.294, 0.227, 0.71]]];
const PLAIN = [0.78, 0.71, 0.59];
const srgbToLinear = (c) => c.map((v) => v ** 2.2);
function speedColor(r) {
  if (r <= STOPS[0][0]) return srgbToLinear(STOPS[0][1]);
  for (let i = 1; i < STOPS.length; ++i) {
    if (r <= STOPS[i][0]) {
      const [r0, c0] = STOPS[i - 1], [r1, c1] = STOPS[i];
      const w = (r - r0) / (r1 - r0);
      return srgbToLinear(c0.map((v, k) => v + w * (c1[k] - v)));
    }
  }
  return srgbToLinear(STOPS.at(-1)[1]);
}

// Fillet bead: metal area at the target speed and leg length without a weave.
const BEAD = { area: 28e-6, leg: 0.005 };

function prepare(msg) {
  const { profile: p, zones, settings: s } = msg;
  const n = p.t.length;
  const weldZones = zones.map((z, i) => (z.kind === 'weld' ? i : -1)).filter((i) => i >= 0);
  const arcIndex = new Map(weldZones.map((zi, k) => [zi, k]));
  // Bead stations of each arc, about every 0.6 mm along the seam. The weave
  // widens the legs; the crown carries the rest of the metal (more when slow).
  const stations = weldZones.map(() => []);
  const leg = BEAD.leg + (s.weave ? Math.SQRT2 * s.amplitude : 0);
  for (let i = 0; i < n; ++i) {
    const zi = p.zone[i];
    if (!arcIndex.has(zi)) continue;
    const z = zones[zi], f = FRAMES[z.seam], seam = SEAMS[z.seam];
    const tcp = [p.tcp[3 * i], p.tcp[3 * i + 1], p.tcp[3 * i + 2]];
    const u = Math.min(z.u1, Math.max(z.u0, f.t.reduce((acc, v, k) => acc + v * (tcp[k] - seam.from[k]), 0)));
    const list = stations[arcIndex.get(zi)];
    if (list.length && u - list.at(-1).u < 0.0006 && i + 1 < n && p.zone[i + 1] === zi) continue;
    const ratio = Math.abs(p.travel[i]) / s.travel;
    const area = BEAD.area / Math.max(ratio, 0.3);
    const crown = Math.min(0.4 * leg, Math.max(-0.1 * leg, (area - leg * leg / 2) / ((2 / 3) * Math.SQRT2 * leg)));
    list.push({
      u, t: p.t[i], ratio, leg, crown, legs: seam.normals, out: f.d.map((v) => -v),
      p: seam.from.map((v, k) => v + u * f.t[k]),
    });
  }
  // Path: every 4th sample; a segment is a weld when both ends are on a seam.
  const step = 4, m = Math.ceil(n / step);
  const pts = new Float32Array(3 * m), weld = [];
  const onSeam = (i) => p.zone[i] >= 0 && zones[p.zone[i]].kind !== 'lead';
  for (let k = 0; k < m; ++k) {
    const i = Math.min(n - 1, k * step);
    pts.set(p.tcp.subarray(3 * i, 3 * i + 3), 3 * k);
    if (k) weld.push(onSeam(i) && onSeam(Math.min(n - 1, (k - 1) * step)));
  }
  // Plot data: only on the seams (welds and skips).
  const x = Array.from(p.t), travel = [], speed = [], ratio = {};
  for (const k of Object.keys(LIMIT_NAMES)) ratio[k] = [];
  const binding = Object.fromEntries(Object.keys(LIMIT_NAMES).map((k) => [k, 0]));
  for (let i = 0; i < n; ++i) {
    const on = onSeam(i);
    travel.push(on ? 1000 * Math.abs(p.travel[i]) : null);
    speed.push(on ? 1000 * p.speed[i] : null);
    for (const k of Object.keys(LIMIT_NAMES)) {
      ratio[k].push(on ? p.ratio[k][i] : null);
      if (on && p.ratio[k][i] > 0.98) binding[k]++;
    }
  }
  const top = Object.entries(binding).sort((u, v) => v[1] - u[1])[0];
  const arcs = p.arcs.map((r) => [r.on, r.off]);
  return {
    ...msg, n, stations, pts, weld, arcs,
    plot: { x, travel, speed, ratio, arcs, target: 1000 * s.travel, binding: top[1] ? top[0] : null },
    arcTime: p.arcs.reduce((acc, r) => acc + r.off - r.on, 0),
  };
}

function colorStations(plan, bySpeed) {
  for (const list of plan.stations) for (const st of list) st.color = bySpeed ? speedColor(st.ratio) : srgbToLinear(PLAIN);
}

// ---------------------------------------------------------------------------

async function main() {
  status('Loading the robot and the WebAssembly planner…');
  let current = null;      // the plan being played
  let t = 0, hold = 0;     // time in the plan, pause at the end
  let paused = false, playback = 4;
  const plots = createPlots((at) => { if (!current) return; t = at; hold = 0; });
  const workers = Object.fromEntries(MODES.map((m) => [m, createWorker()]));
  const view = await createScene($('scene'));
  const infos = await Promise.all(MODES.map((m) => workers[m].ready));
  console.log(`vegam ${infos[0].version} ready`);

  let settings = readSettings();
  let mode = 'frame';
  let plans = {};          // mode -> prepared plan, for the current settings
  let generation = 0;
  const q = new Array(DOF).fill(0);

  function insight() { $('insight').innerHTML = INSIGHT[mode]; }
  insight();

  function showTable() {
    for (const m of MODES) {
      const p = plans[m];
      const cell = (id, text) => { $(`${id}-${m}`).textContent = text; $(`${id}-${m}`).classList.toggle('active', m === mode); };
      cell('cycle', p ? p.profile.duration.toFixed(1) + ' s' : '…');
      cell('arc', p ? p.arcTime.toFixed(1) + ' s' : '…');
      cell('unif', p ? pct(p.profile.uniformity) : '…');
      cell('ms', p ? (p.ms / 1000).toFixed(1) + ' s' : '…');
    }
  }

  function showArcs() {
    const body = $('arcs').querySelector('tbody');
    body.innerHTML = '';
    if (!current) return;
    const count = new Map();
    current.profile.arcs.forEach((r, k) => {
      const c = (count.get(r.seam) ?? 0) + 1;
      count.set(r.seam, c);
      const many = current.profile.arcs.filter((o) => o.seam === r.seam).length > 1;
      const tr = document.createElement('tr');
      tr.dataset.arc = k;
      tr.innerHTML = `<th>${SEAMS[r.seam].name}${many ? ` ${c}` : ''}</th><td>${r.on.toFixed(2)} s</td><td>${r.off.toFixed(2)} s</td>`;
      body.append(tr);
    });
    $('arc-count').textContent = `${current.profile.arcs.length} arcs`;
  }

  function showTrack() {
    for (const el of [...$('track').querySelectorAll('i')]) el.remove();
    if (!current) return;
    const d = current.profile.duration;
    for (const [a, b] of current.arcs) {
      const el = document.createElement('i');
      el.style.left = (100 * a / d) + '%';
      el.style.width = (100 * (b - a) / d) + '%';
      $('track').append(el);
    }
    $('duration').textContent = d.toFixed(1);
  }

  // Play `plan` from time t0 (beads laid up to there).
  function play(plan, t0 = 0) {
    current = plan;
    colorStations(plan, $('show-speed').checked);
    view.beads.set(plan.stations.map((list) => list));
    view.setPath(plan.pts, plan.weld);
    plots.set(plan.plot);
    t = t0;
    hold = 0;
    showTrack();
    showArcs();
    showTable();
  }

  // Plan every mode for the current settings; play the active one when it arrives.
  function replan() {
    const gen = ++generation;
    const s = settings;
    plans = {};
    showTable();
    $('note').textContent = current ? 'Planning with the new settings…' : '';
    if (!current) status('Planning the welding program…');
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

  // Switch mode at the same point along the path.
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
  $('show-speed').addEventListener('change', (e) => {
    $('bead-key').hidden = !e.target.checked;
    if (!current) return;
    colorStations(current, e.target.checked);
    view.beads.recolor(current.stations);
  });
  $('orbit').onclick = () => view.setCamera('orbit');
  $('closeup').onclick = () => view.setCamera('closeup');
  $('explain').onclick = () => $('method').showModal();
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
  $('restart').onclick = () => { t = 0; hold = 0; };
  $('track').onclick = (e) => {
    if (!current) return;
    const r = $('track').getBoundingClientRect();
    t = Math.max(0, Math.min(1, (e.clientX - r.left) / r.width)) * current.profile.duration;
  };

  bindPanel(() => {
    settings = readSettings();
    replan();
  });
  replan();

  // --- Animation. ---
  let last = performance.now();
  let lastArcRow = -1;
  function frame(now) {
    const dt = Math.min(0.1, (now - last) / 1000);
    last = now;
    if (current) {
      const p = current.profile;
      if (!paused) {
        if (t >= p.duration) {
          hold += dt;
          if (hold > 1.5) { t = 0; hold = 0; }
        } else t = Math.min(p.duration, t + dt * playback);
      }
      const f = t / SAMPLE_DT;
      const i = Math.min(current.n - 1, Math.floor(f)), j = Math.min(current.n - 1, i + 1), w = Math.min(1, f - i);
      for (let k = 0; k < DOF; ++k) q[k] = p.q[i * DOF + k] * (1 - w) + p.q[j * DOF + k] * w;
      view.robot.setConfiguration(q);
      // Beads up to now (all of them while holding at the end).
      current.stations.forEach((list, k) => {
        let c = 0;
        while (c < list.length && list[c].t <= t) ++c;
        view.beads.reveal(k, c);
      });
      const zi = p.zone[i];
      const z = zi >= 0 ? current.zones[zi] : null;
      const arcOn = z?.kind === 'weld' && t < p.duration;
      view.arc.set([p.tcp[3 * i], p.tcp[3 * i + 1], p.tcp[3 * i + 2]], arcOn);
      if (z && z.kind !== 'lead') {
        $('state').textContent = `${z.kind === 'weld' ? 'Arc on' : 'Arc off'} · ${SEAMS[z.seam].name} seam`;
        status(`${(1000 * Math.abs(p.travel[i])).toFixed(1)} mm/s along the seam`);
      } else {
        $('state').textContent = t >= p.duration ? 'Done' : z ? `${KIND_NAMES.lead} · ${SEAMS[z.seam].name} seam` : 'Air move';
        status(t >= p.duration ? `${current.profile.arcs.length} welds in ${p.duration.toFixed(1)} s` : `${(1000 * p.speed[i]).toFixed(0)} mm/s`);
      }
      // Current arc in the table.
      const row = arcOn ? p.arcs.findIndex((r) => t >= r.on && t <= r.off) : -1;
      if (row !== lastArcRow) {
        for (const tr of $('arcs').querySelectorAll('tr')) tr.classList.toggle('now', Number(tr.dataset.arc) === row && tr.dataset.arc != null);
        lastArcRow = row;
      }
      $('elapsed').style.width = (100 * t / p.duration) + '%';
      $('time').textContent = t.toFixed(1);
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
