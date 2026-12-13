// Palletizing demo: a worker plans each case in three ways (torque and grip
// limits, fixed limits, untuned), the main thread plays the active one, and
// a second worker tunes the fixed limits and fills the pallet statistics.
import * as THREE from 'three';
import { createScene } from './scene.js';
import { createPlots } from './plots.js';
import { DEFAULT_SETTINGS, DWELL, MODES } from './planner-core.js';
import { placements, CASE, PICK_TOP, CONVEYOR, GRIPPER, MASS_RANGE, RATED_PAYLOAD, randomMass } from './cell.js';
import { DOF } from '../bin-picking/kinematics.js';
import { cellBoxes, caseBox, supportHeight, blockedSideways } from './collision.js';

const $ = (id) => document.getElementById(id);
const status = (msg, error = false) => {
  $('status').textContent = msg;
  $('status').classList.toggle('error', error);
};
const MODE_NAMES = { torque: 'Torque + grip', fixed: 'Fixed limits', max: 'Untuned' };
const pct = (x) => Math.round(100 * x) + '%';

// ---------------------------------------------------------------------------
// Settings.

function readSettings() {
  return {
    ...DEFAULT_SETTINGS,
    mass: Number($('mass').value),
    mixed: $('mixed').checked,   // each case a random whole-kg mass
    pattern: $('pattern').value,
    layers: Number($('layers-n').value),
    pull: Math.max(10, Number($('pull').value)),
    shear: Math.max(5, Number($('shear').value)),
    friction: $('friction').checked,
    derating: $('derating').checked,
  };
}
// Settings that change the fixed limits (all but the case mass).
const tuneKey = (s) => JSON.stringify([s.pattern, s.layers, s.pull, s.shear, s.friction, s.derating]);
const planKey = (s) => JSON.stringify([tuneKey(s), s.mixed || s.mass]);

function bindPanel(onChange) {
  let timer = null;
  const changed = () => {
    $('mass').nextElementSibling.textContent = $('mixed').checked ? `${MASS_RANGE[0]}–${MASS_RANGE[1]} kg`
      : Number($('mass').value).toFixed(1) + ' kg';
    $('mass').disabled = $('mixed').checked;
    $('layers-n').nextElementSibling.textContent = $('layers-n').value;
    clearTimeout(timer);
    timer = setTimeout(onChange, 200);
  };
  for (const el of document.querySelectorAll('#settings input, #settings select')) el.addEventListener('input', changed);
  $('settings').onsubmit = (e) => e.preventDefault();
  $('settings').onreset = () => queueMicrotask(changed);
  $('mass').min = MASS_RANGE[0];
  $('mass').max = MASS_RANGE[1];
  changed();
  clearTimeout(timer);
}

// ---------------------------------------------------------------------------
// Workers.

function createWorker(onEvent) {
  const worker = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });
  let nextId = 1;
  const pending = new Map();
  let readyResolve, readyReject;
  const ready = new Promise((res, rej) => { readyResolve = res; readyReject = rej; });
  worker.onmessage = ({ data: m }) => {
    if (m.type === 'ready') return readyResolve(m);
    if (m.type === 'error' && m.id == null) return readyReject(new Error(m.message));
    const p = pending.get(m.id);
    if (onEvent && m.type !== 'cycle' && m.type !== 'recover') onEvent(m);
    if (!p) return;
    if (m.type === 'error') { pending.delete(m.id); p.reject(new Error(m.message)); }
    else if (m.type === 'cycle' || m.type === 'recover' || m.type === 'stats-done') { pending.delete(m.id); p.resolve(m); }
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
// Cycle timeline: pick dwell, carry, place dwell, return.

function timeline(profile) {
  const t1 = DWELL.pick, t2 = t1 + profile.carry.duration, t3 = t2 + DWELL.place;
  return { t1, t2, t3, end: t3 + profile.ret.duration };
}

function sampleAt(move, t) {
  const ts = move.t;
  if (t <= 0) return [0, 0];
  if (t >= ts.at(-1)) return [ts.length - 1, 0];
  let lo = 0, hi = ts.length - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (ts[m] <= t) lo = m; else hi = m; }
  return [lo, (t - ts[lo]) / (ts[hi] - ts[lo])];
}

function configAt(move, t, out) {
  const [i, w] = sampleAt(move, t);
  const j = Math.min(i + 1, move.t.length - 1);
  for (let k = 0; k < DOF; ++k) out[k] = move.q[i * DOF + k] * (1 - w) + move.q[j * DOF + k] * w;
  return [i, w];
}

// When a cup would let go while carrying (any grip ratio over 1).
function dropTime(profile) {
  const c = profile.carry;
  for (let i = 0; i < c.t.length; ++i) if (c.pull[i] > 1 || c.shear[i] > 1) return c.t[i];
  return null;
}

// Plot data of one cycle.
function plotData(profile) {
  const { t1, t3 } = timeline(profile);
  const { carry, ret } = profile;
  const x = [], torque = Array.from({ length: DOF }, () => []), pull = [], shear = [];
  const push = (move, offset, gripped) => {
    for (let i = 0; i < move.t.length; ++i) {
      x.push(move.t[i] + offset);
      for (let j = 0; j < DOF; ++j) torque[j].push(move.torque[i * DOF + j]);
      pull.push(gripped ? move.pull[i] : 0);
      shear.push(gripped ? move.shear[i] : 0);
    }
  };
  push(carry, t1, true);
  push(ret, t3, false);
  const joint = carry.torquePeak >= ret.torquePeak ? carry.torqueJoint : ret.torqueJoint;
  const td = profile.tDrop;
  return { x, torque, pull, shear, tPlace: t1 + carry.duration, tDrop: td == null ? null : td + t1, joint };
}

// ---------------------------------------------------------------------------

async function main() {
  status('Loading the robot and the WebAssembly planner…');
  const stats = { k: null, key: null, placements: [], masses: [] };
  const plots = createPlots();
  const player = createWorker();
  const statsWorker = createWorker(onStats);
  const view = await createScene($('scene'));
  const info = await player.ready;
  await statsWorker.ready;
  console.log(`vegam ${info.version} ready`);

  let settings = readSettings();
  let mode = 'torque', nextMode = null;
  let paused = false, playback = 1;
  // Protective stop when a case falls: the robot halts, the view flashes red.
  const STOP_TIME = 2.5;  // s, before the robot goes on
  let stopLeft = 0;
  function protectiveStop(on) {
    stopLeft = on ? STOP_TIME : 0;
    $('viewport').classList.toggle('stopped', on);
  }
  let pallet = placements(settings.pattern, settings.layers);
  // Mass of the case for each placement: random whole kilograms when the
  // weights are mixed (a case that falls is replaced by a new one).
  const newMasses = () => pallet.map(() => (settings.mixed ? randomMass() : settings.mass));
  let masses = newMasses();
  let index = 0;              // placement of the case being moved
  let current = null;         // { index, profile, tl, settings }
  let queued = null;          // promise of the next cycle's profiles
  let t = 0;                  // time in the current cycle
  const placed = [], dropped = [];
  const caseBoxes = [];       // boxes of the cases on the pallet and on the floor
  let dropCount = 0;
  let held = null, incoming = null;
  const q = new Array(DOF).fill(0);

  // --- Cases. ---
  const casePool = [];
  const takeCase = () => casePool.pop() ?? view.makeCase();
  const BELT_START = CONVEYOR.x0 + CASE.size[0] / 2;  // where the next case comes in
  const flip = new THREE.Matrix4().makeRotationX(Math.PI).setPosition(0, 0, CASE.size[2] / 2);
  function setCaseOnTool(mesh, tcp) {
    mesh.matrixAutoUpdate = false;
    mesh.matrix.multiplyMatrices(tcp, flip);
    mesh.matrixWorldNeedsUpdate = true;
  }
  function setCaseOnBelt(mesh, x) {
    mesh.matrixAutoUpdate = false;
    mesh.matrix.makeTranslation(x, PICK_TOP[1], CONVEYOR.top + CASE.size[2] / 2);
    mesh.matrixWorldNeedsUpdate = true;
  }
  function clearPallet() {
    for (const m of [...placed, ...dropped.map((d) => d.mesh)]) { m.visible = false; m.scale.setScalar(1); casePool.push(m); }
    placed.length = dropped.length = caseBoxes.length = 0;
    dropCount = 0;
    if (held) { held.visible = false; casePool.push(held); held = null; }
    if (incoming) { incoming.visible = false; casePool.push(incoming); incoming = null; }
  }

  // --- Panel. ---
  for (const b of document.querySelectorAll('#modes button')) {
    b.onclick = () => {
      nextMode = b.dataset.mode;
      for (const o of document.querySelectorAll('#modes button')) o.setAttribute('aria-pressed', String(o === b));
      if (current && nextMode !== mode) $('note').textContent = `${MODE_NAMES[nextMode]} from the next case`;
      document.body.dataset.mode = nextMode;
      insight();
    };
  }
  $('show-path').addEventListener('change', (e) => view.showPath(e.target.checked));
  $('orbit').onclick = () => view.setCamera('orbit');
  $('overhead').onclick = () => view.setCamera('overhead');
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
  $('restart').onclick = () => restart();

  bindPanel(() => {
    const s = readSettings();
    const reset = s.pattern !== settings.pattern || s.layers !== settings.layers || s.mixed !== settings.mixed;
    const retune = tuneKey(s) !== tuneKey(settings);
    settings = s;
    if (!reset && !s.mixed) masses = newMasses();
    if (retune) stats.k = null;
    if (reset) restart(true);
    else {
      requestStats();
      queued = null;  // replan the next case with the new settings
    }
    $('note').textContent = reset ? '' : 'New settings from the next case';
  });

  // --- Statistics (second worker). ---
  function onStats(m) {
    if (m.type === 'tuned') {
      stats.k = m.k;
      $('fixed-sub').textContent = `${pct(m.k)} of max accel.`;
      $('fixed-sub').title = `Joint acceleration and jerk limits at ${pct(m.k)} of the robot's, tuned in ${(m.ms / 1000).toFixed(1)} s`;
      $('stats-state').textContent = 'Planning every case…';
      if (current && !current.plans.fixed) queued = null;
    } else if (m.type === 'placement') {
      stats.placements[m.index] = m;
      showStats();
    } else if (m.type === 'mass') {
      stats.masses[m.mass] = m.cycleTime;
      showStats();
    } else if (m.type === 'error') {
      $('stats-state').textContent = m.message;
    }
  }
  let statsRequest = null;
  function requestStats() {
    stats.placements = [];
    stats.masses = [];
    $('stats-state').textContent = stats.k ? 'Planning every case…' : 'Tuning fixed limits…';
    showStats();
    const k = stats.k ?? undefined;
    const req = statsWorker.call({ type: 'stats', settings, k, masses: settings.mixed ? masses : undefined });
    statsRequest = req;
    req.then(() => { if (statsRequest === req) $('stats-state').textContent = `${pallet.length} cases`; }, () => {});
  }
  function showStats() {
    const done = stats.placements.filter(Boolean);
    const mean = (key) => done.reduce((a, p) => a + p[key].cycleTime, 0) / done.length;
    $('cpm-torque').textContent = done.length ? (60 / mean('torque')).toFixed(1) : '–';
    $('cpm-fixed').textContent = done.length ? (60 / mean('fixed')).toFixed(1) : '–';
    // Mean cycle time per layer.
    const el = $('layers');
    el.innerHTML = '';
    const rows = [];
    for (let k = 0; k < settings.layers; ++k) {
      const L = done.filter((p) => p.layer === k);
      if (!L.length) continue;
      const m = (key) => L.reduce((a, p) => a + p[key].cycleTime, 0) / L.length;
      rows.push({ k, torque: m('torque'), fixed: m('fixed') });
    }
    const top = Math.max(1, ...rows.map((r) => r.fixed), ...rows.map((r) => r.torque));
    for (const r of rows.reverse()) {
      const row = document.createElement('div');
      row.className = 'layer-row';
      row.innerHTML = `<span>Layer ${r.k + 1}</span><div><i class="m-torque" style="width:${100 * r.torque / top}%"></i>` +
        `<i class="m-fixed" style="width:${100 * r.fixed / top}%"></i></div>` +
        `<b>${r.torque.toFixed(2)} s<br><small>${r.fixed.toFixed(2)} s</small></b>`;
      el.append(row);
    }
    const ms = [];
    for (let m = MASS_RANGE[0]; m <= MASS_RANGE[1]; ++m) ms.push(m);
    plots.setMass({
      m: ms, torque: ms.map((m) => (stats.masses[m] ? 60 / stats.masses[m] : null)),
      fixed: done.length ? 60 / mean('fixed') : null, current: current?.mass ?? masses[index],
    });
  }

  // --- Planning the next case. ---
  function request(i) {
    const s = { ...settings, mass: masses[i] };
    return player.call({ type: 'cycle', index: i, settings: s, k: stats.k ?? undefined })
      .then((m) => ({ index: i, mass: s.mass, profile: m.profiles, key: planKey(settings), k: stats.k }));
  }

  // A new pallet. Its statistics change with its case masses when they are mixed.
  function restart(withStats = settings.mixed) {
    protectiveStop(false);
    clearPallet();
    pallet = placements(settings.pattern, settings.layers);
    masses = newMasses();
    index = 0;
    current = null;
    queued = null;
    t = 0;
    if (withStats) requestStats();
  }

  const toolPath = (move) => {
    const pts = [];
    for (let i = 0; i < move.t.length; i += 5) pts.push([move.tool[12 * i], move.tool[12 * i + 1], move.tool[12 * i + 2]]);
    return pts;
  };

  // Start the next cycle when its plan is ready.
  let starting = false;
  async function startNext() {
    if (starting) return;
    starting = true;
    try {
      if (!queued) queued = request(index);
      const want = index;
      const plan = await queued;
      if (plan.index !== want || plan.mass !== masses[want] || plan.key !== planKey(settings) ||
        (!plan.profile.fixed && stats.k)) {
        queued = null;
        return;
      }
      if (nextMode) { mode = nextMode; nextMode = null; }
      if (mode === 'fixed' && !plan.profile.fixed) { status('Tuning the fixed limits…'); queued = null; return; }
      const profile = plan.profile[mode];
      profile.tDrop = mode === 'max' ? dropTime(profile) : null;
      current = { index: want, mass: plan.mass, plan, plans: plan.profile, profile, tl: timeline(profile), mode };
      t = 0;
      $('note').textContent = '';
      held = incoming ?? takeCase();
      incoming = null;
      held.visible = true;
      view.setCaseMass(held, current.mass);
      showStats();  // the current mass on the mass chart
      plots.setCycle(plotData(profile));
      compare(plan.profile);
      view.setPath(toolPath(profile.carry), toolPath(profile.ret));
      $('duration').textContent = current.tl.end.toFixed(2);
      $('place-mark').hidden = false;
      $('place-mark').style.left = (100 * current.tl.t2 / current.tl.end) + '%';
      // Plan the case after this one while this one plays.
      const next = index + 1 < pallet.length ? index + 1 : 0;
      queued = request(next);
    } catch (err) {
      status(err.message, true);
      console.error(err);
      queued = null;
    } finally {
      starting = false;
    }
  }

  function compare(plans) {
    for (const m of MODES) {
      const p = plans[m];
      $('cycle-' + m).textContent = p ? p.cycleTime.toFixed(2) + ' s' : '–';
      const tp = p ? Math.max(p.carry.torquePeak, p.ret.torquePeak) : null;
      $('torque-' + m).textContent = p ? pct(tp) : '–';
      $('torque-' + m).classList.toggle('over', tp > 1.005);
      $('grip-' + m).textContent = p ? pct(p.carry.gripPeak) : '–';
      $('grip-' + m).classList.toggle('over', p && p.carry.gripPeak > 1.005);
    }
    insight();
  }
  function insight() {
    const plans = current?.plans;
    const show = nextMode ?? mode;
    if (!plans) return;
    const tq = plans.torque, fx = plans.fixed, mx = plans.max;
    let html;
    if (show === 'torque') {
      html = fx ? `This ${current.mass} kg case takes <b>${tq.cycleTime.toFixed(2)} s</b>, ` +
        `${(fx.cycleTime - tq.cycleTime).toFixed(2)} s less than with fixed limits, within the motor torques and the cup forces.`
        : `This ${current.mass} kg case takes <b>${tq.cycleTime.toFixed(2)} s</b> within the motor torques and the cup forces.`;
    } else if (show === 'fixed') {
      html = `Fixed limits are tuned for a ${MASS_RANGE[1]} kg case at the worst placement, so every case takes ` +
        (fx ? `about as long: <b>${fx.cycleTime.toFixed(2)} s</b> here.` : 'as long.');
    } else {
      const over = Math.max(mx.carry.torquePeak, mx.ret.torquePeak);
      html = mx.carry.gripPeak > 1 ? `At the robot's fastest limits the cups see <b>${pct(mx.carry.gripPeak)}</b> of their limit: the case falls.`
        : over > 1 ? `At the robot's fastest limits a joint needs <b>${pct(over)}</b> of its rated torque.`
          : 'This case is light enough for the robot’s fastest limits.';
    }
    $('insight').innerHTML = html;
  }

  // --- Playback. ---
  let last = performance.now();
  const shown = { time: -1 };
  function frame(now) {
    const real = Math.min(0.1, (now - last) / 1000), dt = real * playback;
    last = now;
    if (!paused) {
      if (stopLeft > 0) {
        // Stopped: the robot holds still in real time, whatever the playback speed.
        stopLeft -= real;
        if (stopLeft <= 0) protectiveStop(false);
      } else advance(dt);
    }
    for (const d of [...dropped]) fall(d, paused ? 0 : dt);
    view.render();
    requestAnimationFrame(frame);
  }

  let holdUntil = 0;
  function advance(dt) {
    if (holdUntil) {
      if (performance.now() < holdUntil) return;
      holdUntil = 0;
      restart();
    }
    if (!current) {
      status(stats.k == null && (nextMode ?? mode) === 'fixed' ? 'Tuning the fixed limits…' : 'Planning…');
      startNext();
      return;
    }
    if (current.recovery) { recoveryStep(dt); return; }
    t += dt;
    const { tl, profile } = current;
    const p = pallet[current.index];
    let tcp, loads = null;
    if (t < tl.t1) {
      view.setActivePath('carry');
      tcp = pose(profile.carry, 0);
      setState('Vacuum on', p);
      loads = cupsAt(profile.carry, 0, Math.min(1, t / tl.t1));
    } else if (t < tl.t2) {
      view.setActivePath('carry');
      tcp = pose(profile.carry, t - tl.t1);
      setState('Carrying', p);
      loads = cupsAt(profile.carry, t - tl.t1, 1);
      if (held && profile.tDrop != null && t - tl.t1 >= profile.tDrop) {
        release(profile.carry, t - tl.t1);
        recover();
        return;
      }
    } else if (t < tl.t3) {
      view.setActivePath('none');
      tcp = pose(profile.carry, profile.carry.duration);
      setState('Placing', p);
    } else if (t < tl.end) {
      view.setActivePath('ret');
      if (held) { placed.push(held); caseBoxes.push(caseBox(pallet[current.index])); held = null; }
      tcp = pose(profile.ret, t - tl.t3);
      setState('Returning', p);
    } else {
      if (held) { placed.push(held); caseBoxes.push(caseBox(pallet[current.index])); held = null; }
      finishCycle();
      return;
    }
    if (held) setCaseOnTool(held, tcp);
    view.robot.setCupLoad(loads);
    // The next case comes in on the belt during the return.
    const u = Math.max(0, Math.min(1, (t - tl.t3) / Math.max(0.5, tl.end - tl.t3)));
    if (t >= tl.t3) {
      if (!incoming) {
        incoming = takeCase();
        incoming.visible = true;
        view.setCaseMass(incoming, masses[(current.index + 1) % pallet.length]);
      }
      setCaseOnBelt(incoming, BELT_START + u * (PICK_TOP[0] - BELT_START));
      view.belt.offset.x = -u * (PICK_TOP[0] - BELT_START) / 0.25;
    }
    plots.setTime(t);
    $('elapsed').style.width = (100 * Math.min(1, t / tl.end)) + '%';
    if (Math.abs(t - shown.time) > 0.02) { $('time').textContent = Math.min(t, tl.end).toFixed(2); shown.time = t; }
  }

  function pose(move, tm) {
    configAt(move, tm, q);
    return view.robot.setConfiguration(q);
  }
  function cupsAt(move, tm, scale) {
    const [i] = sampleAt(move, tm);
    const n = GRIPPER.cups.length;
    return Array.from({ length: n }, (_, c) => scale * move.cupLoad[i * n + c]);
  }
  function setState(label, p) {
    $('state').textContent = MODE_NAMES[current.mode];
    $('case-num').textContent = `Case ${p.index + 1} of ${pallet.length} · layer ${p.layer + 1}`;
    const dropNote = dropCount ? ` · ${dropCount} dropped` : '';
    status(`${label} · ${current.mass} kg${current.mass > RATED_PAYLOAD ? ' (over rated payload)' : ''}${dropNote}`);
  }

  // The case falls off the cups: ballistic, with the tool's velocity, until
  // it lands on the floor or on a box of the cell (conveyor, pallet, cases).
  // Running into the side of a box stops it moving sideways. A case that
  // lands anywhere but the floor slides off onto the floor (slideOff), so
  // the robot and the next cases do not run into it.
  function release(move, tm) {
    const [i] = sampleAt(move, tm);
    const v = new THREE.Vector3(move.tool[12 * i + 3], move.tool[12 * i + 4], move.tool[12 * i + 5]);
    const m = held;
    held = null;
    const pos = new THREE.Vector3(), quat = new THREE.Quaternion(), scale = new THREE.Vector3();
    m.matrix.decompose(pos, quat, scale);
    m.matrixAutoUpdate = true;
    m.position.copy(pos);
    m.quaternion.copy(quat);
    dropped.push({ mesh: m, v, w: new THREE.Vector3((Math.random() - 0.5) * 6, (Math.random() - 0.5) * 6, 0), rest: false });
    dropCount++;
    protectiveStop(true);
    $('state').textContent = 'Protective stop';
    status(`Stopped · the case fell · ${dropCount} dropped`, true);
    $('note').textContent = `The case fell at ${tm.toFixed(2)} s: a cup reached ${pct(Math.max(move.pull[i], move.shear[i]))} of its limit`;
  }
  const fallBoxes = () => [...cellBoxes(), ...caseBoxes];
  const R = new THREE.Matrix4();
  // Half sizes of the case along the world axes, as it is turned now.
  function halfSizes(mesh) {
    R.makeRotationFromEuler(mesh.rotation);
    const e = R.elements, h = CASE.size.map((v) => v / 2);
    return [0, 1, 2].map((r) => Math.abs(e[r]) * h[0] + Math.abs(e[r + 4]) * h[1] + Math.abs(e[r + 8]) * h[2]);
  }
  function fall(d, dt) {
    if (!dt) return;
    const p = d.mesh.position;
    if (d.rest) {
      if (d.raised) slideOff(d, dt);
      return;
    }
    const boxes = fallBoxes();
    let [hx, hy, hz] = halfSizes(d.mesh);
    // Sideways, unless a box is in the way at this height.
    const x = p.x + d.v.x * dt, y = p.y + d.v.y * dt;
    if (blockedSideways(boxes, x, y, hx, hy, p.z - hz + 0.005, p.z + hz)) d.v.x = d.v.y = 0;
    else { p.x = x; p.y = y; }
    // Down, onto whatever is under it.
    const support = supportHeight(boxes, p.x, p.y, hx, hy, p.z - hz + 0.005);
    d.v.z -= 9.81 * dt;
    p.z += d.v.z * dt;
    d.mesh.rotation.x += d.w.x * dt;
    d.mesh.rotation.y += d.w.y * dt;
    [hx, hy, hz] = halfSizes(d.mesh);
    if (p.z - hz <= support) {
      d.mesh.rotation.set(Math.PI / 2 * Math.round(d.mesh.rotation.x / (Math.PI / 2)), Math.PI / 2 * Math.round(d.mesh.rotation.y / (Math.PI / 2)), d.mesh.rotation.z);
      [hx, hy, hz] = halfSizes(d.mesh);
      p.z = support + hz;
      d.rest = true;
      d.raised = support > 0;
      d.restTime = 0;
      d.slide = null;
      if (!d.raised) caseBoxes.push({ name: 'dropped case', min: [p.x - hx, p.y - hy, 0], max: [p.x + hx, p.y + hy, 2 * hz] });
    }
  }

  // A case that landed on the conveyor, the pallet or the stack slides off
  // the nearest edge and tumbles to the floor. If something higher is in the
  // way both ways, it is cleared away instead (it shrinks away).
  const SLIDE_SPEED = 0.8;  // m/s
  function slideOff(d, dt) {
    const p = d.mesh.position;
    const boxes = fallBoxes();
    const [hx, hy, hz] = halfSizes(d.mesh);
    const bottom = p.z - hz;
    if (!d.slide) {
      const under = boxes.filter((b) => Math.abs(b.max[2] - bottom) < 0.01 &&
        p.x + hx > b.min[0] && p.x - hx < b.max[0] && p.y + hy > b.min[1] && p.y - hy < b.max[1]);
      const b = under[0];
      const edges = b ? [[p.x - b.min[0], -1, 0], [b.max[0] - p.x, 1, 0], [p.y - b.min[1], 0, -1], [b.max[1] - p.y, 0, 1]]
        : [[0, 1, 0]];
      const [, dx, dy] = edges.reduce((a, e) => (e[0] < a[0] ? e : a));
      d.slide = [dx, dy];
      d.tries = 0;
    }
    const x = p.x + d.slide[0] * SLIDE_SPEED * dt, y = p.y + d.slide[1] * SLIDE_SPEED * dt;
    // Low lips (the conveyor rails) do not stop it.
    if (blockedSideways(boxes, x, y, hx, hy, bottom + 0.03, p.z + hz)) {
      if (d.tries++ === 0) { d.slide = [-d.slide[0], -d.slide[1]]; return; }
      d.restTime += dt;
      const k = Math.max(0, 1 - d.restTime / 0.3);
      d.mesh.scale.setScalar(Math.max(1e-3, k));
      if (k === 0) {
        d.mesh.visible = false;
        d.mesh.scale.setScalar(1);
        casePool.push(d.mesh);
        dropped.splice(dropped.indexOf(d), 1);
      }
      return;
    }
    p.x = x;
    p.y = y;
    if (supportHeight(boxes, p.x, p.y, hx, hy, bottom + 0.005) < bottom - 0.005) {
      // Off the edge: it falls, tipping over that edge.
      d.rest = false;
      d.v.set(d.slide[0] * SLIDE_SPEED, d.slide[1] * SLIDE_SPEED, 0);
      d.w.set(-d.slide[1] * 5, d.slide[0] * 5, 0);
    }
  }

  // After a dropped case (protective stop): plan the way from here to the
  // home pose and down to the pick, play it once the stop is over, then try
  // the same placement again with the next case.
  function recover() {
    const r = current.recovery = { plan: null, t: 0, error: null };
    view.robot.setCupLoad(null);
    const s = settings;
    player.call({ type: 'recover', q: q.slice(), index: current.index, settings: s })
      .then((m) => { r.plan = m.recovery; }, (err) => { r.error = err; });
    // The same placement comes next, with a new case: a new random mass
    // when the weights are mixed (then it is planned again).
    if (settings.mixed) {
      masses[current.index] = current.mass = randomMass();
      queued = request(current.index);
    } else queued = Promise.resolve(current.plan);
  }
  const HOME_DWELL = 0.4;  // s, at the home pose
  function recoveryStep(dt) {
    const r = current.recovery;
    if (r.error) {
      status(String(r.error.message || r.error), true);
      index = current.index;
      current = null;
      return;
    }
    if (!r.plan) { status('Planning the way home…'); return; }
    if (r.t === 0) view.setPath(toolPath(r.plan.home), toolPath(r.plan.approach));
    r.t += dt;
    const { home, approach } = r.plan;
    const t1 = home.duration, t2 = t1 + HOME_DWELL, end = t2 + approach.duration;
    const p = pallet[current.index];
    if (r.t < t1) { view.setActivePath('carry'); pose(home, r.t); setState('Going home', p); }
    else if (r.t < t2) { view.setActivePath('none'); pose(home, t1); setState('Home', p); }
    else if (r.t < end) { view.setActivePath('ret'); pose(approach, r.t - t2); setState('Picking the next case', p); }
    else {
      pose(approach, approach.duration);
      index = current.index;  // the slot is still empty
      current = null;
      return;
    }
    // The next case comes in on the belt meanwhile.
    const u = Math.min(1, r.t / Math.max(0.5, end));
    if (!incoming) {
      incoming = takeCase();
      incoming.visible = true;
      view.setCaseMass(incoming, masses[current.index]);
    }
    setCaseOnBelt(incoming, BELT_START + u * (PICK_TOP[0] - BELT_START));
    view.belt.offset.x = -u * (PICK_TOP[0] - BELT_START) / 0.25;
  }

  function finishCycle() {
    index = current.index + 1;
    current = null;
    if (index >= pallet.length) {
      // Full pallet: show it a moment, then start a new one.
      holdUntil = performance.now() + 2000;
      status(`Pallet done · ${placed.length} cases${dropCount ? `, ${dropCount} dropped` : ''}`);
    }
  }

  restart(true);
  view.robot.setConfiguration([-0.83, -1.0, 1.9, -2.47, -Math.PI / 2, 0]);
  requestAnimationFrame(frame);
}

main().catch((err) => {
  console.error(err);
  status(err.message, true);
});
