// Bin-picking demo: physics picks the next item, the worker plans the cycle
// (VAMP + vegam), the main thread plays it back and plots it.
import * as THREE from 'three';
import { createScene, toMatrix4 } from './scene.js';
import { createPhysics } from './physics.js';
import { createPlots } from './plots.js';
import { DEFAULT_SETTINGS } from './planner-core.js';
import { TOTES, TOTE, HOME } from './cell.js';
import { tcpPose, DOF } from './kinematics.js';
import { matchingTime, measure, GRASP_DWELL, MODES, sampleIndex } from './motion.js';

const ITEMS_PER_BATCH = 9;

const $ = (id) => document.getElementById(id);
const status = (msg, error = false) => {
  $('status').textContent = msg;
  $('status').classList.toggle('error', error);
};

// ---------------------------------------------------------------------------
// Settings from the panel.

function readSettings() {
  const s = structuredClone(DEFAULT_SETTINGS);
  for (const k of ['topDown', 'blend', 'flyBy', 'jointVelocity', 'jointAcceleration', 'jointJerk']) s[k] = $(k).checked;
  for (const k of ['tolerance', 'speed', 'carryJerkScale']) s[k] = Number($(k).value);
  s.transfer = $('transfer').value;
  for (const k of ['carryTcpSpeed', 'carryTcpAcceleration', 'carryTcpJerk', 'linearSpeed', 'releaseSpeed']) {
    s[k] = { on: $(`${k}-on`).checked, limit: Math.max(Number($(k).min), Number($(k).value)) };
  }
  return s;
}

function bindPanel(onChange) {
  let timer = null;
  const changed = () => {
    for (const el of document.querySelectorAll('label.slider')) {
      const input = el.querySelector('input'), out = el.querySelector('output');
      out.textContent = input.id === 'tolerance' ? Number(input.value).toFixed(2) + ' rad'
        : Math.round(input.value * 100) + '%';
    }
    for (const k of ['carryTcpSpeed', 'carryTcpAcceleration', 'carryTcpJerk', 'linearSpeed', 'releaseSpeed']) $(k).disabled = !$(`${k}-on`).checked;
    $('flyBy').disabled = !$('blend').checked;
    $('releaseSpeed-on').disabled = !$('blend').checked || !$('flyBy').checked;
    $('releaseSpeed').disabled ||= $('releaseSpeed-on').disabled;
    $('carryJerkScale').disabled = !$('jointJerk').checked;
    clearTimeout(timer);
    timer = setTimeout(onChange, 250);
  };
  for (const el of document.querySelectorAll('#panel input, #panel select')) el.addEventListener('input', changed);
  $('settings').onsubmit = e => e.preventDefault();
  $('settings').onreset = () => queueMicrotask(changed);
  changed();
  clearTimeout(timer);
}

// ---------------------------------------------------------------------------
// Worker.

function createWorker() {
  const worker = new Worker(new URL('./planner-worker.js', import.meta.url), { type: 'module' });
  let nextId = 1;
  const pending = new Map();
  let readyResolve, readyReject;
  const ready = new Promise((res, rej) => { readyResolve = res; readyReject = rej; });
  worker.onmessage = (e) => {
    const m = e.data;
    if (m.type === 'ready') return readyResolve(m);
    if (m.type === 'error' && m.id == null) return readyReject(new Error(m.message));
    const p = pending.get(m.id);
    if (!p) return;
    pending.delete(m.id);
    if (m.type === 'error') p.reject(new Error(m.message));
    else p.resolve(m);
  };
  worker.onerror = e => {
    const error = new Error(e.message || 'worker failed to load');
    readyReject(error);
    for (const p of pending.values()) p.reject(error);
    pending.clear();
  };
  worker.postMessage({ type: 'init' });
  const call = (msg) => new Promise((resolve, reject) => {
    const id = nextId++;
    pending.set(id, { resolve, reject });
    worker.postMessage({ ...msg, id });
  });
  return {
    ready,
    plan: (req, settings) => call({ type: 'plan', req, settings }),
    retime: (geom, settings) => call({ type: 'retime', geom, settings }),
  };
}

// ---------------------------------------------------------------------------
// Trajectory helpers.

function prepare(msg, settings) {
  for (const mode of MODES) {
    const traj = msg.profiles[mode];
    Object.assign(traj, measure(traj), { geom: msg.geom, mode, settings });
    traj.zones = zones(traj);
  }
  return msg.profiles;
}

function zones(traj) {
  // Bands for the plots.
  const bands = [];
  const n = traj.t.length;
  for (const kind of ['carry', 'linear']) {
    let start = null;
    for (let i = 0; i <= n; ++i) {
      const on = i < n && traj.geom.labels[traj.seg[i]]?.[kind];
      if (on && start == null) start = traj.t[i];
      if (!on && start != null) { bands.push({ kind, t0: start, t1: traj.t[i - 1] }); start = null; }
    }
  }
  return { bands, tRelease: traj.tRelease };
}

function configAt(traj, t, out = new Array(DOF)) {
  const [i, w] = sampleIndex(traj.t, t);
  const j = Math.min(i + 1, traj.t.length - 1);
  for (let k = 0; k < DOF; ++k) out[k] = traj.q[i * DOF + k] * (1 - w) + traj.q[j * DOF + k] * w;
  return out;
}

function compare(profiles, target) {
  const { vegam: v, toppra: b } = profiles;
  const carrying = v.tRelease != null;
  $('peak-label').textContent = carrying ? 'Peak carry jerk' : 'Peak tool jerk';
  for (const mode of MODES) {
    const tr = profiles[mode];
    $('bar-' + mode).style.width = 100 * tr.peak / Math.max(1e-9, v.peak, b.peak) + '%';
    $('peak-' + mode).textContent = tr.peak.toLocaleString('en-US', { maximumFractionDigits: 1 });
    $('time-' + mode).textContent = tr.duration.toFixed(2) + ' s';
    $('rate-' + mode).textContent = carrying && target ? Math.round(3600 / (tr.duration + GRASP_DWELL)) : '–';
    $('solve-' + mode).textContent = tr.vegamMs.toFixed(1) + ' ms';
  }
  const delta = b.peak ? (1 - v.peak / b.peak) * 100 : 0;
  const cost = v.duration - b.duration;
  const jerk = Math.abs(delta) < .05 ? 'similar peak jerk' :
    Math.abs(delta).toFixed(1) + '% ' + (delta > 0 ? 'lower' : 'higher') + ' peak jerk';
  $('insight').innerHTML = 'vegam has <b>' + jerk + '</b> ' +
    (carrying ? 'while carrying' : 'on approach') + ' and takes ' +
    Math.abs(cost).toFixed(2) + ' s ' + (cost >= 0 ? 'longer' : 'less') + '.';
  const st = v.geom.stats;
  document.querySelector('#modes [data-mode=vegam] small').textContent =
    v.settings.jointJerk || (carrying && v.settings.carryTcpJerk.on) ? 'Jerk-limited' : 'Jerk limits off';
  document.querySelector('#modes [data-mode=toppra] small').textContent =
    b.settings.jointAcceleration || (carrying && b.settings.carryTcpAcceleration.on) ? 'Acceleration-limited' : 'Second-order';
  $('plan-info').textContent = 'UR5 · ' + v.stops + (v.stops === 1 ? ' stop' : ' stops') +
    ' · ' + st.vias + ' waypoints · VAMP ' + st.vampMs.toFixed(0) + ' ms';
  $('plan-info').title = st.methods.join(' / ') + ' · ' + v.collisions + ' colliding samples';
}

const itemName = item => item.name.replace(/^\d+_/, '').replace(/_/g, ' ');

async function main() {
  status('Loading the robot, items and WebAssembly planners…');
  const worker = createWorker();
  const view = await createScene($('scene'));
  const physics = await createPhysics(view.scene);
  const plots = createPlots();
  const info = await worker.ready;
  console.log(`vegam ${info.vegam} ready`);

  let settings = readSettings();
  let paused = false, mode = 'vegam';
  let playback = 1;
  let simTime = 0;
  const pickTote = 'source', placeTote = 'target';
  let cycleCount = 0;

  // Execution state.
  let current = null;
  let queued = null; // planned with a snapshot of the current settings
  let preview = null;
  let waitUntil = 0;
  let phase = 'settling';  // settling | planning | moving | dwell | shipping
  let shipping = null;

  const q = HOME.slice();
  view.robot.setConfiguration(q);

  // Spheres of VAMP's collision model (main-thread VAMP, loaded on demand).
  let vampMain = null;
  $('show-spheres').addEventListener('change', async (e) => {
    view.robot.spheres.visible = e.target.checked;
    if (e.target.checked && !vampMain) {
      const { default: createVamp } = await import('../wasm/vamp/ur5_wasm.js');
      vampMain = await createVamp();
    }
  });
  $('show-path').addEventListener('change', (e) => view.showPath(e.target.checked));
  $('orbit').onclick = () => view.setCamera('orbit');
  $('overhead').onclick = () => view.setCamera('overhead');
  $('explain').onclick = () => $('method').showModal();
  for (const el of document.querySelectorAll('dialog')) {
    el.querySelector('.close').onclick = () => el.close();
    el.onclick = e => {
      const r = el.getBoundingClientRect();
      if (e.target === el && (e.clientX < r.left || e.clientX > r.right || e.clientY < r.top || e.clientY > r.bottom)) el.close();
    };
  }
  $('pause').onclick = () => {
    if (!$('zoom-reset').hidden) {
      $('zoom-reset').click();
      paused = false;
    } else paused = !paused;
    const label = paused ? 'Play' : 'Pause';
    $('pause').title = label + ' (space)';
    $('pause').setAttribute('aria-label', label);
    $('pause').querySelector('use').setAttribute('href', paused ? '#i-play' : '#i-pause');
  };
  window.addEventListener('keydown', e => {
    if (e.code === 'Space' && e.target === document.body) {
      e.preventDefault();
      $('pause').click();
    }
  });
  $('playback').onchange = e => { playback = Number(e.target.value); };
  $('refill').onclick = () => {
    view.carton.position.x = 0;
    shipping = null;
    physics.clearItems();
    unreachable.clear();
    physics.spawn(pickTote, ITEMS_PER_BATCH);
    current = null;
    queued = null;
    preview = null;
    q.splice(0, DOF, ...HOME);
    view.robot.setConfiguration(q);
    view.setPath([], [], []);
    view.setGraspMarker(null);
    plots.clear();
    for (const id of MODES) {
      $('bar-' + id).style.width = '0';
      for (const metric of ['time', 'rate', 'solve', 'peak']) $(metric + '-' + id).textContent = '–';
    }
    $('tilt').hidden = true;
    $('insight').textContent = 'Both planners follow the same path. Jerk is measured over 4 ms.';
    $('plan-info').textContent = 'UR5 · VAMP · WebAssembly';
    $('pending').textContent = '';
    $('time').textContent = $('duration').textContent = '0.00';
    $('elapsed').style.width = '0';
    $('release-mark').hidden = true;
    $('cycle-num').textContent = '';
    if (paused) $('pause').click();
    phase = 'settling';
    waitUntil = simTime + 1.0;
    status('Dropping items into the tote…');
  };

  function showProfile() {
    const { traj, profiles } = current;
    plots.update(traj, profiles[mode === 'vegam' ? 'toppra' : 'vegam'], preview?.[mode]);
    $('duration').textContent = traj.duration.toFixed(2);
    $('release-mark').hidden = traj.tRelease == null;
    $('release-mark').style.left = 100 * traj.tRelease / traj.duration + '%';
    showTime(Math.min(traj.duration, simTime - current.t0));
  }

  for (const button of document.querySelectorAll('#modes button')) {
    button.onclick = () => {
      if (mode === button.dataset.mode) return;
      mode = button.dataset.mode;
      document.body.dataset.mode = mode;
      for (const b of document.querySelectorAll('#modes button')) b.setAttribute('aria-pressed', b === button);
      view.applyTheme();
      if (!current) return;
      const next = current.profiles[mode];
      current.t0 = simTime - matchingTime(current.traj, next, simTime - current.t0);
      current.traj = next;
      showProfile();
    };
  }

  bindPanel(async () => {
    const s = settings = readSettings();
    const cur = current;
    preview = null;
    // Rebuild queued geometry too. Orientations and transfer paths cannot
    // be changed just by re-timing the old waypoints.
    if (queued) queuePlan(queued.start, queued.item, queued.topDown);
    if (!cur) { $('pending').textContent = ''; return; }
    showProfile();
    const geometryChanged = s.topDown !== cur.traj.settings.topDown || s.transfer !== cur.traj.settings.transfer;
    if (geometryChanged) {
      $('pending').textContent = 'New path settings apply to the next planned grasp.';
      return;
    }
    $('pending').textContent = 'Calculating preview…';
    try {
      const msg = await worker.retime(cur.traj.geom, s);
      if (cur !== current || settings !== s) return;
      preview = prepare(msg, s);
      showProfile();
      $('pending').textContent = 'Dashed lines preview the next settings on this path.';
    } catch (err) {
      if (cur === current && settings === s) $('pending').textContent = 'Preview failed. ' + err.message;
    }
  });

  // Drop point over the place tote (random, away from the walls).
  function dropPoint(reach) {
    const t = TOTES[placeTote];
    return [t.center[0] + (Math.random() - 0.5) * 0.14, t.center[1] + (Math.random() - 0.5) * 0.08,
      t.top + TOTE.inner[2] + reach + 0.05];
  }

  // Items the planner could not reach (skipped until the next batch).
  const unreachable = new Set();
  function chooseNext(exclude) {
    const ex = new Set([...exclude, ...unreachable]);
    // Prefer nearly level contacts for the vertical suction cup.
    let c = physics.graspCandidates(pickTote, ex, settings.topDown ? 15 : 35);
    if (!c.length && !settings.topDown) c = physics.graspCandidates(pickTote, ex, 60);
    return c;
  }

  // Plans may resolve while paused. Only consume the winning result in
  // update(), so an inspection freezes the entire simulation and its data.
  function queuePlan(start, item, topDown) {
    const s = settings;
    const job = queued = { start, item, topDown, ready: false, result: null };
    const candidates = chooseNext(item ? new Set([item]) : new Set());
    async function plan() {
      for (let i = 0; i < 4 && job === queued; ++i) {
        const target = candidates[i] ?? null;
        if (!item && !target) break;
        const req = {
          qStart: start,
          carry: item ? { height: physics.itemReach(item), topDown } : null,
          drop: item ? dropPoint(physics.itemReach(item)) : null,
          next: target ? { point: target.point, normal: target.normal } : null,
        };
        try {
          const msg = await worker.plan(req, s);
          if (queued !== job) return;
          job.result = { profiles: prepare(msg, s), target, holding: item };
          break;
        } catch (err) {
          if (queued !== job) return;
          console.warn('Planning failed, retrying', err.message);
          if (target && /pre-grasp|approach/.test(err.message)) unreachable.add(target.item);
          if (!target && i > 1) break;
        }
      }
      job.ready = true;
    }
    plan();
  }

  function showPiecePath(traj, pieceIdx) {
    const pts = [], carry = [];
    const T = traj.tool;
    const pArr = traj.piece;
    const iStart = pArr ? pArr.indexOf(pieceIdx) : 0;
    const iEnd = pArr ? pArr.lastIndexOf(pieceIdx) : traj.t.length - 1;
    const lo = Math.max(0, iStart), hi = iEnd >= lo ? iEnd : traj.t.length - 1;
    for (let i = lo; i <= hi; i += 2) {
      const v = new THREE.Vector3(T[12 * i], T[12 * i + 1], T[12 * i + 2]);
      pts.push(v);
      if (traj.geom.labels[traj.seg[i]]?.carry) carry.push(v);
    }
    if ((hi - lo) % 2 !== 0) {
      const v = new THREE.Vector3(T[12 * hi], T[12 * hi + 1], T[12 * hi + 2]);
      pts.push(v);
      if (traj.geom.labels[traj.seg[hi]]?.carry) carry.push(v);
    }
    const c0 = traj.cuts ? traj.cuts[pieceIdx] : 0;
    const c1 = traj.cuts ? traj.cuts[pieceIdx + 1] : traj.geom.waypoints.length - 1;
    const keys = traj.geom.keys.filter((k) => k >= c0 && k <= c1).map((k) => {
      const P = tcpPose(traj.geom.waypoints[k]);
      return new THREE.Vector3(P[3], P[7], P[11]);
    });
    view.setPath(pts, carry, keys);
  }

  function begin(p) {
    current = { ...p, traj: p.profiles[mode], t0: simTime, released: !p.holding, pieceIdx: 0 };
    const { traj } = current;
    preview = null;
    $('pending').textContent = '';
    $('cycle-num').textContent = 'Cycle ' + String(++cycleCount).padStart(2, '0');
    showPiecePath(traj, 0);
    view.setGraspMarker(p.target?.point, p.target?.normal);
    compare(p.profiles, p.target);
    showProfile();
    // Plan the next cycle right away. Its initial grasp orientation is
    // fixed by the terminal pose of this one, even if settings change.
    if (p.target) queuePlan(Array.from(traj.q.slice(-DOF)), p.target.item, traj.settings.topDown);
  }

  function showTime(t) {
    const { traj, holding, target } = current;
    plots.setTime(t);
    $('time').textContent = t.toFixed(2);
    $('elapsed').style.width = 100 * t / traj.duration + '%';
    const [i] = sampleIndex(traj.t, t);
    const pIdx = traj.piece ? traj.piece[i] : 0;
    if (pIdx !== current.pieceIdx) {
      current.pieceIdx = pIdx;
      showPiecePath(traj, pIdx);
    }
    const l = traj.geom.labels[traj.seg[i]];
    let label;
    $('tilt').hidden = !holding || t >= traj.tRelease;
    if (!$('tilt').hidden) {
      const degrees = Math.acos(Math.min(1, Math.max(-1, -tcpM.elements[10]))) * 180 / Math.PI;
      $('tilt').textContent = 'Tool tilt ' + degrees.toFixed(1) + '°';
      label = (l.linear ? 'Lifting ' : 'Carrying ') + itemName(holding);
    } else if (target) {
      label = (t >= traj.duration ? 'Gripping ' : l.linear ? 'Approaching ' : 'Moving to ') + itemName(target.item);
    } else label = 'Returning home';
    if ($('status').textContent !== label) status(label);
  }

  const tcpM = new THREE.Matrix4();
  function update() {
    if (phase === 'settling') {
      // Wait for the items to come to rest (at most 4 s).
      if (simTime >= waitUntil && (physics.settled(pickTote) || simTime > waitUntil + 4)) {
        const cands = chooseNext(new Set());
        if (!cands.length) {
          // Tote done: ship the carton, bring an empty one, refill the tote.
          // (Items the cup cannot reach stay in the tote.)
          shipping = { t0: simTime, items: physics.itemsIn(placeTote) };
          shipping.items.forEach(physics.freeze);
          phase = 'shipping';
          status('Tote done: the carton ships, a new one arrives.');
          view.setPath([], [], []);
          return;
        }
        phase = 'planning';
        status('Planning the first pick…');
        queuePlan(q.slice(), null, false);
      }
      return;
    }
    if (phase === 'shipping') {
      const SHIP = 1.6;  // s each way
      const u = (simTime - shipping.t0) / SHIP;
      const ease = (x) => x * x * (3 - 2 * x);
      let dx;
      if (u < 1) dx = 2.6 * ease(u);
      else if (u < 2) dx = -2.6 * (1 - ease(u - 1));
      else dx = 0;
      view.carton.position.x = dx;
      if (u < 1) shipping.items.forEach((it) => physics.shift(it, dx));
      else if (shipping.items) {
        // Retire the whole batch, including any items that fell outside.
        physics.clearItems();
        shipping.items = null;
        unreachable.clear();
        physics.spawn(pickTote, ITEMS_PER_BATCH);
      }
      if (u >= 2) {
        phase = 'settling';
        waitUntil = simTime + 1.0;
        status('New items in the tote.');
      }
      return;
    }
    if (phase === 'planning') {
      if (!queued?.ready) return;
      const { result, item } = queued;
      queued = null;
      if (!result) {
        if (item) {
          physics.release(item, [0, 0, 0]);
          unreachable.add(item);
          status('Retrying the pick…', true);
        } else {
          physics.clearItems();
          unreachable.clear();
          physics.spawn(pickTote, ITEMS_PER_BATCH);
          status('No reachable item. Dropping a new batch…', true);
        }
        current = null;
        phase = 'settling';
        waitUntil = simTime + 1;
        return;
      }
      begin(result);
      phase = 'moving';
      return;
    }

    if (phase === 'moving' && current) {
      const t = simTime - current.t0;
      const tr = current.traj;
      configAt(tr, Math.min(t, tr.duration), q);
      view.robot.setConfiguration(q);
      toMatrix4(tcpPose(q), tcpM);
      if (current.holding && !current.released) {
        if (tr.tRelease != null && t >= tr.tRelease) {
          const [i] = sampleIndex(tr.t, tr.tRelease);
          const v = [tr.tool[12 * i + 3], tr.tool[12 * i + 4], tr.tool[12 * i + 5]];
          physics.release(current.holding, v);
          current.released = true;
        } else {
          physics.carry(current.holding, tcpM);
        }
      }
      showTime(Math.min(t, tr.duration));
      if (t >= tr.duration) {
        if (current.target && !physics.stillThere(current.target)) {
          // The item moved since it was chosen (a neighbour was picked): look again.
          queued = null;
          current = null;
          status('The item moved before the grasp: re-planning from here.');
          phase = 'settling';
          waitUntil = simTime + 0.2;
        } else if (current.target) {
          physics.attach(current.target.item, tcpM);
          view.setGraspMarker(null);
          phase = 'dwell';
          waitUntil = simTime + GRASP_DWELL;
        } else {
          // Home: swap totes if the pick tote is empty, or wait for items.
          current = null;
          phase = 'settling';
          waitUntil = simTime + 0.5;
        }
      }
      return;
    }
    if (phase === 'dwell') {
      if (current?.target) physics.carry(current.target.item, tcpM);
      if (simTime >= waitUntil) phase = queued ? 'planning' : 'settling';
    }
  }

  physics.spawn(pickTote, ITEMS_PER_BATCH);
  waitUntil = 1.0;
  status('Dropping items into the tote…');

  let last = performance.now();
  function frame(now) {
    const wall = Math.min(0.05, (now - last) / 1000);
    last = now;
    const inspecting = plots.inspecting() || $('method').open;
    const state = inspecting ? 'Inspecting' : paused ? 'Paused' : 'Live';
    if ($('state').textContent !== state) $('state').textContent = state;
    if (!paused && !inspecting) {
      const dt = wall * playback;
      simTime += dt;
      update();
      physics.step(dt);
    }
    if (view.robot.spheres.visible && vampMain) {
      const v = new vampMain.VectorFloat();
      for (const x of q) v.push_back(x);
      const fk = vampMain.forward_kinematics(v);
      const arr = (a) => Array.from({ length: a.size() }, (_, i) => a.get(i));
      view.robot.setSpheres({ x: arr(fk.x), y: arr(fk.y), z: arr(fk.z), r: arr(fk.r) });
      v.delete(); fk.delete();
    }
    view.render();
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
}

main().catch((err) => {
  console.error(err);
  status(`Error: ${err.message}`, true);
});
