// Bin-picking demo: physics picks the next item, the worker plans the cycle
// (VAMP + vegam), the main thread plays it back and plots it.
import * as THREE from 'three';
import { createScene, toMatrix4 } from './scene.js';
import { createPhysics } from './physics.js';
import { createPlots } from './plots.js';
import { DEFAULT_SETTINGS } from './planner-core.js';
import { TOTES, TOTE, HOME } from './cell.js';
import { tcpPose, DOF } from './kinematics.js';

const GRASP_DWELL = 0.15;  // s, suction cup sealing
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
  for (const k of ['blend', 'flyBy', 'jointVelocity', 'jointAcceleration', 'jointJerk']) s[k] = $(k).checked;
  for (const k of ['tolerance', 'speed', 'carryJerkScale']) s[k] = Number($(k).value);
  s.transfer = $('transfer').value;
  for (const k of ['carryTcpSpeed', 'carryTcpAcceleration', 'carryTcpJerk', 'linearSpeed', 'releaseSpeed']) {
    s[k] = { on: $(`${k}-on`).checked, limit: Math.max(0.01, Number($(k).value)) };
  }
  return s;
}

function bindPanel(onChange) {
  let timer = null;
  const changed = () => {
    for (const el of document.querySelectorAll('label.slider')) {
      const input = el.querySelector('input'), out = el.querySelector('output');
      out.textContent = Number(input.value).toFixed(2);
    }
    for (const k of ['carryTcpSpeed', 'carryTcpAcceleration', 'carryTcpJerk', 'linearSpeed', 'releaseSpeed']) $(k).disabled = !$(`${k}-on`).checked;
    $('flyBy').disabled = !$('blend').checked;
    $('releaseSpeed-on').disabled = !$('blend').checked || !$('flyBy').checked;
    $('carryJerkScale').disabled = !$('jointJerk').checked;
    clearTimeout(timer);
    timer = setTimeout(onChange, 250);
  };
  for (const el of document.querySelectorAll('#panel input, #panel select')) el.addEventListener('input', changed);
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
    const p = pending.get(m.id);
    if (!p) return;
    pending.delete(m.id);
    if (m.type === 'error') p.reject(new Error(m.message));
    else p.resolve(m);
  };
  worker.onerror = (e) => readyReject(new Error(e.message || 'worker failed to load'));
  worker.postMessage({ type: 'init' });
  const call = (msg) => new Promise((resolve, reject) => {
    const id = nextId++;
    pending.set(id, { resolve, reject });
    worker.postMessage({ ...msg, id });
  });
  return {
    ready,
    plan: (req, settings) => call({ type: 'plan', req, settings }),
    retime: (geomId, settings) => call({ type: 'retime', geomId, settings }),
  };
}

// ---------------------------------------------------------------------------
// Trajectory helpers.

function prepare(msg, settings) {
  const traj = msg.traj;
  traj.geomId = msg.geomId ?? msg.id;
  traj.geom = msg.geom;
  traj.settings = settings;
  // Bands for the plots.
  const bands = [];
  const n = traj.t.length;
  for (const kind of ['carry', 'linear']) {
    let start = null;
    for (let i = 0; i <= n; ++i) {
      const on = i < n && msg.geom.labels[traj.seg[i]]?.[kind];
      if (on && start == null) start = traj.t[i];
      if (!on && start != null) { bands.push({ kind, t0: start, t1: traj.t[i - 1] }); start = null; }
    }
  }
  traj.zones = { bands, tRelease: traj.tRelease };
  return traj;
}

function sampleIndex(traj, t) {
  const ts = traj.t;
  if (t <= ts[0]) return [0, 0];
  if (t >= ts[ts.length - 1]) return [ts.length - 1, 0];
  let lo = 0, hi = ts.length - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (ts[m] <= t) lo = m; else hi = m; }
  return [lo, (t - ts[lo]) / (ts[hi] - ts[lo])];
}

function configAt(traj, t, out = new Array(DOF)) {
  const [i, w] = sampleIndex(traj, t);
  const j = Math.min(i + 1, traj.t.length - 1);
  for (let k = 0; k < DOF; ++k) out[k] = traj.q[i * DOF + k] * (1 - w) + traj.q[j * DOF + k] * w;
  return out;
}

function toolLimitAt(d, traj, i) {
  const s = traj.settings;
  const l = traj.geom.labels[traj.seg[i]] || {};
  if (d === 0) {
    let v = Infinity;
    if (l.carry && s.carryTcpSpeed.on) v = Math.min(v, s.carryTcpSpeed.limit);
    if (l.linear && s.linearSpeed.on) v = Math.min(v, s.linearSpeed.limit);
    return v === Infinity ? null : v;
  }
  const c = d === 1 ? s.carryTcpAcceleration : s.carryTcpJerk;
  return l.carry && c.on ? c.limit : null;
}

function jointLimitAt(d, traj, i, j) {
  const L = traj.limits;
  if (d === 1) return L.velocity[j];
  if (d === 2) return L.acceleration[j];
  const l = traj.geom.labels[traj.seg[i]] || {};
  return L.jerk[j] * (l.carry ? traj.settings.carryJerkScale : 1);
}

// ---------------------------------------------------------------------------

async function main() {
  status('Loading the robot, items and WebAssembly planners…');
  const worker = createWorker();
  const view = await createScene($('scene'));
  const physics = await createPhysics(view.scene);
  const plots = createPlots($('plot-tool'), $('plot-joint'));
  const info = await worker.ready;
  console.log(`vegam ${info.vegam} ready`);

  let settings = readSettings();
  let paused = false;
  let playback = 1;
  let simTime = 0;
  let pickTote = 'source', placeTote = 'target';
  let cycleCount = 0;

  // Execution state.
  let current = null;    // { traj, t0, holding, releaseDone, target }
  let queued = null;     // Promise<{traj, target}> of the next cycle
  let queuedTarget = null;
  let ghost = null;
  let waitUntil = 0;
  let phase = 'settling';  // settling | planning | wait | moving | dwell
  let epoch = 0;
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
  $('pause').addEventListener('click', () => {
    paused = !paused;
    $('pause').textContent = paused ? 'Play' : 'Pause';
  });
  window.addEventListener('keydown', (e) => { if (e.code === 'Space' && e.target === document.body) { e.preventDefault(); $('pause').click(); } });
  $('playback').addEventListener('change', (e) => { playback = Number(e.target.value); });
  $('refill').addEventListener('click', () => {
    epoch += 1;  // drop plans in flight
    physics.clearItems();
    unreachable.clear();
    pickTote = 'source'; placeTote = 'target';
    physics.spawn(pickTote, ITEMS_PER_BATCH);
    current = null; queued = null; queuedTarget = null;
    phase = 'settling';
    waitUntil = simTime + 1.0;
    status('Dropping items into the tote…');
  });
  for (const b of document.querySelectorAll('.tabs button')) {
    b.addEventListener('click', () => {
      for (const o of document.querySelectorAll('.tabs button')) o.classList.toggle('active', o === b);
      $('plot-tool').classList.toggle('hidden', b.dataset.tab !== 'tool');
      $('plot-joint').classList.toggle('hidden', b.dataset.tab !== 'joint');
      plots.resize();
    });
  }

  bindPanel(async () => {
    settings = readSettings();
    $('pending').textContent = 'Re-timing with the new limits…';
    try {
      // Preview on the executing cycle (dashed), and re-time the queued one.
      const cur = current;
      if (cur) {
        const msg = await worker.retime(cur.traj.geomId, settings);
        if (cur === current) {
          ghost = prepare(msg, settings);
          plots.update(cur.traj, ghost, toolLimitAt, jointLimitAt);
          const d0 = cur.traj.duration, d1 = ghost.duration;
          $('pending').textContent = `This motion with the new limits: ${d1.toFixed(2)} s (now ${d0.toFixed(2)} s). They apply from the next cycle.`;
        } else {
          $('pending').textContent = 'The new limits apply from this cycle.';
        }
      } else {
        $('pending').textContent = '';
      }
      if (queued) {
        const prev = queued;
        queued = prev.then(async (p) => {
          if (!p) return p;
          const msg = await worker.retime(p.traj.geomId, settings);
          const traj = prepare(msg, settings);
          traj.wallMs = p.traj.wallMs;
          return { ...p, traj };
        }).catch(() => prev);
      }
    } catch (err) {
      $('pending').textContent = `Re-timing failed: ${err.message}`;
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
    let c = physics.graspCandidates(pickTote, ex);
    if (!c.length) c = physics.graspCandidates(pickTote, ex, 60);
    return c;
  }

  // Plan a cycle; resolves to { traj, target } or null on failure.
  function startPlan(req, holding, target) {
    const s = settings;
    const t0 = performance.now();
    return worker.plan(req, s).then((msg) => {
      const traj = prepare(msg, s);
      traj.wallMs = performance.now() - t0;
      return { traj, target: req.next ? target : null, holding };
    });
  }

  // Request the cycle that starts where `traj` ends, holding `item`.
  function planFollowing(endQ, item, exclude) {
    const tries = async () => {
      const cands = chooseNext(exclude);
      for (let attempt = 0; attempt < 4; ++attempt) {
        const cand = cands[attempt] || null;
        const req = {
          qStart: endQ,
          carry: item ? { height: physics.itemReach(item) } : null,
          drop: item ? dropPoint(physics.itemReach(item)) : null,
          next: cand ? { point: cand.point, normal: cand.normal } : null,
        };
        try {
          return await startPlan(req, item, cand);
        } catch (err) {
          console.warn('planning failed, retrying', err.message, cand && cand.point.map((v) => v.toFixed(3)).join(','));
          if (cand && /unreachable|IK failed/.test(err.message)) unreachable.add(cand.item);
          if (!cand && attempt > 1) break;
        }
      }
      return null;
    };
    return tries();
  }

  function begin(p) {
    current = { traj: p.traj, t0: simTime, holding: p.holding, released: !p.holding, target: p.target };
    ghost = null;
    if (!$('pending').textContent.startsWith('Re-timing')) $('pending').textContent = '';
    cycleCount += 1;
    // Path display.
    const pts = [], carry = [];
    const T = p.traj.tool;
    for (let i = 0; i < p.traj.t.length; i += 2) {
      const v = new THREE.Vector3(T[12 * i], T[12 * i + 1], T[12 * i + 2]);
      pts.push(v);
      if (p.traj.geom.labels[p.traj.seg[i]]?.carry) carry.push(v);
    }
    const keys = p.traj.geom.keys.map((k) => {
      const P = tcpPose(p.traj.geom.waypoints[k]);
      return new THREE.Vector3(P[3], P[7], P[11]);
    });
    view.setPath(pts, carry, keys);
    view.setGraspMarker(p.target?.point, p.target?.normal);
    // Stats.
    const cycle = p.traj.duration + GRASP_DWELL;
    $('st-cycle').textContent = `${cycle.toFixed(2)} s`;
    $('st-pph').textContent = p.holding ? `${Math.round(3600 / cycle)}` : '–';
    $('st-stops').textContent = `${p.traj.stops}`;
    const st = p.traj.geom.stats;
    $('st-plan').textContent = `${Math.round(p.traj.wallMs)} ms`;
    $('st-plan').title = `IK ${st.geometryMs.toFixed(0)} ms, transfers ${st.vampMs.toFixed(0)} ms (${st.methods.join(', ')}; ${st.rrtIterations} RRT-Connect iterations), vegam ${p.traj.vegamMs.toFixed(0)} ms; VAMP check of the result: ${p.traj.collisions} colliding samples`;
    plots.update(p.traj, null, toolLimitAt, jointLimitAt);
    const name = p.target ? p.target.item.name.replace(/^\d+_/, '').replace(/_/g, ' ') : 'home';
    status(`Cycle ${cycleCount}: ${p.holding ? `placing ${p.holding.name.replace(/^\d+_/, '').replace(/_/g, ' ')}, then ` : ''}going to ${name}`);
    // Plan the next cycle right away (the robot ends at rest on the target).
    if (p.target) {
      const endQ = Array.from(p.traj.q.subarray(p.traj.q.length - DOF));
      queuedTarget = p.target;
      queued = planFollowing(endQ, p.target.item, new Set([p.target.item]));
    } else {
      queued = null;
      queuedTarget = null;
    }
  }

  const tcpM = new THREE.Matrix4();
  function update(dt) {
    if (phase === 'settling') {
      // Wait for the items to come to rest (at most 4 s).
      if (simTime >= waitUntil && (physics.settled(pickTote) || simTime > waitUntil + 4)) {
        const cands = chooseNext(new Set());
        if (!cands.length) {
          // Tote done: ship the carton, bring an empty one, refill the tote.
          // (Items the cup cannot reach stay in the tote.)
          shipping = { t0: simTime, items: physics.itemsIn(placeTote), leftovers: physics.itemsIn(pickTote) };
          shipping.items.forEach(physics.freeze);
          phase = 'shipping';
          status('Tote done: the carton ships, a new one arrives.');
          view.setPath([], [], []);
          return;
        }
        phase = 'planning';
        status('Planning the first pick…');
        queued = planFollowing(q.slice(), null, new Set());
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
      else if (shipping.items.length) {
        shipping.items.forEach(physics.remove);
        shipping.items = [];
        shipping.leftovers.forEach(physics.remove);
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
      if (!queued) return;
      const pr = queued;
      queued = null;
      phase = 'wait';
      const e0 = epoch;
      pr.then((p) => {
        if (e0 !== epoch) return;
        if (!p) {
          status('No reachable item: dropping a new batch.', true);
          physics.clearItems();
          physics.spawn(pickTote, ITEMS_PER_BATCH);
          phase = 'settling';
          waitUntil = simTime + 1;
          return;
        }
        begin(p);
        phase = 'moving';
      });
      return;
    }
    if (phase === 'wait') return;

    if (phase === 'moving' && current) {
      const t = simTime - current.t0;
      const tr = current.traj;
      configAt(tr, Math.min(t, tr.duration), q);
      view.robot.setConfiguration(q);
      toMatrix4(tcpPose(q), tcpM);
      if (current.holding && !current.released) {
        if (tr.tRelease != null && t >= tr.tRelease) {
          const [i] = sampleIndex(tr, tr.tRelease);
          const v = [tr.tool[12 * i + 3], tr.tool[12 * i + 4], tr.tool[12 * i + 5]];
          physics.release(current.holding, v);
          current.released = true;
        } else {
          physics.carry(current.holding, tcpM);
        }
      }
      plots.setTime(t);
      if (t >= tr.duration) {
        if (current.target && !physics.stillThere(current.target)) {
          // The item moved since it was chosen (a neighbour was picked): look again.
          epoch += 1;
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
      if (simTime < waitUntil) return;
      if (!queued) { phase = 'settling'; return; }
      const pr = queued;
      queued = null;
      phase = 'wait';
      const held = current.target.item;
      const e0 = epoch;
      pr.then((p) => {
        if (e0 !== epoch) return;
        if (!p) {
          // Could not plan from here: drop the item and start over from here.
          physics.release(held, [0, 0, 0]);
          status('Planning failed: releasing the item and retrying.', true);
          current = null;
          phase = 'settling';
          waitUntil = simTime + 0.5;
          return;
        }
        begin(p);
        phase = 'moving';
      });
    }
  }

  physics.spawn(pickTote, ITEMS_PER_BATCH);
  waitUntil = 1.0;
  status('Dropping items into the tote…');

  let last = performance.now();
  function frame(now) {
    const wall = Math.min(0.05, (now - last) / 1000);
    last = now;
    if (!paused) {
      const dt = wall * playback;
      simTime += dt;
      update(dt);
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
