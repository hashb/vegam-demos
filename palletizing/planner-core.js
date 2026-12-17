// Motion planning of the palletizing cycle. Runs in a web worker and in
// Node.js for tests.
//
// A cycle picks a case from the conveyor and places it on the pallet:
//
//   carry:  pick -> lift (straight up) -> transfer -> lower (straight down) -> place
//   return: place -> depart (straight up) -> transfer -> approach (straight down) -> pick
//
// The transfer is as low as it can be without a collision: the planner checks
// the blended path of each move (the arm, the gripper and the case on it)
// against the cell and the cases already on the pallet (collision.js), and
// raises the transfer until nothing touches.
//
// The robot stops to place and to pick, so a cycle is two blended moves, each
// one vegam solve: carrying the case, then returning empty. Three ways to
// time the same paths:
//
//   torque: joint torque limits with the case in the dynamics (RNEA, from
//           ext/), and the suction cup limits while carrying. Each case and
//           placement gets the speed it can take.
//   fixed:  joint acceleration and jerk limits scaled down once, so that the
//           heaviest case at the worst placement stays within the torque and
//           grip limits. The usual way: every case moves at that speed.
//   max:    the robot's fastest joint limits, unaware of the payload. It can
//           ask for more torque than the motors have and pull the case off.

import { ik, linearIk, tcpPose, translation, buildVegamChain, DOF } from '../bin-picking/kinematics.js';
import {
  LIMITS, GRIPPER, PICK_TOP, CASE, placements, robotChain, casePayload, MASS_RANGE, HOME,
} from './cell.js';
import { cellBoxes, caseBox, collision } from './collision.js';

export const SAMPLE_DT = 0.004;
export const DWELL = { pick: 0.2, place: 0.15 };  // s, vacuum on and off
export const MODES = ['torque', 'fixed', 'max'];
const OFF = 100;  // scale of a limit that is switched off on part of the path
const DOWN = [0, 0, -1];
const CLEARANCE = 0.06;  // m, lowest transfer: over the pick and the place
const Z_STEP = 0.02;     // m, raise of the transfer while a move collides
const Z_MAX = 1.4;       // m, highest transfer tried
const CHECK_STEP = 0.004;  // path length (rad) between collision checks

export const DEFAULT_SETTINGS = {
  mass: 5,              // kg, case
  pattern: 'column',
  layers: 3,
  pull: GRIPPER.pull,   // N per cup
  shear: GRIPPER.shear, // N per cup
  friction: false,      // joint friction in the torque model
  derating: false,      // motor torque-speed derating
  linearSpeed: 0.5,     // m/s, straight moves at the pick and the place
  tolerance: 0.1,       // rad, blend tolerance
};

// Illustrative values: the UR5's friction and motor curves are not published.
export const FRICTION = { fs: [5, 5, 3, 1, 1, 1], fv: [2, 2, 1.5, 0.5, 0.5, 0.5] };
export const DERATING = [10, 10, 10, 2, 2, 2];  // N m per rad/s

const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const toolYaw = (q) => { const T = tcpPose(q); return Math.atan2(T[4], T[0]); };

export function createPlanner({ vegam }) {
  const chain = buildVegamChain(vegam);  // TCP, for the straight-move speed limit

  // A model of the robot with the gripper, holding a case of `mass` (0: empty).
  function robotModel(mass) {
    const m = vegam.RobotModel.fromChain(robotChain());
    if (mass > 0) {
      const p = casePayload(mass);
      m.setPayload(p.mass, p.com, p.inertia);
    }
    return m;
  }

  // ---------------------------------------------------------------------------
  // Geometry.

  // Top-down IK (cup facing down, elbow up) with the case's long side at
  // `yaw` (either way round: the case is symmetric), closest to `ref`.
  function solveIk(p, yaw, ref) {
    const pan = Math.atan2(p[1], p[0]) - 1.57;
    const seeds = [ref, ...[0, 0.3, -0.3, 0.6, -0.6].map((d) => [pan + d, -1.2, 1.6, -1.97, -Math.PI / 2, ref[5]])];
    for (const seed of seeds) {
      const r = ik(p, DOWN, seed);
      if (!r.ok || r.q[2] < 0.05) continue;
      const q = Array.from(r.q);
      // The wrist 3 axis is the tool axis: turn it to the yaw.
      if (yaw != null) {
        const turn = (target) => {
          const d = wrap(target - toolYaw(q));
          const a = q[5] + d, b = q[5] - d;
          const qa = [...q.slice(0, 5), a];
          return Math.abs(wrap(toolYaw(qa) - target)) < 1e-6 ? a : b;
        };
        const options = [turn(yaw), turn(yaw + Math.PI)].map((v) => {
          const k = Math.round((ref[5] - v) / (2 * Math.PI));
          return v + 2 * Math.PI * k;
        }).filter((v) => Math.abs(v) <= 2 * Math.PI);
        q[5] = options.reduce((best, v) => (Math.abs(v - ref[5]) < Math.abs(best - ref[5]) ? v : best));
      }
      return q;
    }
    return null;
  }

  // Joint-space transfer between two poses at the same height, with points
  // added where the TCP would sag or rise more than `tol`.
  function transfer(qa, qb, z, tol = 0.015, depth = 0) {
    const qm = qa.map((v, i) => (v + qb[i]) / 2);
    const pm = translation(tcpPose(qm));
    if (Math.abs(pm[2] - z) < tol || depth > 5) return [qb];
    const r = ik([pm[0], pm[1], z], DOWN, qm);
    if (!r.ok) return [qb];
    const q = Array.from(r.q);
    return [...transfer(qa, q, z, tol, depth + 1), ...transfer(q, qb, z, tol, depth + 1)];
  }

  function straight(from, to, q0) {
    const wps = linearIk(from, to, DOWN, q0);
    if (!wps) throw new Error(`no straight move from ${from.map((v) => v.toFixed(2))} to ${to.map((v) => v.toFixed(2))}`);
    return wps;
  }

  // One move between two TCP points (top of a case, cup down) over a
  // transfer at height z: straight up, across, straight down. It ends at
  // `end.q`, or at the IK solution with the case's long side at `end.yaw`.
  function overMove(from, to, q0, end, z) {
    const above0 = [from[0], from[1], z], above1 = [to[0], to[1], z];
    const up = straight(from, above0, q0);
    const qEnd = end.q ?? solveIk(to, end.yaw, up.at(-1));
    if (!qEnd) return null;
    const down = straight(to, above1, qEnd).reverse();
    const across = transfer(up.at(-1), down[0], z);
    return build([[up, true], [across, false], [down.slice(1), true]]);
  }

  // The first collision along the blended path of a move (as vegam will
  // time it), or null. `holding`: the case is on the cups.
  function pathCollision(move, holding, boxes, tolerance) {
    const path = vegam.Path.blendedWaypoints(move.waypoints.flat(), DOF, tolerance);
    try {
      const [s0, s1] = Array.from(path.interval());
      const n = Math.ceil((s1 - s0) / CHECK_STEP);
      const S = Float64Array.from({ length: n + 1 }, (_, i) => s0 + (s1 - s0) * i / n);
      const q = path.eval(S, 0);
      for (let i = 0; i <= n; ++i) {
        const c = collision(Array.from(q.subarray(i * DOF, (i + 1) * DOF)), holding, boxes);
        if (c) return { ...c, s: S[i] };
      }
      return null;
    } finally {
      path.delete();
    }
  }

  // The lowest transfer, from `z0` up in steps, whose move is collision-free.
  function clearMove(from, to, end, q0, z0, holding, boxes, tolerance, what) {
    let last = null;
    for (let z = z0; z <= Z_MAX + 1e-9; z += Z_STEP) {
      let move = null;
      try { move = overMove(from, to, q0, end, z); } catch { /* out of reach */ }
      if (!move) break;  // out of reach
      last = pathCollision(move, holding, boxes, tolerance);
      if (!last) return { ...move, z };
    }
    throw new Error(`no collision-free ${what}` + (last ? `: the ${last.robot} hits the ${last.obstacle}` : ''));
  }

  // Waypoints and labels of the carry and return moves to `placement`, with
  // `stack` (the placements before it) on the pallet. The carry clears the
  // stack with the case under the cups, the return only with the gripper.
  function cycleGeometry(placement, qPick, stack, tolerance = DEFAULT_SETTINGS.tolerance) {
    const z0 = Math.max(PICK_TOP[2], placement.top[2]) + CLEARANCE;
    // The case rests on the pallet or on the layer below it.
    const below = (p) => p.layer === placement.layer - 1;
    const carryBoxes = [...cellBoxes(placement.layer === 0), ...stack.map((p) => caseBox(p, below(p)))];
    const carry = clearMove(PICK_TOP, placement.top, { yaw: placement.yaw }, qPick, z0, true, carryBoxes,
      tolerance, 'carry');
    const retBoxes = [...cellBoxes(), ...stack.map((p) => caseBox(p)), caseBox(placement)];
    const ret = clearMove(placement.top, PICK_TOP, { q: qPick }, carry.waypoints.at(-1), z0, false, retBoxes,
      tolerance, 'return');
    return { carry, ret, placement };
  }

  // Geometry of a cycle, cached: it does not depend on the case mass or the limits.
  const geometryCache = new Map();
  function geometry(placement, s) {
    const key = `${s.pattern}/${s.layers}/${placement.index}/${s.tolerance}`;
    let g = geometryCache.get(key);
    if (!g) {
      const all = placements(s.pattern, s.layers);
      g = cycleGeometry(placement, pickPose(), all.slice(0, placement.index), s.tolerance);
      if (geometryCache.size > 200) geometryCache.clear();
      geometryCache.set(key, g);
    }
    return g;
  }

  // Concatenate waypoint lists; label each segment linear (straight up or down) or not.
  function build(parts) {
    const waypoints = [], labels = [];
    for (const [wps, linear] of parts) {
      for (const q of wps) {
        if (waypoints.length) labels.push({ linear });
        waypoints.push(q);
      }
    }
    return { waypoints, labels };
  }

  // ---------------------------------------------------------------------------
  // Time parameterization.

  // Piecewise-constant scale over the path: zones [s0, s1, value], lowest
  // value where they overlap, OFF elsewhere.
  function schedule(zones, sStart, sEnd) {
    const bps = [...new Set([sStart, sEnd, ...zones.flatMap((z) => [z[0], z[1]])])]
      .filter((x) => x >= sStart && x <= sEnd).sort((a, b) => a - b);
    const S = [], V = [];
    for (let i = 0; i + 1 < bps.length; ++i) {
      const m = (bps[i] + bps[i + 1]) / 2;
      let v = OFF;
      for (const z of zones) if (m >= z[0] && m <= z[1]) v = Math.min(v, z[2]);
      if (V.length && V[V.length - 1] === v) { S[S.length - 1] = bps[i + 1]; continue; }
      S.push(bps[i], bps[i + 1]);
      V.push(v, v);
    }
    return { s: S, v: V };
  }

  function torqueOptions(s) {
    const o = {};
    if (s.friction) Object.assign(o, FRICTION);
    if (s.derating) o.torqueSpeedSlope = DERATING;
    return o;
  }

  // Joint and tool limits of one move. `k` scales acceleration and jerk
  // (fixed limits); `mass` is the case on the gripper (0 on the return).
  function addLimits(c, { mode, mass, k, s, model, grip, sPos, labels }) {
    const s0 = sPos[0], s1 = sPos.at(-1);
    const kk = mode === 'fixed' ? k : 1;
    c.jointVelocity(LIMITS.velocity);
    c.jointAcceleration(LIMITS.acceleration.map((v) => v * kk));
    c.jointJerk(LIMITS.jerk.map((v) => v * kk));
    const zones = [];
    labels.forEach((l, j) => { if (l.linear) zones.push([sPos[j], sPos[j + 1], s.linearSpeed]); });
    if (zones.length) c.toolVelocityNorm(chain, 1.0, schedule(zones, s0, s1));
    if (mode === 'torque') {
      c.jointTorque(model, LIMITS.torque, torqueOptions(s));
      if (mass > 0) c.suctionGrip(grip);
    }
  }

  function gripFor(model, s) {
    return new vegam.SuctionGrip(model, { cups: GRIPPER.cups, pull: s.pull, shear: s.shear });
  }

  // Plan one move and sample it with torque and grip ratios.
  function planMove(move, { mode, mass, k = 1, s, sample = true }) {
    const path = vegam.Path.blendedWaypoints(move.waypoints.flat(), DOF, s.tolerance);
    const sPos = Array.from(path.waypointPositions());
    const model = robotModel(mass);
    const grip = mass > 0 ? gripFor(model, s) : null;
    const c = new vegam.Constraints();
    try {
      addLimits(c, { mode, mass, k, s, model, grip, sPos, labels: move.labels });
      const r = vegam.plan(path, c, { algorithm: 'toppra3' });
      if (r.path) r.path.delete();
      if (r.bestAttempt) r.bestAttempt.delete();
      if (!r.ok) throw new Error(`${mode}: ${r.status} ${r.message}`);
      const out = { duration: r.duration, computeTime: r.computeTime };
      if (sample) Object.assign(out, measure(r.trajectory.sample(SAMPLE_DT), model, grip, s));
      else Object.assign(out, peaks(r.trajectory.sample(0.01), model, grip, s));
      r.trajectory.delete();
      return out;
    } finally {
      c.delete();
      path.delete();
      if (grip) grip.delete();
      model.delete();
    }
  }

  // Torque ratios (with friction and derating as in the constraint) and grip ratios.
  function torqueRatios(smp, model, s) {
    const tau = model.inverseDynamics(smp.q, smp.qd, smp.qdd);
    const o = torqueOptions(s);
    const ratio = new Float64Array(tau.length);
    for (let i = 0; i < tau.length; ++i) {
      const j = i % DOF, qd = smp.qd[i];
      let t = tau[i];
      if (o.fs) t += o.fs[j] * Math.sign(qd) + o.fv[j] * qd;
      const derate = o.torqueSpeedSlope ? o.torqueSpeedSlope[j] * Math.abs(qd) : 0;
      ratio[i] = (Math.abs(t) + derate) / LIMITS.torque[j];
    }
    return { tau, ratio };
  }

  function peaks(smp, model, grip, s) {
    const { ratio } = torqueRatios(smp, model, s);
    let torquePeak = 0, gripPeak = 0;
    for (const v of ratio) torquePeak = Math.max(torquePeak, v);
    if (grip) for (const v of grip.ratios(smp.q, smp.qd, smp.qdd)) gripPeak = Math.max(gripPeak, v);
    return { torquePeak, gripPeak };
  }

  // Samples for playback and plots: joints, TCP, torque and grip ratios.
  function measure(smp, model, grip, s) {
    const n = smp.t.length, cups = GRIPPER.cups.length;
    const { tau, ratio } = torqueRatios(smp, model, s);
    const pull = new Float64Array(n), shear = new Float64Array(n), cupLoad = new Float64Array(n * cups);
    if (grip) {
      const g = grip.ratios(smp.q, smp.qd, smp.qdd);
      for (let i = 0; i < n; ++i) {
        for (let c = 0; c < cups; ++c) {
          const p = g[i * 2 * cups + c], sh = g[i * 2 * cups + cups + c];
          pull[i] = Math.max(pull[i], p);
          shear[i] = Math.max(shear[i], sh);
          cupLoad[i * cups + c] = Math.max(p, sh);
        }
      }
    }
    let torquePeak = 0, torqueJoint = 0, gripPeak = 0;
    for (let i = 0; i < ratio.length; ++i) if (ratio[i] > torquePeak) { torquePeak = ratio[i]; torqueJoint = i % DOF; }
    for (let i = 0; i < n; ++i) gripPeak = Math.max(gripPeak, pull[i], shear[i]);
    const tool = chain.toolStates(smp.q, smp.qd, smp.qdd, smp.qddd);
    return {
      t: smp.t, q: smp.q, qd: smp.qd, tau, torque: ratio, pull, shear, cupLoad, tool,
      torquePeak, torqueJoint, gripPeak,
    };
  }

  // ---------------------------------------------------------------------------
  // Fixed limits: the largest scale k of the joint acceleration and jerk
  // limits for which every move of the heaviest case stays within the torque
  // and grip limits. Checked on the far and near corners of the top and
  // bottom layers (the worst reach and the largest moves).
  function tuneFixed(settings, massMax = MASS_RANGE[1]) {
    const s = { ...DEFAULT_SETTINGS, ...settings };
    const all = placements(s.pattern, s.layers);
    const layerEnds = [0, s.layers - 1].flatMap((layer) => {
      const L = all.filter((p) => p.layer === layer);
      return [L[0], L.at(-1)];
    });
    const geoms = layerEnds.map((p) => geometry(p, s));
    const worst = (k) => {
      let w = 0;
      for (const g of geoms) {
        const a = planMove(g.carry, { mode: 'fixed', mass: massMax, k, s, sample: false });
        const b = planMove(g.ret, { mode: 'fixed', mass: 0, k, s, sample: false });
        w = Math.max(w, a.torquePeak, a.gripPeak, b.torquePeak);
      }
      return w;
    };
    let lo = 0.02, hi = 1;
    if (worst(hi) <= 1) return hi;
    for (let it = 0; it < 9; ++it) {
      const m = Math.sqrt(lo * hi);
      if (worst(m) <= 1) lo = m; else hi = m;
    }
    return lo;
  }

  let pickCache = null;
  function pickPose() {
    if (!pickCache) pickCache = solveIk(PICK_TOP, 0, [-0.83, -1.0, 1.9, -2.47, -Math.PI / 2, 0]);
    return pickCache;
  }

  // One full cycle to `placement` in one mode: both moves, sampled.
  function planCycle(placement, settings, mode, k = 1) {
    const s = { ...DEFAULT_SETTINGS, ...settings };
    const geom = geometry(placement, s);
    const carry = planMove(geom.carry, { mode, mass: s.mass, k, s });
    const ret = planMove(geom.ret, { mode, mass: 0, k, s });
    return { carry, ret, cycleTime: carry.duration + ret.duration + DWELL.pick + DWELL.place };
  }

  // Cycle times of every placement (no samples), for the per-layer chart.
  function cycleTime(placement, settings, mode, k = 1, mass) {
    const s = { ...DEFAULT_SETTINGS, ...settings };
    const geom = geometry(placement, s);
    const a = planMove(geom.carry, { mode, mass: mass ?? s.mass, k, s, sample: false });
    const b = planMove(geom.ret, { mode, mass: 0, k, s, sample: false });
    return {
      cycleTime: a.duration + b.duration + DWELL.pick + DWELL.place,
      torquePeak: Math.max(a.torquePeak, b.torquePeak), gripPeak: a.gripPeak,
    };
  }

  // ---------------------------------------------------------------------------
  // Recovery after a dropped case: from where the robot stopped (`qStop`,
  // empty) to the home pose, then down to pick the next case. Both moves are
  // collision-checked against the cell and the cases on the pallet; the move
  // home starts straight up when going directly would hit something.
  function recoveryGeometry(qStop, placement, s) {
    const tolerance = s.tolerance;
    const boxes = [...cellBoxes(), ...placements(s.pattern, s.layers).slice(0, placement.index).map((p) => caseBox(p))];
    const p0 = translation(tcpPose(qStop));
    let home = null, hit = null;
    for (const lift of [0, 0.1, 0.2, 0.3]) {
      let up = [];
      if (lift) {
        try { up = straight(p0, [p0[0], p0[1], p0[2] + lift], qStop).slice(1); } catch { break; }
      }
      const move = build([[[qStop, ...up], true], [[HOME], false]]);
      hit = pathCollision(move, false, boxes, tolerance);
      if (!hit) { home = move; break; }
    }
    if (!home) throw new Error('no collision-free move home' + (hit ? `: the ${hit.robot} hits the ${hit.obstacle}` : ''));
    // Home -> over the pick at the home height -> straight down onto the case.
    const z = translation(tcpPose(HOME))[2];
    const down = straight(PICK_TOP, [PICK_TOP[0], PICK_TOP[1], z], pickPose()).reverse();
    const across = transfer(HOME, down[0], z);
    const approach = build([[[HOME, ...across], false], [down.slice(1), true]]);
    hit = pathCollision(approach, false, boxes, tolerance);
    if (hit) throw new Error(`no collision-free approach from home: the ${hit.robot} hits the ${hit.obstacle}`);
    return { home, approach };
  }

  function planRecovery(qStop, placement, settings) {
    const s = { ...DEFAULT_SETTINGS, ...settings };
    const g = recoveryGeometry(qStop, placement, s);
    return {
      home: planMove(g.home, { mode: 'torque', mass: 0, s }),
      approach: planMove(g.approach, { mode: 'torque', mass: 0, s }),
    };
  }

  return {
    solveIk, cycleGeometry, geometry, pathCollision, planMove, planCycle, cycleTime, tuneFixed, pickPose, robotModel,
    recoveryGeometry, planRecovery,
  };
}

export { placements, CASE };
