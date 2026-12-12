// Motion planning of one pick-and-place cycle: geometry (IK, VAMP), then time
// parametrization (vegam TOPPRA3 or TOPPRA). Runs in a worker and in
// Node.js for tests.
//
// A cycle starts at rest with the suction cup on an item, and ends at rest on
// the next item:
//
//   depart (linear, carrying) -> transfer (VAMP, carrying) -> release over the
//   target tote -> transfer (VAMP, empty) -> approach (linear) -> grasp
//
// With blending on, all of it is one vegam path whose corners are rounded, so
// the robot only stops at the grasp. Limits differ along the path: Cartesian
// limits while carrying, a speed limit on the linear moves, full speed when
// empty. Each limit is a vegam constraint scaled by a function of the path
// position s.

import { ik, linearIk, tcpPose, translation, column, buildVegamChain, DOF } from './kinematics.js';
import { obstacles, TOTES, toteRim, HOME } from './cell.js';

const OFF = 100;  // scale of a limit that is switched off on part of the path
const DOWN = [0, 0, -1];

export const DEFAULT_SETTINGS = {
  topDown: true,        // vertical cup axis from contact through release
  transfer: 'via',      // 'via': straight or via point, VAMP-checked; 'rrtc': VAMP RRT-Connect
  blend: true,          // one blended path through all waypoints
  tolerance: 0.15,      // blend tolerance per joint [rad]
  flyBy: true,          // release the item without stopping (needs blend)
  speed: 1.0,           // override on the joint limits
  jointVelocity: true,
  jointAcceleration: true,
  jointJerk: true,
  carryJerkScale: 0.5,  // joint jerk factor while carrying
  carryTcpSpeed: { on: true, limit: 1.0 },          // m/s
  carryTcpAcceleration: { on: true, limit: 4 },     // m/s^2
  carryTcpJerk: { on: true, limit: 40 },            // m/s^3
  linearSpeed: { on: true, limit: 0.4 },            // m/s, approach and depart
  releaseSpeed: { on: true, limit: 0.3 },           // m/s, around a release on the fly
  releaseWindow: 0.12,                              // path length on each side of the release
  departDistance: 0.06,
  approachDistance: 0.06,
};

export function createPlanner({ vegam, vamp, limits }) {
  const env = new vamp.Environment();
  for (const b of obstacles()) env.add_cuboid(...b.c, 0, 0, 0, ...b.h);
  const chain = buildVegamChain(vegam);
  const rng = new vamp.RNG();

  const vec = (a) => {
    const v = new vamp.VectorFloat();
    for (const x of a) v.push_back(x);
    return v;
  };
  const valid = (q) => {
    const v = vec(q);
    const ok = vamp.validate(v, env);
    v.delete();
    return ok;
  };

  // IK with the elbow up, closest to `ref`.
  function solveIk(p, approach, ref, { requireValid = true, vertical = false } = {}) {
    let best = null;
    const seeds = [ref, ...[-2.5, -1.5, -0.5, 0.5, 1.5, 2.5].map((pan) => [pan, ...HOME.slice(1)])];
    for (const seed of seeds) {
      const r = ik(p, approach, seed);
      if (!r.ok) continue;
      if (r.q[2] < 0.05) continue;  // elbow down
      if (vertical && !isVertical(r.q)) continue;
      if (requireValid && !valid(r.q)) continue;
      const cost = r.q.reduce((s, v, i) => s + (v - ref[i]) ** 2, 0);
      if (!best || cost < best.cost) best = { q: Array.from(r.q), cost };
    }
    return best && best.q;
  }

  // On the UR5's elbow-up, wrist-down branch the two conditions for a
  // downward tool axis are affine. Straight segments and corner blends
  // therefore preserve them. Wrist roll remains free.
  function isVertical(q) {
    return Math.abs(q[1] + q[2] + q[3] + Math.PI / 2) < 1e-4 &&
      Math.abs(q[4] + Math.PI / 2) < 1e-4;
  }
  function projectVertical(q) {
    q[3] = -Math.PI / 2 - q[1] - q[2];
    q[4] = -Math.PI / 2;
  }

  // VAMP checks the robot (with its gripper model). The held item and the
  // suction cup tip are checked here as spheres along the tool axis against
  // the boxes of the cell.
  const boxes = obstacles();
  const dividerTop = (() => { const d = boxes.find((b) => b.name === 'divider'); return d.c[2] + d.h[2]; })();
  function toolClear(q, reach) {
    const T = tcpPose(q);
    const p = translation(T), z = column(T, 2);
    const spheres = [[p, 0.03]];
    if (reach > 0) spheres.push([p.map((v, i) => v + z[i] * (reach / 2)), reach / 2 + 0.01]);
    for (const [c, r] of spheres) {
      for (const b of boxes) {
        let d2 = 0;
        for (let i = 0; i < 3; ++i) {
          const e = Math.max(0, Math.abs(c[i] - b.c[i]) - b.h[i]);
          d2 += e * e;
        }
        if (d2 < r * r) return false;
      }
    }
    return true;
  }
  function segmentClear(a, b, reach) {
    const n = Math.max(4, Math.ceil(Math.max(...a.map((v, i) => Math.abs(v - b[i]))) / 0.03));
    for (let k = 0; k <= n; ++k) {
      const w = k / n;
      if (!toolClear(a.map((v, i) => v + w * (b[i] - v)), reach)) return false;
    }
    return true;
  }
  function pathClear(path, reach) {
    for (let i = 0; i + 1 < path.length; ++i) {
      if (!segmentClear(path[i], path[i + 1], reach)) return false;
      const va = vec(path[i]), vb = vec(path[i + 1]);
      const ok = vamp.validate_motion(va, vb, env);
      va.delete(); vb.delete();
      if (!ok) return false;
    }
    return true;
  }

  // Collision-free joint path from a to b (both included): straight, then
  // over a via point above the divider, then VAMP's RRT-Connect.
  function connect(a, b, stats, reach = 0, method = 'via', vertical = false) {
    const t0 = performance.now();
    try {
      // RRT-Connect samples in six dimensions. Project intermediate states
      // before rechecking the whole path, including the payload clearance.
      function tryRrt() {
        for (let attempt = 0; attempt < 6; ++attempt) {
          const path = rrt(a, b, stats);
          if (!path) continue;
          if (vertical) {
            path.slice(1, -1).forEach(projectVertical);
            if (path.some(q => Math.abs(q[3]) > Math.PI)) continue;
          }
          if (pathClear(path, reach)) {
            stats.methods.push('RRT-Connect');
            return path;
          }
        }
      }
      if (method === 'rrtc') {
        const path = tryRrt();
        if (path) return path;
      }
      if (pathClear([a, b], reach)) {
        stats.methods.push('straight');
        return [a, b];
      }
      const pa = translation(tcpPose(a)), pb = translation(tcpPose(b));
      for (const h of [0.1, 0.2, 0.3]) {
        const pv = [(pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2, dividerTop + reach + h];
        const via = solveIk(pv, DOWN, a.map((v, i) => (v + b[i]) / 2), { vertical });
        if (via && pathClear([a, via, b], reach)) {
          stats.methods.push('via point');
          return [a, via, b];
        }
      }
      if (method !== 'rrtc') {
        const path = tryRrt();
        if (path) return path;
      }
      throw new Error('VAMP found no collision-free path');
    } finally {
      stats.vampMs += performance.now() - t0;
    }
  }

  function rrt(a, b, stats) {
    const va = vec(a), vb = vec(b);
    const settings = new vamp.RRTCSettings();
    const res = vamp.plan_rrtc(va, vb, env, settings, rng);
    va.delete(); vb.delete(); settings.delete();
    stats.rrtIterations += res.iterations;
    if (!res.solved) { res.delete(); return null; }
    const simp = new vamp.SimplifySettings();
    const ops = new vamp.VectorSimplifyRoutine();
    ops.push_back(vamp.SimplifyRoutine.REDUCE);
    ops.push_back(vamp.SimplifyRoutine.SHORTCUT);
    simp.operations = ops;
    const raw = res.path;
    const s = vamp.simplify_path(raw, env, simp, rng);
    const path = s.solved ? s.path : raw;
    const flat = path.get_all_waypoints();
    const out = [];
    for (let i = 0; i < flat.size(); i += DOF) {
      const w = [];
      for (let j = 0; j < DOF; ++j) w.push(flat.get(i + j));
      out.push(w);
    }
    flat.delete(); ops.delete(); simp.delete(); res.delete(); s.delete(); raw.delete();
    if (path !== raw) path.delete();
    out[0] = a;
    out[out.length - 1] = b;
    return out;
  }

  // ---------------------------------------------------------------------------
  // Geometry of a cycle: joint waypoints, a label per segment between two
  // consecutive waypoints, and the indices of the key waypoints (corners).

  function buildCycle(req, settings) {
    const s = { ...DEFAULT_SETTINGS, ...settings };
    const stats = { vampMs: 0, rrtIterations: 0, methods: [] };
    const t0 = performance.now();
    const wps = [req.qStart.slice()];
    const labels = [];  // one per segment
    const keys = [0];
    let release = null;
    const push = (list, label) => {
      for (const q of list.slice(1)) {
        wps.push(q);
        labels.push(label);
      }
      keys.push(wps.length - 1);
    };

    let qFrom = req.qStart;
    // A setting change cannot rotate a grasp that's already been planned.
    const vertical = !!req.carry && (req.carry.topDown ?? s.topDown);
    if (vertical && !isVertical(qFrom)) throw new Error('Top-down carry requires a vertical grasp');
    // Depart: back off along the approach direction, then straight up until
    // the item (or the cup) clears the tote rim. Also used to leave a tote
    // without an item.
    const startZ = tcpPose(req.qStart)[11];
    if (req.carry || startZ < toteRim(TOTES.source) + 0.03) {
      const carry = !!req.carry;
      const T = tcpPose(req.qStart);
      const p0 = translation(T);
      const a = column(T, 2);  // current approach direction
      const n = a.map((v) => -v);
      const p1 = p0.map((v, i) => v + n[i] * s.departDistance);
      const zClear = toteRim(TOTES.source) + (carry ? req.carry.height + 0.05 : 0.04);
      const p2 = [p1[0], p1[1], Math.max(zClear, p1[2])];
      const l1 = linearIk(p0, p1, a, req.qStart);
      if (!l1) throw new Error('depart: IK failed');
      push(l1, { carry, linear: true });
      if (p2[2] > p1[2] + 1e-3) {
        const l2 = linearIk(p1, p2, a, l1[l1.length - 1]);
        if (!l2) throw new Error('lift: IK failed');
        push(l2, { carry, linear: true });
      }
      qFrom = wps[wps.length - 1];
      if (!valid(qFrom)) throw new Error('lift pose in collision');
    }
    if (req.carry) {
      // Transfer to the release pose over the target tote.
      const qDrop = solveIk(req.drop, DOWN, qFrom, { vertical });
      if (!qDrop) throw new Error('release pose unreachable');
      const tr = connect(qFrom, qDrop, stats, req.carry.height, s.transfer, vertical);
      push(tr, { carry: true, linear: false });
      release = wps.length - 1;
      qFrom = qDrop;
      if (vertical) {
        // A fly-by blend reaches into the next segment. Keep its outgoing
        // tangent vertical too, even for an unconstrained RRT return home.
        const [x, y, z] = req.drop;
        const exit = solveIk([x, y, z + 0.09], DOWN, qDrop, { vertical });
        if (!exit || !pathClear([qDrop, exit], 0)) throw new Error('release exit unreachable');
        push([qDrop, exit], { carry: false, linear: false });
        qFrom = exit;
      }
    }

    if (req.next) {
      const { point } = req.next;
      const normal = s.topDown ? [0, 0, 1] : req.next.normal;
      const a = normal.map((v) => -v);
      const pa = point.map((v, i) => v + normal[i] * s.approachDistance);
      const zClear = toteRim(TOTES.source) + 0.04;
      const pt = [pa[0], pa[1], Math.max(zClear, pa[2])];
      const qTop = solveIk(pt, a, qFrom, { vertical: s.topDown });
      if (!qTop) throw new Error('pre-grasp pose unreachable');
      const tr = connect(qFrom, qTop, stats, 0, s.transfer);
      push(tr, { carry: false, linear: false });
      let qa = qTop;
      if (pt[2] > pa[2] + 1e-3) {
        const l1 = linearIk(pt, pa, a, qTop);
        if (!l1) throw new Error('approach: IK failed');
        push(l1, { carry: false, linear: true });
        qa = l1[l1.length - 1];
      }
      const l2 = linearIk(pa, point, a, qa);
      if (!l2) throw new Error('approach: IK failed');
      push(l2, { carry: false, linear: true });
    } else {
      const tr = connect(qFrom, HOME, stats, 0, s.transfer);
      push(tr, { carry: false, linear: false });
    }
    stats.geometryMs = performance.now() - t0 - stats.vampMs;
    stats.vias = wps.length;
    if (vertical && wps.slice(0, release + 2).some(q => !isVertical(q)))
      throw new Error('Top-down carry left the vertical IK branch');
    if (req.next && s.topDown && !isVertical(wps.at(-1))) throw new Error('Top-down grasp unreachable');
    return { waypoints: wps, labels, keys, release, vertical, stats };
  }

  // ---------------------------------------------------------------------------
  // Time parametrization.

  function limitArrays(s) {
    const k = s.speed;
    return {
      velocity: limits.velocity.map((v) => v * k),
      acceleration: limits.acceleration.map((v) => v * k * k),
      jerk: limits.jerk.map((v) => v * k * k * k),
    };
  }

  // Piecewise-constant scale over the path: `zones` are [s0, s1, value];
  // where zones overlap the lowest value holds, elsewhere OFF.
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
  // Zones of the segments whose label satisfies `pred`.
  function segZones(sPos, labels, pred, value) {
    const z = [];
    labels.forEach((l, j) => { if (pred(l)) z.push([sPos[j], sPos[j + 1], value]); });
    return z;
  }

  function planPiece(wps, labels, s, lim, releaseIdx) {
    const flat = wps.flat();
    const path = vegam.Path.blendedWaypoints(flat, DOF, s.tolerance);
    const sPos = Array.from(path.waypointPositions());
    if (sPos.length !== wps.length) throw new Error('waypoint positions mismatch');
    const s0 = sPos[0], s1 = sPos[sPos.length - 1];
    const c = new vegam.Constraints();
    if (s.jointVelocity) c.jointVelocity(lim.velocity);
    if (s.jointAcceleration) c.jointAcceleration(lim.acceleration);
    const jerkLimited = s.mode !== 'toppra';
    if (jerkLimited && s.jointJerk) {
      const k = s.carryJerkScale;
      if (k !== 1 && labels.some((l) => l.carry)) {
        const z = [[s0, s1, 1], ...segZones(sPos, labels, (l) => l.carry, k)];
        c.jointJerk(lim.jerk, schedule(z, s0, s1));
      } else {
        c.jointJerk(lim.jerk);
      }
    }
    // TCP speed: carrying, linear moves and around a release on the fly,
    // whichever limit is lowest.
    const speedZones = [];
    let releaseZone = null;
    if (s.carryTcpSpeed.on) speedZones.push(...segZones(sPos, labels, (l) => l.carry, s.carryTcpSpeed.limit));
    if (s.linearSpeed.on) speedZones.push(...segZones(sPos, labels, (l) => l.linear, s.linearSpeed.limit));
    if (s.releaseSpeed.on && releaseIdx != null && releaseIdx > 0 && releaseIdx < sPos.length - 1) {
      const sr = sPos[releaseIdx];
      const before = Math.min(s.releaseWindow, 0.5 * (sr - sPos[releaseIdx - 1]));
      const after = Math.min(s.releaseWindow, 0.5 * (sPos[releaseIdx + 1] - sr));
      releaseZone = [sr - before, sr + after];
      speedZones.push([...releaseZone, s.releaseSpeed.limit]);
    }
    if (speedZones.length) c.toolVelocityNorm(chain, 1.0, schedule(speedZones, s0, s1));
    const carryZones = segZones(sPos, labels, (l) => l.carry, 1);
    if (s.carryTcpAcceleration.on && carryZones.length)
      c.toolAccelerationNorm(chain, s.carryTcpAcceleration.limit, schedule(carryZones, s0, s1));
    if (jerkLimited && s.carryTcpJerk.on && carryZones.length)
      c.toolJerkNorm(chain, s.carryTcpJerk.limit, schedule(carryZones, s0, s1));

    const r = vegam.plan(path, c, { algorithm: jerkLimited ? 'toppra3' : 'toppra' });
    c.delete();
    path.delete();
    if (r.path) r.path.delete();
    if (!r.ok) {
      if (r.bestAttempt) r.bestAttempt.delete();
      throw new Error(`${jerkLimited ? 'vegam' : 'TOPPRA'} ${r.status} ${r.message}`);
    }
    if (r.bestAttempt) r.bestAttempt.delete();
    return { traj: r.trajectory, sPos, computeTime: r.computeTime, releaseZone };
  }

  function timeParametrize(geom, settings, dt = 0.004) {
    const s = { ...DEFAULT_SETTINGS, ...settings };
    const lim = limitArrays(s);
    const t0 = performance.now();
    // Pieces: one blended path, or a rest-to-rest move between each pair of
    // corners (the linear moves stay one piece each).
    let cuts;
    if (s.blend) {
      cuts = [0, geom.waypoints.length - 1];
      if (!s.flyBy && geom.release != null && geom.release > 0) cuts = [0, geom.release, geom.waypoints.length - 1];
    } else {
      cuts = geom.keys.slice();
      // Split the VAMP transfers at each of their waypoints too.
      const all = new Set(cuts);
      geom.labels.forEach((l, j) => { if (!l.linear) { all.add(j); all.add(j + 1); } });
      cuts = [...all].sort((a, b) => a - b);
    }
    const out = { t: [], q: [], qd: [], qdd: [], qddd: [], seg: [], progress: [] };
    let tOff = 0;
    let tRelease = null;
    let releaseRange = null;
    let vegamMs = 0;
    for (let k = 0; k + 1 < cuts.length; ++k) {
      const i0 = cuts[k], i1 = cuts[k + 1];
      const wps = geom.waypoints.slice(i0, i1 + 1);
      const labels = geom.labels.slice(i0, i1);
      const rel = geom.release != null && geom.release > i0 && geom.release < i1 ? geom.release - i0 : null;
      const { traj, sPos, computeTime, releaseZone } = planPiece(wps, labels, s, lim, rel);
      if (releaseZone) releaseRange = releaseZone.map(x => tOff + traj.timeAtPathPosition(x));
      vegamMs += computeTime * 1e3;
      const smp = traj.sample(dt);
      const n = smp.t.length;
      const first = out.t.length === 0 ? 0 : 1;  // drop the repeated sample
      for (let i = first; i < n; ++i) {
        out.t.push(tOff + smp.t[i]);
        for (const key of ['q', 'qd', 'qdd', 'qddd'])
          for (let j = 0; j < DOF; ++j) out[key].push(smp[key][i * DOF + j]);
        // Segment index from the path position.
        const sv = smp.s[i];
        let j = 0;
        while (j + 2 < sPos.length && sv > sPos[j + 1]) ++j;
        out.seg.push(i0 + j);
        // Shared geometric coordinate, independent of the solver's clock.
        out.progress.push(i0 + j + (sv - sPos[j]) / (sPos[j + 1] - sPos[j]));
      }
      if (geom.release != null && geom.release >= i0 && geom.release <= i1 && tRelease == null)
        tRelease = tOff + traj.timeAtPathPosition(sPos[geom.release - i0]);
      tOff += traj.duration();
      traj.delete();
    }
    const n = out.t.length;
    const res = {
      t: Float64Array.from(out.t),
      q: Float64Array.from(out.q),
      qd: Float64Array.from(out.qd),
      qdd: Float64Array.from(out.qdd),
      qddd: Float64Array.from(out.qddd),
      seg: Int32Array.from(out.seg),
      progress: Float64Array.from(out.progress),
      duration: tOff,
      tRelease,
      releaseRange,
      stops: cuts.length - 1,
      vegamMs,
      totalMs: performance.now() - t0,
      limits: lim,
    };
    res.tool = chain.toolStates(res.q, res.qd, res.qdd, res.qddd);
    // Collision check of the sampled trajectory outside the linear moves
    // (those touch the item and the tote by design).
    let collisions = 0;
    for (let i = 0; i < n; i += 5) {
      if (geom.labels[res.seg[i]]?.linear) continue;
      if (!valid(Array.from(res.q.subarray(i * DOF, i * DOF + DOF)))) ++collisions;
    }
    res.collisions = collisions;
    return res;
  }

  return { buildCycle, timeParametrize, solveIk, valid, chain };
}
