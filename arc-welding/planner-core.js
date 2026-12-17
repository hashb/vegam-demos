// Motion planning of the welding program. Runs in a web worker and in Node.js
// for tests.
//
// The program is one path and one vegam solve: from the ready pose, for each
// seam a lead-in that curves onto the seam, the seam (arc on, with an
// optional weave and stitch pattern), a lead-out, then an air move to the
// next seam, and back to the ready pose. The torch holds a fixed work and
// push angle along each seam (inverse kinematics of every sample). Air moves
// are joint-space curves over via poses raised until the robot and torch
// clear the table and the workpiece (collision.js).
//
// Three ways to time the same path:
//
//   frame: vegam's ToolVelocity and ToolJerk with the tool-frame callbacks of
//          the extension (ext/tool_frame.hpp): only the speed along the seam
//          (torch frame x) is capped at the travel speed, so a weave on top
//          does not slow the travel. Air moves run at full speed.
//   norm:  vegam's built-in tool speed and jerk limits on the TCP (world
//          frame norm). The weave's side-to-side speed counts against the
//          cap, so the travel speed dips at every weave stroke.
//   joint: joint limits only, with the joint speeds scaled down on each seam
//          so that it takes as long as at the travel speed. Travel speed then
//          follows the joint motion.

import { ik, linkPoses, translation, cross, sub, robotChain, buildVegamChain, DOF } from './robot.js';
import { SEAMS, PUSH_ANGLE, LIMITS, HOME } from './cell.js';
import { collision, cellBoxes } from './collision.js';

export const MODES = ['frame', 'norm', 'joint'];
export const SAMPLE_DT = 0.01;
export const STITCHES = { off: null, '30/30': [0.03, 0.03], '20/40': [0.02, 0.04] };  // weld, skip (m)

export const DEFAULT_SETTINGS = {
  travel: 0.012,      // m/s, along the seam with the arc on
  weave: true,
  amplitude: 0.002,   // m, half the side-to-side weave
  frequency: 1.5,     // Hz, weave strokes at the travel speed
  stitch: 'off',      // on the web seam
  skipSpeed: 0.1,     // m/s, between stitches (arc off)
  jerk: 5,            // m/s^3, torch jerk on the seams
};

const OFF = 1e3;           // scale of a limit that is switched off on part of the path
const LEAD = { up: 0.04, n: 14 };  // lead-in and lead-out: off the seam (along it: seam.lead)
const AIR_STEP = 0.05;    // rad, joint-space distance between air move samples
const LIFT_STEP = 0.05, LIFT_MAX = 0.6;  // m, raise of an air move while it collides
const Q_WEIGHT = 0.1;      // m per rad in the path position metric of air moves
const GRID_PER_WEAVE = 6, GRID_STEP = 0.004, KNOTS_PER_WEAVE = 8;
const EDGE = [0.0005, 0.001, 0.002, 0.004];  // grid offsets (m of path) around zone ends
const MIN_GRID_GAP = 2e-4;
const CAP_MARGIN = 0.003;  // m of path, travel cap before and after each arc
const AIR_EXIT = 0.04;     // rad, air moves start and end along the lead-out and lead-in
const AIR_BLEND = 0.08;    // rad, corner tolerance of air moves

const norm = (a) => { const n = Math.hypot(a[0], a[1], a[2]); return [a[0] / n, a[1] / n, a[2] / n]; };
const axpy = (a, b, k) => [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const smoother = (x) => (x <= 0 ? 0 : x >= 1 ? 1 : x * x * x * (x * (6 * x - 15) + 10));

// Seam frame: x along the seam (t), z the torch's work direction on the
// bisector of the plates (d), y across the joint (the weave). The TCP leans
// forward by the push angle a, z = cos a d + sin a t, and is rolled about z
// by the seam's roll. The tool-frame limits use the seam frame: the TCP
// frame turned back by -roll about z, then by -a about y (`frameRpy`).
export function seamFrame(seam) {
  const t = norm(sub(seam.to, seam.from));
  const d = norm(seam.normals[0].map((v, i) => -(v + seam.normals[1][i])));
  const w = cross(d, t);
  const a = PUSH_ANGLE, g = seam.roll ?? 0;
  const z = axpy(d.map((v) => v * Math.cos(a)), t, Math.sin(a));
  const x = axpy(t.map((v) => v * Math.cos(a)), d, -Math.sin(a));
  const y = cross(z, x);
  const c = Math.cos(g), s = Math.sin(g);
  const R = [axpy(x.map((v) => v * c), y, s), axpy(y.map((v) => v * c), x, -s), z];
  return { t, d, w, R, length: Math.hypot(...sub(seam.to, seam.from)), frameRpy: [[0, 0, -g], [0, -a, 0]] };
}

// Weld and skip intervals [u0, u1, weld] along a seam of length L.
export function stitchIntervals(L, stitch) {
  const p = STITCHES[stitch];
  if (!p) return [[0, L, true]];
  const out = [];
  let u = 0;
  while (u < L - 1e-9) {
    const u1 = Math.min(L, u + p[0]);
    out.push([u, u1, true]);
    if (u1 >= L - 1e-9) break;
    const u2 = Math.min(L, u1 + p[1]);
    out.push([u1, u2, false]);
    u = u2;
  }
  // End on a weld: drop a trailing skip and a sliver.
  while (out.length > 1 && (!out.at(-1)[2] || out.at(-1)[1] - out.at(-1)[0] < 0.005)) out.pop();
  out.at(-1)[1] = Math.max(out.at(-1)[1], out.at(-1)[0]);
  return out;
}

export function createPlanner({ vegam }) {
  const chain = buildVegamChain(vegam);
  // One model per distinct seam frame (torch roll), shared by its seams.
  const frameModels = new Map();
  const seamModel = SEAMS.map((seam) => {
    const rpy = seamFrame(seam).frameRpy;
    const key = JSON.stringify(rpy);
    if (!frameModels.has(key)) frameModels.set(key, vegam.RobotModel.fromChain(robotChain(rpy)));
    return frameModels.get(key);
  });
  const boxes = cellBoxes();

  // ---------------------------------------------------------------------------
  // Geometry: joint samples, path positions and zones.

  function buildProgram(settings) {
    const s = { ...DEFAULT_SETTINGS, ...settings };
    const Q = [], S = [], P = [], kinds = [];
    const zones = [];  // { kind: weld | skip | lead, seam, s0, s1, u0, u1 }
    const arcs = [];
    let prevP = null;
    // Path position: TCP distance and joint motion; on the seams, the
    // distance along the seam (`ds`), so that the speed along the seam is s'
    // whatever the weave does.
    const push = (q, p, kind, ds) => {
      if (Q.length) {
        const dq = Math.hypot(...q.map((v, i) => v - Q.at(-1)[i]));
        const dp = Math.hypot(...sub(p, prevP));
        S.push(S.at(-1) + (ds ?? Math.hypot(dp, Q_WEIGHT * dq)));
      } else S.push(0);
      Q.push(Array.from(q));
      P.push(p);
      kinds.push(kind);
      prevP = p;
    };
    // Cartesian samples with a fixed orientation, each solved from the last.
    // The seam being planned, for error messages.
    let current = '';
    const follow = (points, R, kind, seed) => {
      let q = seed;
      const out = [];
      for (const p of points) {
        const r = ik({ p, R }, q);
        if (!r.ok) throw new Error(`the torch cannot reach the ${current} seam`);
        q = Array.from(r.q);
        const c = collision(q, boxes);
        if (c) throw new Error(`on the ${current} seam, the ${c.robot} hits the ${c.obstacle}`);
        out.push(q);
      }
      return out;
    };
    // First pose on a seam: tried from the current pose and a few others.
    const seeds = (q) => [q, HOME, [0.2, 0.3, -0.4, 1, 1, 0], [-0.2, 0.3, -0.4, -1, 1, 0], [0, 0.3, -0.6, 0, -1, 0]];
    const solveFirst = (p, R, q0) => {
      for (const q of seeds(q0)) {
        const r = ik({ p, R }, q);
        if (r.ok && !collision(r.q, boxes)) return Array.from(r.q);
      }
      throw new Error(`the torch cannot reach the ${current} seam`);
    };

    let q = HOME;
    let last = null;  // previous lead-out: { q, tangent }
    push(HOME, translation(linkPoses(HOME).tcp), 'air');
    SEAMS.forEach((seam, k) => {
      current = seam.name;
      const f = seamFrame(seam);
      const lambda = s.travel / s.frequency;
      const leadIn = [], leadOut = [];
      // Quarter ellipses: tangent to the seam at its ends, then straight off
      // the joint (along -d) at the far end.
      for (let i = 0; i <= LEAD.n; ++i) {
        const th = (Math.PI / 2) * i / LEAD.n, c = Math.cos(th), sn = Math.sin(th);
        leadIn.push(axpy(axpy(seam.from, f.t, -seam.lead[0] * c), f.d, -LEAD.up * (1 - sn)));
        leadOut.push(axpy(axpy(seam.to, f.t, seam.lead[1] * sn), f.d, -LEAD.up * (1 - c)));
      }
      const qIn0 = solveFirst(leadIn[0], f.R, q);
      const qLead = follow(leadIn, f.R, 'lead', qIn0);
      // Air move from the last pose to the start of the lead-in.
      airMove(last ?? { q: HOME, tangent: null }, { q: qLead[0], tangent: tangentOf(qLead, leadIn, 0), name: `${seam.name} seam` }, push);
      const sLead = S.at(-1);
      for (let i = 1; i < qLead.length; ++i) push(qLead[i], leadIn[i], 'lead');
      zones.push({ kind: 'lead', seam: k, s0: sLead, s1: S.at(-1) });

      // The seam: stitches, with the weave faded in and out on each weld.
      const intervals = stitchIntervals(f.length, s.stitch);
      const amp = (u) => {
        if (!s.weave) return 0;
        for (const [u0, u1, weld] of intervals) {
          if (!weld || u < u0 || u > u1) continue;
          const ramp = Math.min(lambda / 2, (u1 - u0) / 4);
          return s.amplitude * smoother((u - u0) / ramp) * smoother((u1 - u) / ramp);
        }
        return 0;
      };
      const step = s.weave ? Math.min(lambda / KNOTS_PER_WEAVE, 0.003) : 0.003;
      for (const [u0, u1, weld] of intervals) {
        const n = Math.max(2, Math.ceil((u1 - u0) / (weld ? step : 0.01)));
        const pts = [];
        for (let i = 1; i <= n; ++i) {
          const u = u0 + (u1 - u0) * i / n;
          pts.push(axpy(axpy(seam.from, f.t, u), f.w, amp(u) * Math.sin(2 * Math.PI * u / lambda)));
        }
        const s0 = S.at(-1);
        const qs = follow(pts, f.R, weld ? 'weld' : 'skip', Q.at(-1));
        qs.forEach((qq, i) => push(qq, pts[i], weld ? 'weld' : 'skip', (u1 - u0) / n));
        zones.push({ kind: weld ? 'weld' : 'skip', seam: k, s0, s1: S.at(-1), u0, u1 });
        if (weld) arcs.push({ seam: k, s0, s1: S.at(-1), length: u1 - u0 });
      }
      const qOut = follow(leadOut.slice(1), f.R, 'lead', Q.at(-1));
      const sOut = S.at(-1);
      qOut.forEach((qq, i) => push(qq, leadOut[i + 1], 'lead'));
      zones.push({ kind: 'lead', seam: k, s0: sOut, s1: S.at(-1) });
      q = Q.at(-1);
      last = { q, tangent: tangentOf(qOut, leadOut.slice(1), qOut.length - 1) };
    });
    airMove(last, { q: HOME, tangent: null }, push);
    return { Q, S, P, kinds, zones, arcs, settings: s };
  }

  // dq per unit of path position at sample i of a Cartesian piece.
  function tangentOf(qs, ps, i) {
    const a = Math.max(0, i - 1), b = Math.min(qs.length - 1, i + 1);
    const dq = qs[b].map((v, j) => v - qs[a][j]);
    const dp = Math.hypot(...sub(ps[b], ps[a]));
    const ds = Math.hypot(dp, Q_WEIGHT * Math.hypot(...dq));
    return dq.map((v) => v / ds);
  }

  // Joint-space air move from a.q to b.q, leaving and arriving along the
  // tangents of the lead-out and lead-in: straight joint segments with
  // blended corners (vegam's blendedWaypoints) through via poses raised
  // until the robot and the torch clear the cell, sampled for the path.
  function airMove(a, b, push) {
    const unit = (v) => { const m = Math.hypot(...v); return v.map((x) => x / m); };
    const viaOf = (q, lift) => {
      const T = linkPoses(q).tcp;
      const R = [[T[0], T[4], T[8]], [T[1], T[5], T[9]], [T[2], T[6], T[10]]];
      const r = ik({ p: axpy(translation(T), [0, 0, 1], lift), R }, q);
      return r.ok ? Array.from(r.q) : null;
    };
    // Along the tangent for a short way, so the move starts and ends smoothly.
    const exit = a.tangent ? unit(a.tangent).map((v, j) => a.q[j] + AIR_EXIT * v) : null;
    const entry = b.tangent ? unit(b.tangent).map((v, j) => b.q[j] - AIR_EXIT * v) : null;
    let last = null;
    for (let lift = 0; lift <= LIFT_MAX + 1e-9; lift += LIFT_STEP) {
      const va = lift ? viaOf(exit ?? a.q, lift) : null, vb = lift ? viaOf(entry ?? b.q, lift) : null;
      if (lift && (!va || !vb)) continue;
      const knots = [a.q, exit, va, vb, entry, b.q].filter(Boolean);
      const samples = blended(knots);
      last = null;
      for (const qq of samples) {
        const c = collision(qq, boxes);
        if (c) { last = c; break; }
      }
      if (!last) {
        for (const qq of samples.slice(1)) push(qq, translation(linkPoses(qq).tcp), 'air');
        return;
      }
    }
    throw new Error(`no collision-free air move to the ${b.name ?? 'ready pose'}: the ${last.robot} hits the ${last.obstacle}`);
  }

  // Samples every AIR_STEP (joint-space path length) of a blended path through knots.
  function blended(knots) {
    const path = vegam.Path.blendedWaypoints(knots.flat(), DOF, AIR_BLEND);
    try {
      const [s0, s1] = Array.from(path.interval());
      const n = Math.max(4, Math.ceil((s1 - s0) / AIR_STEP));
      const q = path.eval(Float64Array.from({ length: n + 1 }, (_, i) => s0 + (s1 - s0) * i / n), 0);
      return Array.from({ length: n + 1 }, (_, i) => Array.from(q.subarray(i * DOF, (i + 1) * DOF)));
    } finally {
      path.delete();
    }
  }

  // ---------------------------------------------------------------------------
  // Time parameterization.

  // Piecewise-constant scale over the path: zones [s0, s1, value], OFF elsewhere.
  function schedule(list, sEnd, off = OFF) {
    const S = [], V = [];
    const sorted = [...list].sort((a, b) => a[0] - b[0]);
    let s = 0;
    for (const [s0, s1, v] of sorted) {
      if (s0 > s) { S.push(s, s0); V.push(off, off); }
      S.push(s0, s1);
      V.push(v, v);
      s = s1;
    }
    if (s < sEnd) { S.push(s, sEnd); V.push(off, off); }
    return { s: S, v: V };
  }

  // Joint speed scale per seam for the joint-only plan: the seam takes as
  // long as at the travel speed when the joint speeds alone bind.
  function jointScales(prog) {
    const { Q, S, zones, settings: s } = prog;
    const out = new Map();
    for (const z of zones) {
      if (z.kind !== 'weld') continue;
      let cost = 0;
      for (let i = 1; i < S.length; ++i) {
        if (S[i] <= z.s0 || S[i - 1] >= z.s1) continue;
        let m = 0;
        for (let j = 0; j < DOF; ++j) m = Math.max(m, Math.abs(Q[i][j] - Q[i - 1][j]) / LIMITS.velocity[j]);
        cost += m;  // time at unit scale
      }
      out.set(z, Math.min(1, cost * s.travel / (z.u1 - z.u0)));
    }
    return out;
  }

  function addLimits(c, mode, prog) {
    const { zones, settings: s } = prog;
    const sEnd = prog.S.at(-1);
    // Speed and jerk zones of the seams that use `model` (all with null).
    const zonesOf = (model) => {
      const speed = [], jerk = [];
      for (const z of zones) {
        if (model && seamModel[z.seam] !== model) continue;
        // The cap holds a little before and after each arc, so the plan is
        // at the travel speed when the arc starts and until it stops.
        if (z.kind === 'weld') speed.push([z.s0 - CAP_MARGIN, z.s1 + CAP_MARGIN, s.travel]);
        if (z.kind === 'skip') speed.push([z.s0 + CAP_MARGIN, z.s1 - CAP_MARGIN, s.skipSpeed]);
        if (z.kind !== 'lead') jerk.push([z.s0, z.s1, 1]);
      }
      return { speed, jerk };
    };
    const joint = [];
    if (mode === 'joint') {
      const k = jointScales(prog);
      for (const z of zones) {
        if (z.kind === 'weld') joint.push([z.s0, z.s1, k.get(z)]);
        if (z.kind === 'skip') joint.push([z.s0, z.s1, Math.min(1, k.get(zones.find((w) => w.kind === 'weld' && w.seam === z.seam)) * s.skipSpeed / s.travel)]);
      }
      c.jointVelocity(LIMITS.velocity, schedule(joint, sEnd, 1));
    } else {
      c.jointVelocity(LIMITS.velocity);
    }
    c.jointAcceleration(LIMITS.acceleration);
    c.jointJerk(LIMITS.jerk);
    if (mode === 'frame') {
      // Along the seam only (x), in each seam's own frame.
      for (const model of frameModels.values()) {
        const { speed, jerk } = zonesOf(model);
        if (!speed.length) continue;
        c.toolFrameVelocity(model, 1, { axes: [0] }, schedule(speed, sEnd));
        c.toolFrameJerk(model, s.jerk, {}, schedule(jerk, sEnd));
      }
    } else if (mode === 'norm') {
      const { speed, jerk } = zonesOf(null);
      c.toolVelocityNorm(chain, 1, schedule(speed, sEnd));
      c.toolJerkNorm(chain, s.jerk, schedule(jerk, sEnd));
    }
  }

  // Grid: about GRID_PER_WEAVE points per weave stroke on the seams (every
  // GRID_STEP m without a weave), every other sample in the air.
  function gridOf(prog) {
    const { S, P, kinds, settings: s } = prog;
    const step = s.weave ? s.travel / s.frequency / GRID_PER_WEAVE : GRID_STEP;
    const g = [S[0]];
    let lastP = P[0];
    for (let i = 1; i < S.length; ++i) {
      const end = i === S.length - 1 || kinds[i] !== kinds[i + 1] || kinds[i] !== kinds[i - 1];
      const keep = kinds[i] === 'air' ? i % 2 === 0 : Math.hypot(...sub(P[i], lastP)) >= step * 0.999;
      if (end || keep) { g.push(S[i]); lastP = P[i]; }
    }
    // Dense around the ends of the seams and stitches, where the limits change.
    for (const z of prog.zones) {
      if (z.kind === 'lead') continue;
      for (const e of [z.s0, z.s1]) for (const d of EDGE) g.push(e - d, e + d);
    }
    const sEnd = S.at(-1);
    g.sort((a, b) => a - b);
    const out = [0];
    for (const v of g) if (v > out.at(-1) + MIN_GRID_GAP && v < sEnd - MIN_GRID_GAP) out.push(v);
    out.push(sEnd);
    return out;
  }

  function plan(prog, mode, { sample = true } = {}) {
    const path = vegam.Path.cubicSpline(prog.Q.flat(), DOF, 'not-a-knot', prog.S);
    const c = new vegam.Constraints();
    try {
      addLimits(c, mode, prog);
      const grid = gridOf(prog);
      const r = vegam.plan(path, c, { algorithm: 'toppra3', gridpoints: grid });
      if (r.path) r.path.delete();
      if (r.bestAttempt) r.bestAttempt.delete();
      if (!r.ok) throw new Error(`${mode}: ${r.status} ${r.message}`);
      const out = { mode, gridpoints: grid.length, duration: r.duration, computeTime: r.computeTime, limiting: r.limitingConstraint };
      out.arcs = prog.arcs.map((a) => ({
        seam: a.seam, length: a.length, on: r.trajectory.timeAtPathPosition(a.s0), off: r.trajectory.timeAtPathPosition(a.s1),
      }));
      if (sample) Object.assign(out, measure(r.trajectory.sample(SAMPLE_DT), prog, mode));
      r.trajectory.delete();
      return out;
    } finally {
      c.delete();
      path.delete();
    }
  }

  // Samples for playback and plots: joints, TCP, seam-frame motion, zone,
  // and how close each limit is.
  function measure(smp, prog, mode) {
    const n = smp.t.length;
    const { settings: s } = prog;
    const frames = new Map([...frameModels.values()].map((m) => [m, m.toolFrameStates(smp.q, smp.qd, smp.qdd, smp.qddd)]));
    const world = chain.toolStates(smp.q, smp.qd, smp.qdd, smp.qddd);
    const zone = new Int16Array(n).fill(-1);
    let zi = 0;
    const zones = prog.zones;
    for (let i = 0; i < n; ++i) {
      while (zi < zones.length && smp.s[i] > zones[zi].s1) ++zi;
      if (zi < zones.length && smp.s[i] >= zones[zi].s0) zone[i] = zi;
    }
    const tcp = new Float32Array(3 * n), travel = new Float32Array(n), cross = new Float32Array(n), speed = new Float32Array(n);
    const ratio = { velocity: new Float32Array(n), acceleration: new Float32Array(n), jerk: new Float32Array(n),
      travel: new Float32Array(n), torchJerk: new Float32Array(n) };
    for (let i = 0; i < n; ++i) {
      const z = zone[i] >= 0 ? zones[zone[i]] : null;
      const frame = frames.get(seamModel[z ? z.seam : 0]);
      const f = frame.subarray(12 * i, 12 * i + 12), w = world.subarray(12 * i, 12 * i + 12);
      tcp.set(f.subarray(0, 3), 3 * i);
      travel[i] = f[3];
      cross[i] = f[4];
      speed[i] = Math.hypot(w[3], w[4], w[5]);
      let v = 0, a = 0, j = 0;
      for (let k = 0; k < DOF; ++k) {
        v = Math.max(v, Math.abs(smp.qd[i * DOF + k]) / LIMITS.velocity[k]);
        a = Math.max(a, Math.abs(smp.qdd[i * DOF + k]) / LIMITS.acceleration[k]);
        j = Math.max(j, Math.abs(smp.qddd[i * DOF + k]) / LIMITS.jerk[k]);
      }
      ratio.velocity[i] = v;
      ratio.acceleration[i] = a;
      ratio.jerk[i] = j;
      if (z && (z.kind === 'weld' || z.kind === 'skip')) {
        const cap = z.kind === 'weld' ? s.travel : s.skipSpeed;
        ratio.travel[i] = (mode === 'norm' ? speed[i] : Math.abs(f[3])) / cap;
        ratio.torchJerk[i] = (mode === 'norm' ? Math.hypot(w[9], w[10], w[11]) : Math.max(Math.abs(f[9]), Math.abs(f[10]), Math.abs(f[11]))) / s.jerk;
      }
    }
    // Travel speed within 5% of the target, over the welded length.
    let good = 0, total = 0;
    for (let i = 1; i < n; ++i) {
      const z = zone[i] >= 0 ? zones[zone[i]] : null;
      if (!z || z.kind !== 'weld') continue;
      const du = Math.abs(travel[i]) * (smp.t[i] - smp.t[i - 1]);
      total += du;
      if (Math.abs(Math.abs(travel[i]) / s.travel - 1) <= 0.05) good += du;
    }
    return { t: smp.t, q: smp.q, s: smp.s, tcp, travel, cross, speed, zone, ratio, uniformity: total ? good / total : 0 };
  }

  // Every mode for the given settings.
  function planAll(settings) {
    const prog = buildProgram(settings);
    const out = { zones: prog.zones, profiles: {} };
    for (const mode of MODES) out.profiles[mode] = plan(prog, mode);
    return out;
  }

  return { buildProgram, plan, planAll, seamModel, chain };
}
