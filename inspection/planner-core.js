// Motion planning of the inspection tour. Runs in a web worker and in
// Node.js for tests.
//
// The tour is one path: from the ready pose through every capture pose and
// back. The camera position and the point it looks at follow smooth curves
// through the capture poses (centripetal Catmull-Rom), so the camera keeps
// moving and turning through each capture; inverse kinematics of every
// sample gives the joint path, a cubic spline for vegam.
//
// Three ways to time it:
//
//   image: fly-by with the extension's image-space velocity limit
//          (ext/image_velocity.hpp): around each capture the pixel speed of
//          points across the field of view stays under blur / exposure,
//          whatever mix of camera motion and rotation causes it. Full speed
//          between captures.
//   tool:  fly-by with vegam's built-in camera speed limit around each
//          capture, at the speed that gives the blur budget for a flat
//          target straight ahead at the capture's standoff. It ignores the
//          camera's rotation and the depth of the scene.
//   stop:  stop and go: the robot stops at each capture, waits for the
//          vibration to settle and takes the image. Rest-to-rest plans.

import { ik, cameraPose, translation, robotChain, buildVegamChain, DOF } from './robot.js';
import { CAPTURES, HOME_VIEW, INTRINSICS, LIMITS, SEED, BOARD_TOP, viewPose, frameFrom } from './cell.js';

export const MODES = ['image', 'tool', 'stop'];
export const SAMPLE_DT = 0.01;

export const DEFAULT_SETTINGS = {
  exposure: 300e-6,   // s
  blur: 1,            // px, allowed motion blur
  window: 0.015,      // m of camera path before and after each capture
  cameraAcceleration: 6,  // m/s^2, camera (TCP) acceleration everywhere
  settle: 0.15,       // s, stop and go: wait after stopping before the image
};

const OFF = 1e3;          // scale of a limit that is switched off on part of the path
const STEP = 0.004;       // m, camera path between samples
const TURN_STEP = 0.02;   // rad, camera rotation between samples
const Q_WEIGHT = 0.1;     // m per rad in the path position metric
const GRID_EVERY = 3;     // a gridpoint every other sample
const WINDOW_GRID = 8;    // gridpoints across each capture window
const MIN_GRID_GAP = 1e-4;
const FIELD = 0.8;        // the target points span this fraction of the image
const EDGE = 0.002;       // m, the limits start this far before each window and end this far after it

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const axpy = (a, b, k) => [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]];
const dist = (a, b) => Math.hypot(...sub(a, b));

// Centripetal Catmull-Rom through p1 and p2 (p0 and p3 their neighbours), u in [0, 1].
function catmullRom(p0, p1, p2, p3, u) {
  const knot = (a, b) => Math.max(1e-6, Math.sqrt(dist(a, b)));
  const t1 = knot(p0, p1), t2 = t1 + knot(p1, p2), t3 = t2 + knot(p2, p3);
  const t = t1 + u * (t2 - t1);
  const lerp = (a, b, ta, tb) => a.map((v, k) => ((tb - t) * v + (t - ta) * b[k]) / (tb - ta));
  const A1 = lerp(p0, p1, 0, t1), A2 = lerp(p1, p2, t1, t2), A3 = lerp(p2, p3, t2, t3);
  const B1 = lerp(A1, A2, 0, t2), B2 = lerp(A2, A3, t1, t3);
  return lerp(B1, B2, t1, t2);
}

// Points on the board seen at FIELD of the image from a capture pose: a 3 x 3
// grid (corners, edge middles, centre), the rays through them cut with the
// board's top face. Their pixel speed is what blurs the image.
export function targetPoints(pose, field = FIELD) {
  const { fx, fy, cx, cy } = INTRINSICS;
  const out = [];
  for (const a of [-1, 0, 1])
    for (const b of [-1, 0, 1]) {
      const u = cx * (1 + a * field), v = cy * (1 + b * field);
      const d = [(u - cx) / fx, (v - cy) / fy, 1];
      const w = [0, 1, 2].map((k) => pose.R[0][k] * d[0] + pose.R[1][k] * d[1] + pose.R[2][k] * d[2]);
      const t = (BOARD_TOP - pose.p[2]) / w[2];
      out.push(axpy(pose.p, w, t));
    }
  return out;
}

// Pixel speed at which a flat target straight ahead at `standoff` blurs by
// `blur` px in `exposure`, as a camera speed: the "tool speed cap".
export const speedCap = (s, standoff) => (s.blur / s.exposure) * standoff / INTRINSICS.fx;

export function createPlanner({ vegam }) {
  const model = vegam.RobotModel.fromChain(robotChain());
  const camera = new vegam.Camera(model, INTRINSICS);
  const chain = buildVegamChain(vegam);
  const views = [HOME_VIEW, ...CAPTURES, HOME_VIEW];
  const poses = views.map(viewPose);
  const targets = CAPTURES.map((c, k) => targetPoints(poses[k + 1]));

  // ---------------------------------------------------------------------------
  // Geometry: joint samples, path positions and the capture positions.

  function buildTour() {
    const Q = [], S = [], P = [];
    const at = [];  // sample index of each view
    let q = SEED;
    const push = (qq, p) => {
      if (Q.length) {
        const dq = Math.hypot(...qq.map((v, i) => v - Q.at(-1)[i]));
        S.push(S.at(-1) + Math.hypot(dist(p, P.at(-1)), Q_WEIGHT * dq));
      } else S.push(0);
      Q.push(Array.from(qq));
      P.push(p);
    };
    const solve = (pose, name) => {
      const r = ik(pose, q);
      if (!r.ok) throw new Error(`the camera cannot reach ${name}`);
      q = Array.from(r.q);
      return q;
    };
    const n = views.length;
    const pos = poses.map((p) => p.p), aim = poses.map((p) => p.target);
    solve(poses[0], 'the ready pose');
    push(q, pos[0]);
    at.push(0);
    for (let k = 0; k + 1 < n; ++k) {
      const i0 = Math.max(0, k - 1), i3 = Math.min(n - 1, k + 2);
      const z0 = sub(aim[k], pos[k]), z1 = sub(aim[k + 1], pos[k + 1]);
      const turn = Math.acos(Math.min(1, (z0[0] * z1[0] + z0[1] * z1[1] + z0[2] * z1[2]) / (Math.hypot(...z0) * Math.hypot(...z1))));
      const m = Math.max(4, Math.ceil(dist(pos[k], pos[k + 1]) / STEP), Math.ceil(turn / TURN_STEP));
      const name = views[k + 1].name ?? 'the ready pose';
      for (let i = 1; i <= m; ++i) {
        const u = i / m;
        const p = i === m ? pos[k + 1] : catmullRom(pos[i0], pos[k], pos[k + 1], pos[i3], u);
        const t = i === m ? aim[k + 1] : catmullRom(aim[i0], aim[k], aim[k + 1], aim[i3], u);
        const pose = i === m ? poses[k + 1] : { p, ...frameFrom(sub(t, p), [-1, 0, 0]) };
        push(solve(pose, name), p);
      }
      at.push(Q.length - 1);
    }
    // Captures: views 1 .. n - 2.
    const captures = CAPTURES.map((c, k) => ({ ...c, standoff: poses[k + 1].standoff, index: at[k + 1], s: S[at[k + 1]], points: targets[k] }));
    return { Q, S, P, at, captures };
  }

  // ---------------------------------------------------------------------------
  // Time parameterization.

  // Piecewise-constant scale over the path: zones [s0, s1, value], `off` elsewhere.
  function schedule(list, sEnd, off = OFF) {
    const S = [], V = [];
    const sorted = [...list].sort((a, b) => a[0] - b[0]);
    let s = 0;
    for (const [s0, s1, v] of sorted) {
      const a = Math.max(s, s0), b = Math.min(sEnd, s1);
      if (a > s) { S.push(s, a); V.push(off, off); }
      S.push(a, b);
      V.push(v, v);
      s = b;
    }
    if (s < sEnd) { S.push(s, sEnd); V.push(off, off); }
    return { s: S, v: V };
  }

  const windowOf = (cap, s, sEnd) => [Math.max(0, cap.s - s.window), Math.min(sEnd, cap.s + s.window)];

  function addLimits(c, mode, tour, s, range = null) {
    c.jointVelocity(LIMITS.velocity);
    c.jointAcceleration(LIMITS.acceleration);
    c.jointJerk(LIMITS.jerk);
    c.toolAccelerationNorm(chain, s.cameraAcceleration);
    if (mode === 'stop') return;
    const sEnd = tour.S.at(-1);
    if (mode === 'image') {
      const limit = s.blur / s.exposure;
      for (const cap of tour.captures) {
        const [a, b] = windowOf(cap, s, sEnd);
        c.imageVelocity(camera, cap.points, limit, schedule([[a - EDGE, b + EDGE, 1]], sEnd));
      }
    } else {
      const zones = tour.captures.map((cap) => {
        const [a, b] = windowOf(cap, s, sEnd);
        return [a - EDGE, b + EDGE, speedCap(s, cap.standoff)];
      });
      c.toolVelocityNorm(chain, 1, schedule(zones, sEnd));
    }
  }

  // Grid: every other sample, and WINDOW_GRID points across each capture
  // window with one at the capture itself (the pixel speed limit is an exact
  // bound on s' at gridpoints, so the capture must be one).
  function gridOf(tour, s, mode) {
    const { S } = tour;
    const sEnd = S.at(-1);
    const g = [];
    for (let i = 0; i < S.length; i += GRID_EVERY) g.push(S[i]);
    const keep = new Set([0, sEnd]);
    if (mode !== 'stop')
      for (const cap of tour.captures) {
        const [a, b] = windowOf(cap, s, sEnd);
        for (let k = 0; k <= WINDOW_GRID; ++k) g.push(a + (b - a) * k / WINDOW_GRID);
        g.push(a - EDGE, b + EDGE, a - 2 * EDGE, b + 2 * EDGE);
        keep.add(cap.s);
        g.push(cap.s);
      }
    g.sort((x, y) => x - y);
    const out = [0];
    for (const v of g) {
      if (v <= 0 || v >= sEnd) continue;
      if (v > out.at(-1) + MIN_GRID_GAP) out.push(v);
      else if (keep.has(v)) out[out.length - 1] = v;
    }
    out.push(sEnd);
    return out;
  }

  // One solve over samples [i0, i1] of the tour.
  function solve(tour, mode, s, i0 = 0, i1 = tour.Q.length - 1) {
    const Q = tour.Q.slice(i0, i1 + 1), S = tour.S.slice(i0, i1 + 1).map((v) => v - tour.S[i0]);
    const path = vegam.Path.cubicSpline(Q.flat(), DOF, 'not-a-knot', S);
    const c = new vegam.Constraints();
    try {
      const sub = i0 === 0 && i1 === tour.Q.length - 1 ? tour : { S };
      addLimits(c, mode, sub, s);
      const grid = mode === 'stop' ? gridOf({ S }, s, mode) : gridOf(tour, s, mode);
      const r = vegam.plan(path, c, { algorithm: 'toppra3', gridpoints: grid });
      if (r.path) r.path.delete();
      if (r.bestAttempt) r.bestAttempt.delete();
      if (!r.ok) throw new Error(`${mode}: ${r.status} ${r.message}`);
      return { r, grid: grid.length };
    } finally {
      c.delete();
      path.delete();
    }
  }

  function plan(tour, mode, settings) {
    const s = { ...DEFAULT_SETTINGS, ...settings };
    const t0 = Date.now();
    const out = { mode, settings: s };
    let smp, triggers;
    if (mode !== 'stop') {
      const { r, grid } = solve(tour, mode, s);
      out.gridpoints = grid;
      out.computeTime = r.computeTime;
      out.limiting = r.limitingConstraint;
      const times = tour.captures.map((cap) => r.trajectory.timeAtPathPosition(cap.s));
      const at = r.trajectory.evalAt(Float64Array.from(times));
      triggers = times.map((t, k) => ({ t, q: at.q.slice(k * DOF, (k + 1) * DOF), qd: at.qd.slice(k * DOF, (k + 1) * DOF) }));
      smp = r.trajectory.sample(SAMPLE_DT);
      out.duration = r.duration;
      r.trajectory.delete();
    } else {
      // Rest-to-rest between the views, with a dwell at each capture.
      const parts = [];
      let computeTime = 0, grid = 0;
      for (let k = 0; k + 1 < tour.at.length; ++k) {
        const { r, grid: g } = solve(tour, mode, s, tour.at[k], tour.at[k + 1]);
        computeTime += r.computeTime;
        grid += g;
        parts.push({ smp: r.trajectory.sample(SAMPLE_DT), duration: r.duration, s0: tour.S[tour.at[k]] });
        r.trajectory.delete();
      }
      out.gridpoints = grid;
      out.computeTime = computeTime;
      ({ smp, triggers, duration: out.duration } = joinStops(parts, s));
    }
    Object.assign(out, measure(smp, tour, mode, s));
    out.captures = triggers.map((tr, k) => {
      const cap = tour.captures[k];
      const px = camera.project(tr.q, tr.qd, cap.points);
      let speed = 0;
      for (let i = 0; i < cap.points.length; ++i) speed = Math.max(speed, Math.hypot(px[5 * i + 2], px[5 * i + 3]));
      return { t: tr.t, q: Float64Array.from(tr.q), qd: Float64Array.from(tr.qd), pixelSpeed: speed, blur: speed * s.exposure };
    });
    out.planTime = (Date.now() - t0) / 1000;
    return out;
  }

  // Stop-and-go samples: the parts end to end, holding still for the dwell
  // (settle, then the exposure) at each capture.
  function joinStops(parts, s) {
    const dwell = s.settle + s.exposure;
    const t = [], S = [], q = [], qd = [], qdd = [], qddd = [];
    const triggers = [];
    let offset = 0;
    const zero = new Array(DOF).fill(0);
    const hold = (qq, sv, from, to) => {
      for (let tt = from; tt < to - 1e-9; tt += SAMPLE_DT) {
        t.push(tt); S.push(sv); q.push(...qq); qd.push(...zero); qdd.push(...zero); qddd.push(...zero);
      }
    };
    parts.forEach((part, k) => {
      const m = part.smp.t.length;
      for (let i = 0; i < m; ++i) {
        t.push(offset + part.smp.t[i]);
        S.push(part.s0 + part.smp.s[i]);
        for (const [dst, src] of [[q, part.smp.q], [qd, part.smp.qd], [qdd, part.smp.qdd], [qddd, part.smp.qddd]])
          for (let j = 0; j < DOF; ++j) dst.push(src[i * DOF + j]);
      }
      offset += part.duration;
      if (k + 1 < parts.length) {
        const qq = Array.from(part.smp.q.slice((m - 1) * DOF, m * DOF));
        const sv = part.s0 + part.smp.s[m - 1];
        triggers.push({ t: offset + s.settle + s.exposure / 2, q: qq, qd: zero });
        hold(qq, sv, offset + SAMPLE_DT, offset + dwell);
        offset += dwell;
      }
    });
    const f = (a) => Float64Array.from(a);
    return { smp: { t: f(t), s: f(S), q: f(q), qd: f(qd), qdd: f(qdd), qddd: f(qddd) }, triggers, duration: offset };
  }

  // Samples for playback and plots: joints, camera position and speed, the
  // pixel speed of the nearest capture's targets, and how close each limit is.
  function measure(smp, tour, mode, s) {
    const n = smp.t.length;
    const caps = tour.captures;
    const sEnd = tour.S.at(-1);
    const world = chain.toolStates(smp.q, smp.qd, smp.qdd, smp.qddd);
    // Nearest capture (by path position) and whether the sample is in its window.
    const nearest = new Int16Array(n), inWindow = new Uint8Array(n);
    for (let i = 0; i < n; ++i) {
      let best = 0;
      for (let k = 1; k < caps.length; ++k) if (Math.abs(caps[k].s - smp.s[i]) < Math.abs(caps[best].s - smp.s[i])) best = k;
      nearest[i] = best;
      const [a, b] = windowOf(caps[best], s, sEnd);
      inWindow[i] = smp.s[i] >= a && smp.s[i] <= b ? 1 : 0;
    }
    // Pixel speed of the nearest capture's points, grouped by capture.
    const pixel = new Float32Array(n);
    for (let k = 0; k < caps.length; ++k) {
      const idx = [];
      for (let i = 0; i < n; ++i) if (nearest[i] === k) idx.push(i);
      if (!idx.length) continue;
      const pick = (arr) => Float64Array.from(idx.flatMap((i) => Array.from(arr.subarray(i * DOF, (i + 1) * DOF))));
      const px = camera.project(pick(smp.q), pick(smp.qd), caps[k].points);
      const m = caps[k].points.length;
      idx.forEach((i, j) => {
        let v = 0;
        for (let p = 0; p < m; ++p) {
          const o = 5 * (j * m + p);
          if (px[o + 4] > 0) v = Math.max(v, Math.hypot(px[o + 2], px[o + 3]));
        }
        pixel[i] = v;
      });
    }
    const limitPx = s.blur / s.exposure;
    const cam = new Float32Array(3 * n), speed = new Float32Array(n);
    const ratio = { image: new Float32Array(n), cap: new Float32Array(n), velocity: new Float32Array(n),
      acceleration: new Float32Array(n), jerk: new Float32Array(n), camera: new Float32Array(n) };
    for (let i = 0; i < n; ++i) {
      const w = world.subarray(12 * i, 12 * i + 12);
      cam.set(w.subarray(0, 3), 3 * i);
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
      ratio.camera[i] = Math.hypot(w[6], w[7], w[8]) / s.cameraAcceleration;
      if (inWindow[i]) {
        ratio.image[i] = pixel[i] / limitPx;
        ratio.cap[i] = speed[i] / speedCap(s, caps[nearest[i]].standoff);
      }
    }
    return { t: smp.t, q: smp.q, s: smp.s, cam, speed, pixel, nearest, inWindow, ratio };
  }

  // Every mode for the given settings.
  function planAll(settings) {
    const tour = buildTour();
    const out = { tour, profiles: {} };
    for (const mode of MODES) out.profiles[mode] = plan(tour, mode, settings);
    return out;
  }

  return { buildTour, plan, planAll, camera, model, chain };
}
