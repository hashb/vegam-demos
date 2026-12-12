// UR5 kinematics of VAMP's UR5 model (resources/ur5/ur5.urdf in VAMP): the
// robot base sits on a 0.9144 m pedestal, turned 90 degrees about z.
// Works in the browser, in web workers and in Node.js (no three.js).

// URDF chain: [xyz, rpy, axis] per joint; axis null for fixed joints.
export const UR5_CHAIN = [
  { xyz: [0, 0, 0.9144], rpy: [0, 0, 1.57], axis: null, link: 'base' },
  { xyz: [0, 0, 0.089159], rpy: [0, 0, 0], axis: [0, 0, 1], link: 'shoulder' },
  { xyz: [0, 0.13585, 0], rpy: [0, Math.PI / 2, 0], axis: [0, 1, 0], link: 'upperarm' },
  { xyz: [0, -0.1197, 0.425], rpy: [0, 0, 0], axis: [0, 1, 0], link: 'forearm' },
  { xyz: [0, 0, 0.39225], rpy: [0, Math.PI / 2, 0], axis: [0, 1, 0], link: 'wrist1' },
  { xyz: [0, 0.093, 0], rpy: [0, 0, 0], axis: [0, 0, 1], link: 'wrist2' },
  { xyz: [0, 0, 0.09465], rpy: [0, 0, 0], axis: [0, 1, 0], link: 'wrist3' },
];

// wrist_3_link -> tool0 (flange, z out of the flange).
export const TOOL0 = { xyz: [0, 0.0823, 0], rpy: [-Math.PI / 2, 0, 0] };

// Suction tool, along tool0's z: the length of VAMP's collision model of the
// Robotiq gripper (FT sensor + gripper, about 0.21 m) so the planner keeps
// the tool clear of obstacles. The cup tip is the tool centre point (TCP).
export const TCP_OFFSET = 0.215;

export const JOINT_NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3'];
export const DOF = 6;

// ---------------------------------------------------------------------------
// 4x4 homogeneous transforms, row-major Float64Array(16).

export function matMul(a, b, out = new Float64Array(16)) {
  const r = out === a || out === b ? new Float64Array(16) : out;
  for (let i = 0; i < 4; ++i)
    for (let j = 0; j < 4; ++j) {
      let s = 0;
      for (let k = 0; k < 4; ++k) s += a[i * 4 + k] * b[k * 4 + j];
      r[i * 4 + j] = s;
    }
  if (r !== out) out.set(r);
  return out;
}

export function fromXyzRpy(xyz, rpy) {
  const [r, p, y] = rpy;
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p);
  const cy = Math.cos(y), sy = Math.sin(y);
  // R = Rz(y) Ry(p) Rx(r)
  return Float64Array.from([
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
    -sp, cp * sr, cp * cr, xyz[2],
    0, 0, 0, 1,
  ]);
}

function axisAngle(axis, a) {
  const [x, y, z] = axis;
  const c = Math.cos(a), s = Math.sin(a), t = 1 - c;
  return Float64Array.from([
    t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0,
    t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0,
    t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0,
    0, 0, 0, 1,
  ]);
}

const ORIGINS = UR5_CHAIN.map((j) => fromXyzRpy(j.xyz, j.rpy));
const TOOL0_T = fromXyzRpy(TOOL0.xyz, TOOL0.rpy);
const TCP_T = matMul(TOOL0_T, fromXyzRpy([0, 0, TCP_OFFSET], [0, 0, 0]));

// World transforms of every link (7: base + 6 joints), then the flange and the TCP.
export function linkPoses(q) {
  const out = [];
  let T = new Float64Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
  let i = 0;
  for (let k = 0; k < UR5_CHAIN.length; ++k) {
    T = matMul(T, ORIGINS[k]);
    if (UR5_CHAIN[k].axis) T = matMul(T, axisAngle(UR5_CHAIN[k].axis, q[i++]));
    out.push(T);
  }
  const flange = matMul(T, TOOL0_T);
  return { links: out, flange, tcp: matMul(T, TCP_T) };
}

export function tcpPose(q) {
  return linkPoses(q).tcp;
}

// The chain of vegam's SerialChain, ending at the TCP.
export function buildVegamChain(vegam) {
  const chain = new vegam.SerialChain();
  for (const j of UR5_CHAIN) {
    if (j.axis) chain.addRevolute(j.xyz, j.rpy, j.axis);
    else chain.addFixed(j.xyz, j.rpy);
  }
  chain.addFixed(TOOL0.xyz, TOOL0.rpy);
  chain.addFixed([0, 0, TCP_OFFSET], [0, 0, 0]);
  return chain;
}

// ---------------------------------------------------------------------------
// Inverse kinematics of the TCP: position and approach direction (tool z),
// with the rotation about the approach left free (suction cup). Damped least
// squares from a seed; the free rotation and redundancy resolve to the
// configuration closest to the seed.

const col = (T, c) => [T[c], T[4 + c], T[8 + c]];
const pos = (T) => [T[3], T[7], T[11]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm = (a) => Math.hypot(a[0], a[1], a[2]);

function taskError(q, target, approach) {
  const T = tcpPose(q);
  const ep = sub(target, pos(T));
  const z = col(T, 2);
  const eo = cross(z, approach);  // rotates z onto approach
  return { ep, eo, z };
}

// Solve 5x5 or 6x6 linear system (A x = b) by Gaussian elimination.
function solve(A, b) {
  const n = b.length;
  const M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; ++c) {
    let p = c;
    for (let r = c + 1; r < n; ++r) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    [M[c], M[p]] = [M[p], M[c]];
    const d = M[c][c];
    if (Math.abs(d) < 1e-14) return null;
    for (let r = 0; r < n; ++r) {
      if (r === c) continue;
      const f = M[r][c] / d;
      for (let k = c; k <= n; ++k) M[r][k] -= f * M[c][k];
    }
  }
  return M.map((r, i) => r[n] / r[i]);
}

export function ik(target, approach, seed, { iterations = 100, tol = 1e-6, limits = Math.PI } = {}) {
  const a = approach.map((v) => v / norm(approach));
  const q = Float64Array.from(seed);
  const h = 1e-6;
  for (let it = 0; it < iterations; ++it) {
    const e0 = taskError(q, target, a);
    const err = [...e0.ep, ...e0.eo];
    const en = Math.hypot(...err);
    if (en < tol) return { q, ok: true, error: en };
    // Numeric Jacobian (6 x 6) of the error.
    const J = Array.from({ length: 6 }, () => new Array(6).fill(0));
    for (let j = 0; j < 6; ++j) {
      const qj = q[j];
      q[j] = qj + h;
      const e1 = taskError(q, target, a);
      q[j] = qj;
      const d = [...e1.ep, ...e1.eo].map((v, i) => (v - err[i]) / h);
      for (let i = 0; i < 6; ++i) J[i][j] = -d[i];
    }
    // dq = J^T (J J^T + l^2 I)^-1 err
    const lambda2 = 1e-4 + (en > 0.1 ? 1e-2 : 0);
    const JJt = Array.from({ length: 6 }, (_, i) =>
      Array.from({ length: 6 }, (_, k) => J[i].reduce((s, v, j) => s + v * J[k][j], 0) + (i === k ? lambda2 : 0)));
    const y = solve(JJt, err);
    if (!y) break;
    let step = 0;
    const dq = new Array(6).fill(0);
    for (let j = 0; j < 6; ++j) {
      for (let i = 0; i < 6; ++i) dq[j] += J[i][j] * y[i];
      step = Math.max(step, Math.abs(dq[j]));
    }
    const scale = step > 0.3 ? 0.3 / step : 1;
    for (let j = 0; j < 6; ++j) q[j] = Math.max(-limits, Math.min(limits, q[j] + scale * dq[j]));
  }
  const e = taskError(q, target, a);
  const en = Math.hypot(...e.ep, ...e.eo);
  return { q, ok: en < 1e-4, error: en };
}

// Straight TCP line from `from` to `to` (approach direction fixed), as the
// fewest joint configurations whose joint-space interpolation stays within
// `tol` metres of the line (bisection), starting from `seed` (a solution at
// `from`). Few waypoints keep the blended path smooth.
export function linearIk(from, to, approach, seed, tol = 0.0005) {
  const at = (w) => [0, 1, 2].map((i) => from[i] + w * (to[i] - from[i]));
  const r0 = ik(from, approach, seed);
  if (!r0.ok) return null;
  const r1 = ik(to, approach, r0.q);
  if (!r1.ok) return null;
  const out = [Array.from(r0.q)];
  const rec = (w0, q0, w1, q1, depth) => {
    const wm = (w0 + w1) / 2;
    const qm = q0.map((v, i) => (v + q1[i]) / 2);
    const pm = translation(tcpPose(qm));
    const dev = norm(sub(pm, at(wm)));
    if (dev > tol && depth < 8) {
      const r = ik(at(wm), approach, qm);
      if (!r.ok) return false;
      const q = Array.from(r.q);
      if (!rec(w0, q0, wm, q, depth + 1)) return false;
      return rec(wm, q, w1, q1, depth + 1);
    }
    out.push(q1);
    return true;
  };
  if (!rec(0, out[0], 1, Array.from(r1.q), 0)) return null;
  return out;
}

export { pos as translation, col as column, dot, norm, sub, cross };
const translation = pos;
