// UR5 with an inspection camera on the flange: kinematics, inverse
// kinematics of the full camera pose and the chains for vegam. Works in the
// browser, in web workers and in Node.js (no three.js). The arm is the UR5
// of the bin-picking demo (bin-picking/kinematics.js): on a 0.9144 m
// pedestal at the world origin.

import { UR5_CHAIN, TOOL0, DOF, matMul, fromXyzRpy } from '../bin-picking/kinematics.js';

export { DOF };

// Camera on the flange, along its axis: mount, body, lens and ring light.
// The camera frame is at the lens's optical centre with z along the optical
// axis (out of the flange), x to the right of the image and y down, as the
// pinhole model of the extension (ext/image_velocity.hpp) expects.
export const CAMERA_MOUNT = {
  plate: 0.012, body: 0.075, lens: 0.05, ring: 0.012,
  offset: 0.012 + 0.075 + 0.035,  // m, flange to the optical centre
};

const JOINT_LIMIT = 2 * Math.PI;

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
export const CAMERA_T = fromXyzRpy([0, 0, CAMERA_MOUNT.offset], [0, 0, 0]);

// World transforms (row-major 4x4) of every link (base + 6 joints), the
// flange and the camera frame.
export function linkPoses(q) {
  const links = [];
  let T = Float64Array.from([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
  let i = 0;
  for (let k = 0; k < UR5_CHAIN.length; ++k) {
    T = matMul(T, ORIGINS[k]);
    if (UR5_CHAIN[k].axis) T = matMul(T, axisAngle(UR5_CHAIN[k].axis, q[i++]));
    links.push(T);
  }
  const flange = matMul(T, TOOL0_T);
  return { links, flange, camera: matMul(flange, CAMERA_T) };
}

export const cameraPose = (q) => linkPoses(q).camera;
export const translation = (T) => [T[3], T[7], T[11]];
export const column = (T, c) => [T[c], T[4 + c], T[8 + c]];

// The chain for vegam.RobotModel.fromChain (kinematics only): world to the
// camera frame.
export function robotChain() {
  return [
    ...UR5_CHAIN.map((j) => (j.axis
      ? { type: 'revolute', xyz: j.xyz, rpy: j.rpy, axis: j.axis }
      : { type: 'fixed', xyz: j.xyz, rpy: j.rpy })),
    { type: 'fixed', xyz: TOOL0.xyz, rpy: TOOL0.rpy },
    { type: 'fixed', xyz: [0, 0, CAMERA_MOUNT.offset], rpy: [0, 0, 0] },
  ];
}

// vegam's SerialChain to the camera (built-in tool limits, world axes).
export function buildVegamChain(vegam) {
  const chain = new vegam.SerialChain();
  for (const j of UR5_CHAIN) {
    if (j.axis) chain.addRevolute(j.xyz, j.rpy, j.axis);
    else chain.addFixed(j.xyz, j.rpy);
  }
  chain.addFixed(TOOL0.xyz, TOOL0.rpy);
  chain.addFixed([0, 0, CAMERA_MOUNT.offset], [0, 0, 0]);
  return chain;
}

// ---------------------------------------------------------------------------
// Inverse kinematics of the full camera pose: damped least squares with the
// geometric Jacobian, from a seed (the closest solution to it).

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

function solve6(A, b) {
  const n = 6;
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

// Joint axes of the links in UR5_CHAIN order (the revolute ones).
const AXES = UR5_CHAIN.map((j, k) => (j.axis ? k : -1)).filter((k) => k >= 0);

// target: { p: [x, y, z], R: [x axis, y axis, z axis] } of the camera frame.
export function ik(target, seed, { iterations = 120, tol = 1e-7 } = {}) {
  const q = Float64Array.from(seed);
  let err = Infinity;
  for (let it = 0; it < iterations; ++it) {
    const { links, camera } = linkPoses(q);
    const p = translation(camera);
    const ep = sub(target.p, p);
    const eo = [0, 0, 0];
    for (let c = 0; c < 3; ++c) {
      const v = cross(column(camera, c), target.R[c]);
      for (let k = 0; k < 3; ++k) eo[k] += 0.5 * v[k];
    }
    const e = [...ep, ...eo];
    err = Math.hypot(...e);
    if (err < tol) return { q, ok: true, error: err };
    // Joint i turns about its world axis through the origin of its link.
    const J = Array.from({ length: 6 }, () => new Array(6).fill(0));
    for (let i = 0; i < DOF; ++i) {
      const L = links[AXES[i]];
      const a = UR5_CHAIN[AXES[i]].axis;
      const w = [0, 1, 2].map((r) => L[r * 4] * a[0] + L[r * 4 + 1] * a[1] + L[r * 4 + 2] * a[2]);
      const v = cross(w, sub(p, translation(L)));
      for (let r = 0; r < 3; ++r) { J[r][i] = v[r]; J[3 + r][i] = w[r]; }
    }
    const lambda2 = err > 0.05 ? 1e-2 : 1e-5;
    const JJt = Array.from({ length: 6 }, (_, r) =>
      Array.from({ length: 6 }, (_, k) => J[r].reduce((s, x, j) => s + x * J[k][j], 0) + (r === k ? lambda2 : 0)));
    const y = solve6(JJt, e);
    if (!y) break;
    let step = 0;
    const dq = new Array(6).fill(0);
    for (let j = 0; j < 6; ++j) {
      for (let r = 0; r < 6; ++r) dq[j] += J[r][j] * y[r];
      step = Math.max(step, Math.abs(dq[j]));
    }
    const k = step > 0.25 ? 0.25 / step : 1;
    for (let j = 0; j < 6; ++j) q[j] = Math.min(JOINT_LIMIT, Math.max(-JOINT_LIMIT, q[j] + k * dq[j]));
  }
  return { q, ok: err < 1e-5, error: err };
}

export { cross, sub };
