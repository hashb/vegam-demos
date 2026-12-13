// FANUC M-20iA with a welding torch: kinematics, inverse kinematics and the
// chain for vegam. Works in the browser, in web workers and in Node.js (no
// three.js). Joint origins, axes, travel and speeds from ROS-Industrial
// fanuc_m20ia_support (m20ia_macro.xacro); see assets/m20ia/README.md.
//
// The robot stands on a riser at the world origin, facing +x.

const DEG = Math.PI / 180;

// [origin xyz, axis, lower, upper, speed] per joint (rad, rad/s).
export const JOINTS = [
  [[0, 0, 0.525], [0, 0, 1], -2.96706, 2.96706, 3.403392],
  [[0.15, 0, 0], [0, 1, 0], -1.745329, 2.792527, 3.054326],
  [[0, 0, 0.79], [0, -1, 0], -3.228859, 4.766843, 3.141593],
  [[0, 0, 0.25], [-1, 0, 0], -3.490658, 3.490658, 6.283185],
  [[0.835, 0, 0], [0, -1, 0], -2.443461, 2.443461, 6.283185],
  [[0.1, 0, 0], [-1, 0, 0], -4.712389, 4.712389, 9.599311],
];
export const DOF = 6;
export const RISER = 0.35;  // m, base_link above the floor
export const JOINT_NAMES = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'];
export const LOWER = JOINTS.map((j) => j[2]);
export const UPPER = JOINTS.map((j) => j[3]);

// link_6 -> tool0 (flange frame, z out of the flange).
export const TOOL0 = { xyz: [0, 0, 0], rpy: [Math.PI, -Math.PI / 2, 0] };

// Welding torch on the flange: a straight body along the flange axis, a neck
// bent by BEND about the flange x axis, and the contact tip with the wire
// stick-out. The TCP is the end of the wire; its z axis runs along the neck,
// its x axis is the flange's.
export const TORCH = {
  body: 0.26,          // m, flange to the bend
  neck: 0.15,          // m, bend to the end of the nozzle
  stickout: 0.015,     // m, wire beyond the nozzle
  bend: -22 * DEG,
  radius: { body: 0.025, neck: 0.016, nozzle: 0.012 },
};

// ---------------------------------------------------------------------------
// 4x4 transforms, row-major Float64Array(16).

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

const ORIGINS = JOINTS.map((j) => fromXyzRpy(j[0], [0, 0, 0]));
const TOOL0_T = fromXyzRpy(TOOL0.xyz, TOOL0.rpy);
// Flange -> bend -> TCP.
export const BEND_T = matMul(fromXyzRpy([0, 0, TORCH.body], [0, 0, 0]), fromXyzRpy([0, 0, 0], [TORCH.bend, 0, 0]));
export const TCP_T = matMul(BEND_T, fromXyzRpy([0, 0, TORCH.neck + TORCH.stickout], [0, 0, 0]));

// World transforms of the base and the six links, the flange and the TCP.
export function linkPoses(q) {
  let T = Float64Array.from([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, RISER, 0, 0, 0, 1]);
  const links = [T];
  for (let i = 0; i < DOF; ++i) {
    T = matMul(matMul(T, ORIGINS[i]), axisAngle(JOINTS[i][1], q[i]));
    links.push(T);
  }
  const flange = matMul(T, TOOL0_T);
  return { links, flange, bend: matMul(flange, BEND_T), tcp: matMul(flange, TCP_T) };
}

export const tcpPose = (q) => linkPoses(q).tcp;
export const translation = (T) => [T[3], T[7], T[11]];
export const column = (T, c) => [T[c], T[4 + c], T[8 + c]];

// The chain for vegam.RobotModel.fromChain (kinematics only): base to the
// TCP, then fixed rotations (rpy, in order) turning the TCP axes into the
// frame the tool-frame limits use.
export function robotChain(frame = []) {
  return [
    { type: 'fixed', xyz: [0, 0, RISER], rpy: [0, 0, 0] },
    ...JOINTS.map(([xyz, axis]) => ({ type: 'revolute', xyz, rpy: [0, 0, 0], axis })),
    { type: 'fixed', xyz: TOOL0.xyz, rpy: TOOL0.rpy },
    { type: 'fixed', xyz: [0, 0, TORCH.body], rpy: [TORCH.bend, 0, 0] },
    { type: 'fixed', xyz: [0, 0, TORCH.neck + TORCH.stickout], rpy: [0, 0, 0] },
    ...frame.map((rpy) => ({ type: 'fixed', xyz: [0, 0, 0], rpy })),
  ];
}

// vegam's SerialChain to the TCP (built-in tool limits, world axes).
export function buildVegamChain(vegam) {
  const chain = new vegam.SerialChain();
  chain.addFixed([0, 0, RISER], [0, 0, 0]);
  for (const [xyz, axis] of JOINTS) chain.addRevolute(xyz, [0, 0, 0], axis);
  chain.addFixed(TOOL0.xyz, TOOL0.rpy);
  chain.addFixed([0, 0, TORCH.body], [TORCH.bend, 0, 0]);
  chain.addFixed([0, 0, TORCH.neck + TORCH.stickout], [0, 0, 0]);
  return chain;
}

// ---------------------------------------------------------------------------
// Inverse kinematics of the full TCP pose: damped least squares with the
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

// target: { p: [x, y, z], R: [x axis, y axis, z axis] } of the TCP.
export function ik(target, seed, { iterations = 120, tol = 1e-7 } = {}) {
  const q = Float64Array.from(seed);
  let err = Infinity;
  for (let it = 0; it < iterations; ++it) {
    const { links, tcp } = linkPoses(q);
    const p = translation(tcp);
    const ep = sub(target.p, p);
    const eo = [0, 0, 0];
    for (let c = 0; c < 3; ++c) {
      const v = cross(column(tcp, c), target.R[c]);
      for (let k = 0; k < 3; ++k) eo[k] += 0.5 * v[k];
    }
    const e = [...ep, ...eo];
    err = Math.hypot(...e);
    if (err < tol) return { q, ok: true, error: err };
    // Geometric Jacobian: joint i turns about its world axis through link i + 1's origin.
    const J = Array.from({ length: 6 }, () => new Array(6).fill(0));
    for (let i = 0; i < DOF; ++i) {
      const L = links[i + 1];
      const a = JOINTS[i][1];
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
    for (let j = 0; j < 6; ++j) q[j] = Math.min(UPPER[j], Math.max(LOWER[j], q[j] + k * dq[j]));
  }
  return { q, ok: err < 1e-5, error: err };
}

export { cross, sub };
