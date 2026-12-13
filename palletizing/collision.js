// Collision model of the palletizing cell: the robot and its gripper as
// capsules and boxes, the case on the cups as a box, and the cell (pedestal,
// conveyor, pallet, the cases already on it) as axis-aligned boxes.
// Works in the browser, in web workers and in Node.js (no three.js).
//
// The planner checks every move along its blended path (see planner-core.js)
// and raises the transfer until nothing touches. The arm keeps a margin from
// everything. The case passes CASE_CLEARANCE over the tops of boxes, and may
// touch (by up to CONTACT) the boxes it rests on: the belt at the pick, the
// pallet or the layer below at the place.

import { linkPoses, TCP_OFFSET } from '../bin-picking/kinematics.js';
import { CASE, CONVEYOR, PICK, PALLET } from './cell.js';

export const CONTACT = 0.003;         // m, overlap of the case with a box it rests on
export const CASE_CLEARANCE = 0.02;   // m, of the case over other boxes
const MARGIN = 0.01;           // m, clearance of the arm (the gripper's cups touch cases)

// ---------------------------------------------------------------------------
// The cell.

const box = (name, min, max, support = false) => ({ name, min, max, support });

// Fixed boxes of the cell (the meshes of palletizing/scene.js). With
// `onPallet`, the pallet is a support (the case goes on the first layer).
export function cellBoxes(onPallet = false) {
  const { y, top, width, x0, x1 } = CONVEYOR;
  const [cx, cy] = PALLET.center;
  const [px, py] = PALLET.size;
  const standTop = PALLET.deck - PALLET.height;
  const stop = PICK[0] + CASE.size[0] / 2 + 0.002;
  return [
    box('pedestal', [-0.11, -0.11, 0], [0.11, 0.11, 0.9144 - 0.01]),
    box('conveyor', [x0, y - width / 2, 0], [x1, y + width / 2, top], true),
    box('conveyor rail', [x0, y - width / 2 - 0.02, 0], [x1, y - width / 2, top + 0.015]),
    box('conveyor rail', [x0, y + width / 2, 0], [x1, y + width / 2 + 0.02, top + 0.015]),
    box('conveyor stop', [stop, y - width / 2, top], [stop + 0.02, y + width / 2, top + 0.03]),
    box('pallet stand', [cx - px / 2 - 0.03, cy - py / 2 - 0.03, 0], [cx + px / 2 + 0.03, cy + py / 2 + 0.03, standTop]),
    box('pallet', [cx - px / 2, cy - py / 2, standTop], [cx + px / 2, cy + py / 2, PALLET.deck], onPallet),
  ];
}

// The box of a case on the pallet; `support`: the case being placed rests on it.
export function caseBox(placement, support = false) {
  const [l, w, h] = CASE.size;
  const [dx, dy] = placement.yaw ? [w / 2, l / 2] : [l / 2, w / 2];
  const [x, y, z] = placement.top;
  return box(`case ${placement.index + 1}`, [x - dx, y - dy, z - h], [x + dx, y + dy, z], support);
}

// ---------------------------------------------------------------------------
// The robot: capsules [link, from, to, radius] in the link frames of
// linkPoses (1: shoulder ... 6: wrist 3), then the gripper on the flange.
// The base (link 0) sits on the pedestal and is not checked against it.

const CAPSULES = [
  [1, [0, 0, -0.06], [0, 0, 0.06], 0.075],       // shoulder
  [2, [0, 0, 0], [0, 0, 0.425], 0.065],          // upper arm
  [3, [0, 0, 0], [0, 0, 0.39225], 0.055],        // forearm
  [4, [0, 0, 0], [0, 0.093, 0], 0.048],          // wrist 1
  [5, [0, 0, -0.04], [0, 0, 0.09465], 0.048],    // wrist 2
  [6, [0, 0, 0], [0, 0.0823, 0], 0.048],         // wrist 3
];
const COLUMN = [[0, 0, 0], [0, 0, 0.15], 0.04];  // flange frame
// The cup plate and the cups, in the flange frame: centre and half sizes.
const PLATE = { c: [0, 0, (TCP_OFFSET - 0.061 + TCP_OFFSET - 0.004) / 2], h: [0.1, 0.065, (0.057) / 2] };

const apply = (T, p) => [
  T[0] * p[0] + T[1] * p[1] + T[2] * p[2] + T[3],
  T[4] * p[0] + T[5] * p[1] + T[6] * p[2] + T[7],
  T[8] * p[0] + T[9] * p[1] + T[10] * p[2] + T[11],
];
const axes = (T) => [[T[0], T[4], T[8]], [T[1], T[5], T[9]], [T[2], T[6], T[10]]];

// World shapes of the robot at q, and of the case if it is on the cups.
export function robotShapes(q, holding) {
  const { links, flange, tcp } = linkPoses(q);
  const spheres = [];
  const capsule = (T, a, b, r) => {
    const A = apply(T, a), B = apply(T, b);
    const len = Math.hypot(B[0] - A[0], B[1] - A[1], B[2] - A[2]);
    const n = Math.max(1, Math.ceil(len / (0.5 * r)));
    for (let i = 0; i <= n; ++i) {
      const u = i / n;
      spheres.push([A[0] + u * (B[0] - A[0]), A[1] + u * (B[1] - A[1]), A[2] + u * (B[2] - A[2]), r]);
    }
  };
  for (const [i, a, b, r] of CAPSULES) capsule(links[i], a, b, r);
  const arm = spheres.length;
  capsule(flange, COLUMN[0], COLUMN[1], COLUMN[2]);
  const boxes = [{ name: 'gripper', c: apply(flange, PLATE.c), u: axes(flange), h: PLATE.h }];
  let held = null;
  if (holding) {
    const [l, w, h] = CASE.size;
    held = { name: 'case', c: apply(tcp, [0, 0, h / 2]), u: axes(tcp), h: [l / 2, w / 2, h / 2] };
  }
  return { spheres, arm, boxes, held };
}

// ---------------------------------------------------------------------------
// Tests between shapes.

// Squared distance from a point to an axis-aligned box.
function pointBoxDist2(p, b) {
  let d = 0;
  for (let k = 0; k < 3; ++k) {
    const v = p[k] < b.min[k] ? b.min[k] - p[k] : p[k] > b.max[k] ? p[k] - b.max[k] : 0;
    d += v * v;
  }
  return d;
}

// Whether an oriented box (centre c, axes u, half sizes h) overlaps an
// axis-aligned box by more than `slack` (separating axis test).
export function obbHitsBox(o, b, slack = 0) {
  const bc = [0, 1, 2].map((k) => (b.min[k] + b.max[k]) / 2);
  const bh = [0, 1, 2].map((k) => (b.max[k] - b.min[k]) / 2);
  const t = [bc[0] - o.c[0], bc[1] - o.c[1], bc[2] - o.c[2]];
  const E = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const dot = (a, v) => a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
  const cross = (a, v) => [a[1] * v[2] - a[2] * v[1], a[2] * v[0] - a[0] * v[2], a[0] * v[1] - a[1] * v[0]];
  const test = (L) => {
    const n = Math.hypot(L[0], L[1], L[2]);
    if (n < 1e-9) return true;
    const ro = o.h[0] * Math.abs(dot(o.u[0], L)) + o.h[1] * Math.abs(dot(o.u[1], L)) + o.h[2] * Math.abs(dot(o.u[2], L));
    const rb = bh[0] * Math.abs(L[0]) + bh[1] * Math.abs(L[1]) + bh[2] * Math.abs(L[2]);
    return Math.abs(dot(t, L)) < ro + rb - slack * n;  // false: separated along L
  };
  for (const L of [...E, ...o.u]) if (!test(L)) return false;
  for (const a of o.u) for (const e of E) if (!test(cross(a, e))) return false;
  return true;
}

// Whether a sphere overlaps an oriented box.
function sphereHitsObb(s, o) {
  const d = [s[0] - o.c[0], s[1] - o.c[1], s[2] - o.c[2]];
  let d2 = 0;
  for (let k = 0; k < 3; ++k) {
    const x = d[0] * o.u[k][0] + d[1] * o.u[k][1] + d[2] * o.u[k][2];
    const v = Math.max(0, Math.abs(x) - o.h[k]);
    d2 += v * v;
  }
  return d2 < s[3] * s[3];
}

// The first collision of the robot (and the case it holds) with `boxes`,
// or null. Returns what touched what.
export function collision(q, holding, boxes) {
  const { spheres, arm, boxes: tool, held } = robotShapes(q, holding);
  // Bounds of every shape, to skip the boxes far away.
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  const grow = (c, r) => { for (let k = 0; k < 3; ++k) { lo[k] = Math.min(lo[k], c[k] - r); hi[k] = Math.max(hi[k], c[k] + r); } };
  for (const s of spheres) grow(s, s[3] + MARGIN);
  for (const o of [...tool, ...(held ? [held] : [])]) grow(o.c, Math.hypot(...o.h) + CASE_CLEARANCE + MARGIN);
  for (const b of boxes) {
    if (b.min.some((v, k) => v > hi[k]) || b.max.some((v, k) => v < lo[k])) continue;
    for (const s of spheres) {
      if (b.name === 'pedestal' && s[2] < 1.0 && Math.hypot(s[0], s[1]) < 0.12) continue;  // the base
      const r = s[3] + MARGIN;
      if (pointBoxDist2(s, b) < r * r) return { robot: 'arm', obstacle: b.name };
    }
    for (const o of tool) if (obbHitsBox(o, b, 0)) return { robot: o.name, obstacle: b.name };
    if (held) {
      const hit = b.support ? obbHitsBox(held, b, CONTACT)
        : obbHitsBox(held, { min: b.min, max: [b.max[0], b.max[1], b.max[2] + CASE_CLEARANCE] }, 0);
      if (hit) return { robot: 'case', obstacle: b.name };
    }
  }
  // The case against the arm (not the gripper, which holds it).
  if (held) for (const s of spheres.slice(0, arm)) if (sphereHitsObb(s, held)) return { robot: 'case', obstacle: 'arm' };
  return null;
}

// ---------------------------------------------------------------------------
// A falling case: the height it comes to rest on at (x, y), from the boxes
// under its footprint (half sizes hx, hy), and whether a box blocks it
// sideways at its current height.

export function supportHeight(boxes, x, y, hx, hy, below) {
  let z = 0;
  for (const b of boxes) {
    if (x + hx <= b.min[0] || x - hx >= b.max[0] || y + hy <= b.min[1] || y - hy >= b.max[1]) continue;
    if (b.max[2] <= below + 1e-6 && b.max[2] > z) z = b.max[2];
  }
  return z;
}

export function blockedSideways(boxes, x, y, hx, hy, z0, z1) {
  return boxes.some((b) => x + hx > b.min[0] && x - hx < b.max[0] && y + hy > b.min[1] && y - hy < b.max[1] &&
    z0 < b.max[2] - 1e-6 && z1 > b.min[2]);
}
