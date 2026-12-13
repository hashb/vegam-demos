// Collision model of the welding cell: the FANUC M-20iA and its torch as
// capsules (chains of spheres), the table and the workpiece as axis-aligned
// boxes. Works in the browser, in web workers and in Node.js.
//
// The nozzle and the wire, which have to be next to the joint, are left out;
// the rest of the torch keeps TORCH_MARGIN from the plates and the arm keeps
// ARM_MARGIN from everything.

import { linkPoses, TORCH, RISER } from './robot.js';
import { TABLE, PARTS } from './cell.js';

const ARM_MARGIN = 0.02;
const TORCH_MARGIN = 0.005;
const NOZZLE = 0.035;  // m of the neck at its end that is not checked

// [link, from, to, radius] in the frames of linkPoses().links (1: link_1 ... 6: link_6).
const ARM = [
  [1, [0.03, 0, -0.06], [0.03, 0, 0.02], 0.2],      // turret
  [2, [0, -0.165, 0], [0, -0.165, 0.79], 0.12],    // upper arm
  [3, [0, 0.02, 0], [0.1, 0.02, 0.25], 0.13],      // elbow
  [4, [0.25, -0.03, 0], [0.76, -0.03, 0], 0.09],   // forearm
  [5, [-0.03, 0, 0], [0.05, 0, 0], 0.075],         // wrist
];

// The table, the riser and the parts. A triangular gusset is a stair of
// boxes under its sloping edge (high at the web, +x).
const STEPS = 8;
export function cellBoxes() {
  const [cx, cy] = TABLE.center, [sx, sy] = TABLE.size;
  const out = [
    { name: 'table', min: [cx - sx / 2, cy - sy / 2, 0], max: [cx + sx / 2, cy + sy / 2, TABLE.top] },
    { name: 'riser', min: [-0.3, -0.3, 0], max: [0.3, 0.3, RISER - 0.01] },
  ];
  for (const [name, p] of Object.entries(PARTS)) {
    if (!p.triangle) { out.push({ name, min: p.min, max: p.max }); continue; }
    const [x0, x1] = [p.min[0], p.max[0]], h = p.max[2] - p.min[2];
    for (let i = 0; i < STEPS; ++i) {
      const xa = x0 + (x1 - x0) * i / STEPS;
      out.push({ name, min: [xa, p.min[1], p.min[2]], max: [x1, p.max[1], p.min[2] + h * (i + 1) / STEPS] });
    }
  }
  return out;
}

const apply = (T, p) => [
  T[0] * p[0] + T[1] * p[1] + T[2] * p[2] + T[3],
  T[4] * p[0] + T[5] * p[1] + T[6] * p[2] + T[7],
  T[8] * p[0] + T[9] * p[1] + T[10] * p[2] + T[11],
];

// Spheres [x, y, z, r, margin, what] of the robot at q.
export function robotSpheres(q) {
  const { links, flange, bend } = linkPoses(q);
  const out = [];
  const capsule = (T, a, b, r, margin, what) => {
    const A = apply(T, a), B = apply(T, b);
    const len = Math.hypot(B[0] - A[0], B[1] - A[1], B[2] - A[2]);
    const n = Math.max(1, Math.ceil(len / (0.5 * r)));
    for (let i = 0; i <= n; ++i) {
      const u = i / n;
      out.push([A[0] + u * (B[0] - A[0]), A[1] + u * (B[1] - A[1]), A[2] + u * (B[2] - A[2]), r, margin, what]);
    }
  };
  for (const [i, a, b, r] of ARM) capsule(links[i], a, b, r, ARM_MARGIN, 'arm');
  capsule(flange, [0, 0, 0], [0, 0, TORCH.body], TORCH.radius.body, TORCH_MARGIN, 'torch');
  capsule(bend, [0, 0, 0], [0, 0, TORCH.neck - NOZZLE], TORCH.radius.neck, TORCH_MARGIN, 'torch');
  return out;
}

function dist2(p, b) {
  let d = 0;
  for (let k = 0; k < 3; ++k) {
    const v = p[k] < b.min[k] ? b.min[k] - p[k] : p[k] > b.max[k] ? p[k] - b.max[k] : 0;
    d += v * v;
  }
  return d;
}

// The first collision at q ({ robot, obstacle }) or null.
export function collision(q, boxes = cellBoxes()) {
  for (const s of robotSpheres(q)) {
    const r = s[3] + s[4];
    for (const b of boxes) if (dist2(s, b) < r * r) return { robot: s[5], obstacle: b.name, at: s.slice(0, 4) };
  }
  return null;
}
