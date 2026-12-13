// Layout of the palletizing cell, shared by the renderer and the planner.
// World frame: z up, metres. The UR5 base is at (0, 0, 0.9144) on the
// pedestal of the bin-picking cell (bin-picking/kinematics.js).
//
// A scaled-down cell: a UR5 (5 kg rated payload, 150 / 28 N m joint torques)
// with cases and a pallet sized to its 0.85 m reach, standing in for a UR20
// palletizing full-size cases.

import { UR5_CHAIN as UR5_DYNAMICS } from '../ext/robots/ur5.js';
import { TCP_OFFSET, UR5_CHAIN } from '../bin-picking/kinematics.js';

const MOUNT = UR5_CHAIN[0];  // pedestal: base at (0, 0, 0.9144), turned about z

// Case: length along the tool x axis, width along y, height.
export const CASE = { size: [0.24, 0.16, 0.14] };

// Cases arrive on a belt conveyor running along x and stop at PICK.
export const CONVEYOR = { y: 0.46, top: 0.62, width: 0.30, x0: -0.25, x1: 1.4 };
export const PICK = [0.34, CONVEYOR.y];

// Pallet (a 0.48 m square display pallet) on a stand.
export const PALLET = { center: [0.38, -0.42], size: [0.50, 0.50], deck: 0.52, height: 0.09 };

// Vacuum gripper on the flange: a 4-cup plate at the end of a column, with
// the cup faces at the TCP (TCP_OFFSET from the flange, as in bin picking).
export const GRIPPER = {
  mass: 1.1,  // kg, column + plate + cups
  com: 0.12,  // m from the flange
  cups: [[0.07, 0.045], [0.07, -0.045], [-0.07, 0.045], [-0.07, -0.045]],
  cupRadius: 0.02,
  pull: 45,   // N per cup: 40 mm cup at -60 kPa (75 N), safety factor 1.7
  shear: 22,  // N per cup, |fx| + |fy|
};

// Case masses: whole kilograms up to 150% of the UR5's rated 5 kg payload.
export const RATED_PAYLOAD = 5;    // kg
export const MASS_RANGE = [1, Math.floor(1.5 * RATED_PAYLOAD)];  // kg
export const randomMass = (rng = Math.random) => MASS_RANGE[0] + Math.floor(rng() * (MASS_RANGE[1] - MASS_RANGE[0] + 1));
export const LAYERS = [1, 4];

// UR5 joint limits: datasheet speeds, and the fastest accelerations and jerks
// of a well-tuned cell with a light tool. "Fixed limits" scales these down.
export const LIMITS = {
  velocity: [3.15, 3.15, 3.15, 3.2, 3.2, 3.2],
  acceleration: [14, 14, 16, 24, 24, 24],
  jerk: [140, 140, 160, 240, 240, 240],
  torque: [150, 150, 150, 28, 28, 28],
};

// Ready pose above the pick point.
export const HOME = [-0.15, -1.45, 1.75, -1.87, -Math.PI / 2, 0];

// Dynamics chain of the UR5 with the gripper, from the world frame (the
// pedestal mount of bin-picking/kinematics.js) to the TCP (cup faces).
export function robotChain() {
  const h = TCP_OFFSET;
  return [
    { type: 'fixed', xyz: MOUNT.xyz, rpy: MOUNT.rpy },
    ...UR5_DYNAMICS,
    {
      type: 'fixed', xyz: [0, 0, 0], rpy: [0, 0, 0],
      inertial: { mass: GRIPPER.mass, xyz: [0, 0, GRIPPER.com], inertia: [0.006, 0, 0, 0.006, 0, 0.002] },
    },
    { type: 'fixed', xyz: [0, 0, h], rpy: [0, 0, 0] },
  ];
}

// The case as a payload on the TCP: z points into the case.
export function casePayload(mass) {
  const [l, w, h] = CASE.size;
  return {
    mass,
    com: [0, 0, h / 2],
    inertia: [mass * (w * w + h * h) / 12, 0, 0, mass * (l * l + h * h) / 12, 0, mass * (l * l + w * w) / 12],
  };
}

// Pallet patterns: per layer, case centres (x, y) relative to the pallet
// centre and the yaw of the case's long side (0: along x).
export const PATTERNS = {
  column: { name: 'Column', layer: () => grid(2, 3, 0) },
  interlock: { name: 'Interlock', layer: (k) => grid(k % 2 ? 3 : 2, k % 2 ? 2 : 3, k % 2 ? Math.PI / 2 : 0) },
};

function grid(nx, ny, yaw) {
  const [l, w] = CASE.size;
  const [dx, dy] = yaw ? [w, l] : [l, w];
  const gap = 0.004;
  const out = [];
  for (let i = 0; i < nx; ++i)
    for (let j = 0; j < ny; ++j)
      out.push({ x: (i - (nx - 1) / 2) * (dx + gap), y: (j - (ny - 1) / 2) * (dy + gap), yaw });
  return out;
}

// Every placement, in stacking order: layer by layer, far from the robot first.
export function placements(pattern, layers) {
  const out = [];
  const [cx, cy] = PALLET.center;
  const h = CASE.size[2];
  for (let k = 0; k < layers; ++k) {
    const cases = PATTERNS[pattern].layer(k)
      .map((c) => ({ ...c, p: [cx + c.x, cy + c.y, PALLET.deck + (k + 1) * h] }))
      .sort((a, b) => Math.hypot(b.p[0], b.p[1]) - Math.hypot(a.p[0], a.p[1]));
    cases.forEach((c, i) => out.push({ layer: k, index: out.length, inLayer: i, top: c.p, yaw: c.yaw }));
  }
  return out;
}

// TCP at the pick: on top of the case waiting on the conveyor.
export const PICK_TOP = [PICK[0], PICK[1], CONVEYOR.top + CASE.size[2]];
