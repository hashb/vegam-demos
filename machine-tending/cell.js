import { TCP_OFFSET, UR5_CHAIN } from '../bin-picking/kinematics.js';
import { UR5_CHAIN as DYNAMICS } from '../ext/robots/ur5.js';

// All positions are in the world frame (metres, Z up). The machine opens
// toward the robot along -X. The shutter slides up clear of the opening.
export const MACHINE = { front: 0.48, back: 1.01, y: -0.26, width: 0.56, sill: 0.64, header: 1.43 };
export const DOOR_TRAVEL = MACHINE.header - MACHINE.sill;
export const DOOR_TIME = 0.4;
export const CONTROLLER_TICK = 0.004;
export const MASS_RANGE = [0.5, 4];
export const CYCLE_RANGE = [1, 10];
export const DEFAULT_SETTINGS = { mass: 2.5, machineCycle: 4 };
export const BLANK = { radius: 0.071, height: 0.045 };
export const TCP_LIMITS = { freeSpeed: 1.35, freeAcceleration: 4, slowSpeed: 0.22, slowAcceleration: 0.75 };

export const POSES = {
  pick: [0.39, 0.44, 0.83],
  pickHigh: [0.39, 0.44, 1.03],
  drop: [0.61, 0.27, 0.83],
  dropHigh: [0.61, 0.27, 1.03],
  ready: [0.33, MACHINE.y, 0.99],
  approach: [0.40, MACHINE.y, 0.94],
  seatHigh: [0.62, MACHINE.y, 0.94],
  seat: [0.62, MACHINE.y, 0.78],
  via: [0.34, 0.18, 1.04],
};

const box = (id, lo, hi) => ({
  id,
  c: lo.map((n, i) => (n + hi[i]) / 2),
  h: lo.map((n, i) => (hi[i] - n) / 2),
});
const { front, back, y, width, sill, header } = MACHINE;
const left = y - width / 2, right = y + width / 2;
const fixtureTop = POSES.seat[2] - BLANK.height - 0.004;
const trayTop = POSES.pick[2] - BLANK.height - 0.004;

export const CELL_BOXES = [
  box('pedestal', [-0.11, -0.11, 0], [0.11, 0.11, 0.82]),
  box('machine base', [front, left - 0.06, 0], [back, right + 0.06, sill]),
  box('machine roof', [front, left - 0.06, header], [back, right + 0.06, 1.53]),
  box('left jamb', [front, left - 0.06, sill], [back, left, header]),
  box('right jamb', [front, right, sill], [back, right + 0.06, header]),
  box('machine back', [back - 0.04, left, sill], [back, right, header]),
  box('fixture', [0.545, y - 0.095, sill], [0.705, y + 0.095, fixtureTop]),
  ...['pick', 'drop'].map((id) => {
    const [x, yy] = POSES[id];
    return box(`${id} nest`, [x - 0.09, yy - 0.09, 0], [x + 0.09, yy + 0.09, trayTop]);
  }),
];

export const DOOR = box('closed shutter', [front - 0.027, left, sill], [front - 0.009, right, header]);
export const SLOW_X = MACHINE.front - 0.10;

export function robotChain() {
  const { xyz, rpy } = UR5_CHAIN[0];
  return [
    { type: 'fixed', xyz, rpy },
    ...DYNAMICS,
    {
      type: 'fixed', xyz: [0, 0, TCP_OFFSET], rpy: [0, 0, 0],
      inertial: { mass: 0.85, xyz: [0, 0, -0.10], inertia: [0.004, 0.004, 0.001] },
    },
  ];
}

export function setBlank(model, mass) {
  const { radius, height } = BLANK;
  const transverse = mass * (3 * radius ** 2 + height ** 2) / 12;
  model.setPayload(mass, [0, 0, height / 2], [transverse, transverse, mass * radius ** 2 / 2]);
}
