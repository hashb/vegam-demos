import { TCP_OFFSET, UR5_CHAIN as KINEMATICS } from '../bin-picking/kinematics.js';
import { UR5_CHAIN } from '../ext/robots/ur5.js';

export const STOCK = { x0: 0.32, x1: 0.76, y0: -0.225, y1: 0.225, top: 0.836, height: 0.046 };
export const PASS_X = [0.36, 0.445, 0.53, 0.615, 0.70, 0.742];
export const CLEARANCE = 0.055;
export const CUT_Z = STOCK.top - 0.0025;
export const TOOL_OFFSET = TCP_OFFSET;
export const TOOL_RADIUS = 0.009;
export const FIXTURE_TOP = STOCK.top - STOCK.height;
export const MAX_FEED = 0.088;
export const AIR_SPEED = 0.55;

// Rounded UR5 joint stiffness estimates from the model cited in ext/README.md.
export const JOINT_STIFFNESS = [400000, 400000, 400000, 73000, 73000, 73000];
export const DEFAULT_SETTINGS = { tolerance: 0.135, cuttingCoefficient: 1350, stiffnessScale: 1 };
export const RANGES = { tolerance: [0.06, 0.30], cuttingCoefficient: [600, 2200], stiffnessScale: [0.55, 1.65] };
const mount = KINEMATICS[0];
export const SPINDLE_CHAIN = [
  { type: 'fixed', xyz: mount.xyz, rpy: mount.rpy },
  ...UR5_CHAIN,
  {
    type: 'fixed', xyz: [0, 0, TOOL_OFFSET], rpy: [0, 0, 0],
    inertial: { mass: 1.65, xyz: [0, 0, -0.123], inertia: [0.005, 0.005, 0.0014] },
  },
];
