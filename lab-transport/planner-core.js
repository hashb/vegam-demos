import { DEFAULT_LIMITS, HOME } from '../bin-picking/cell.js';
import { DOF, TCP_OFFSET, UR5_CHAIN as KINEMATICS, buildVegamChain, ik } from '../bin-picking/kinematics.js';
import { UR5_CHAIN } from '../ext/robots/ur5.js';
import { simulateLiquid } from './liquid.js';
import { STATIONS } from './cell.js';

export const SAMPLE_DT = 0.004;
export const DEFAULT_FRICTION = 0.19;
export const FRICTION_RANGE = [0.14, 0.32];
export const TOOL_JERK_LIMIT = 9;
const BLEND = 0.075;
const EMPTY_SCALE = 16;
const DOWN = [0, 0, -1];

// The gripper approaches from above. The flat tray frame is flipped about
// its X axis relative to the gripper, so the cup sits on the local +Z side.
const here = KINEMATICS[0];
export const TRAY_CHAIN = [
  { type: 'fixed', xyz: here.xyz, rpy: here.rpy },
  ...UR5_CHAIN,
  { type: 'fixed', xyz: [0, 0, TCP_OFFSET], rpy: [Math.PI, 0, 0] },
];
const above = ([x, y, z]) => [x, y, z + 0.16];

function solveWaypoints(points, seed) {
  return points.map(([position, normal = DOWN]) => {
    const target = ik(position, normal, seed);
    if (!target.ok || target.q[2] <= 0) throw new Error(`Tray waypoint unreachable at ${position.join(', ')}`);
    seed = Array.from(target.q);
    seed[5] = 0;
    return seed;
  });
}

export function geometry() {
  const { rack, bypass, analyzer } = STATIONS;
  // A tilted traverse in front of the middle station exercises the moving
  // tray normal. The starts and ends are level for pickup and delivery.
  const carry = solveWaypoints([
    [rack], [above(rack)], [bypass, [0.035, 0.055, -Math.sqrt(1 - 0.035 ** 2 - 0.055 ** 2)]],
    [[0.57, -0.17, 1.12]], [above(analyzer)], [analyzer],
  ], HOME);
  const empty = solveWaypoints([[above(analyzer)], [[0.45, 0.04, 1.19]], [above(rack)]], carry.at(-1));
  return { carry, empty: [carry.at(-1), ...empty, carry[0]] };
}

export function createPlanner(vegam) {
  const chain = buildVegamChain(vegam);
  const tray = vegam.RobotModel.fromChain(TRAY_CHAIN);
  const paths = geometry();
  if (typeof vegam.Constraints.prototype.trayFriction !== 'function') {
    chain.delete();
    tray.delete();
    throw new Error('The vegam WebAssembly module needs the tray-friction extension');
  }

  function planMove(waypoints, friction, protectedMotion, carrying) {
    const path = vegam.Path.blendedWaypoints(waypoints.flat(), DOF, BLEND);
    const limits = new vegam.Constraints();
    let result;
    try {
      limits.jointVelocity(DEFAULT_LIMITS.velocity);
      limits.jointAcceleration(DEFAULT_LIMITS.acceleration);
      limits.jointJerk(DEFAULT_LIMITS.jerk);
      if (protectedMotion) {
        const [start, end] = path.interval();
        const scale = carrying ? undefined : { s: [start, end], v: [EMPTY_SCALE, EMPTY_SCALE] };
        limits.toolJerkNorm(chain, TOOL_JERK_LIMIT, scale);
        limits.trayFriction(tray, friction, scale);
      }
      result = vegam.plan(path, limits, { cycleTime: SAMPLE_DT });
      if (!result.ok) throw new Error(`${result.status}: ${result.message}`);
      const { t, q, qd, qdd, qddd } = result.trajectory.sample(SAMPLE_DT);
      const force = tray.toolSpecificForce(q, qd, qdd);
      const tool = chain.toolStates(q, qd, qdd, qddd);
      const planar = new Float64Array(t.length), limit = new Float64Array(t.length), jerk = new Float64Array(t.length);
      const xyz = new Float64Array(3 * t.length);
      for (let i = 0; i < t.length; ++i) {
        const k = 3 * i, j = 12 * i;
        xyz.set(tool.subarray(j, j + 3), k);
        planar[i] = Math.hypot(force[k], force[k + 1]);
        limit[i] = friction * Math.max(0, force[k + 2]);
        jerk[i] = Math.hypot(tool[j + 9], tool[j + 10], tool[j + 11]);
      }
      return {
        t, q, xyz, force, planar, limit, jerk, duration: result.duration,
        liquid: carrying ? simulateLiquid(t, force) : null,
      };
    } finally {
      result?.trajectory?.delete();
      result?.bestAttempt?.delete();
      result?.path?.delete();
      limits.delete();
      path.delete();
    }
  }

  function planTransport(friction = DEFAULT_FRICTION) {
    if (!Number.isFinite(friction) || friction < FRICTION_RANGE[0] || friction > FRICTION_RANGE[1]) {
      throw new Error('Friction coefficient is outside the lab demo range');
    }
    return {
      friction,
      jointOnly: { carry: planMove(paths.carry, friction, false, true), empty: planMove(paths.empty, friction, false, false) },
      protected: { carry: planMove(paths.carry, friction, true, true), empty: planMove(paths.empty, friction, true, false) },
    };
  }

  return { planTransport, delete() { chain.delete(); tray.delete(); } };
}
