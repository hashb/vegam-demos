import { DEFAULT_LIMITS, HOME } from '../bin-picking/cell.js';
import { DOF, TCP_OFFSET, buildVegamChain, ik } from '../bin-picking/kinematics.js';
import { BEAKER, SOURCE, DESTINATION, TIP_OFFSET } from './pipette-cell.js';

export const PIPETTE_SAMPLE_DT = 0.004;
export const DEFAULT_TIP_JERK = 12; // m/s³ at the glass nozzle
export const TIP_JERK_RANGE = [5, 45];
export const DRIP_CUE_THRESHOLD = 28;
const DRIP_FILTER_TIME = 0.045;
const SAFE_OVER_RIM = 0.013;
const VERTICAL = [0, 0, -1];

export function waypoints() {
  const [sx, sy, sz] = SOURCE, [dx, dy, dz] = DESTINATION;
  const poses = [
    [[sx, sy, sz + 0.024]],
    [[sx, sy, sz + BEAKER.height + 0.071]],
    [[0.52, 0.17, 1.057], [0.07, 0.10, -1]],
    [[0.49, -0.17, 1.060], [0.055, -0.09, -1]],
    [[dx, dy, dz + BEAKER.height + 0.072]],
    [[dx, dy, dz + BEAKER.height + 0.011]],
  ];
  let seed = HOME;
  return poses.map(([tip, direction = VERTICAL]) => {
    const axis = direction.map(value => value / Math.hypot(...direction));
    const reference = tip.map((value, i) => value - (TIP_OFFSET - TCP_OFFSET) * axis[i]);
    const pose = ik(reference, axis, seed);
    if (!pose.ok || pose.q[2] <= 0) throw new Error(`Pipette waypoint unreachable at ${tip.join(', ')}`);
    seed = Array.from(pose.q);
    seed[5] = 0;
    return seed;
  });
}

// A single illustrative drop triggered by sustained high tip jerk above the
// bench. This cue is a motion comparison, with no fitted drop-detachment law.
function dripCue(t, tool, jerk) {
  let filtered = 0;
  for (let i = 1; i < t.length; ++i) {
    const j = i * 12;
    filtered += (jerk[i] - filtered) * (1 - Math.exp(-(t[i] - t[i - 1]) / DRIP_FILTER_TIME));
    const [x, y, z] = tool.subarray(j, j + 3);
    const overBeaker = [SOURCE, DESTINATION].some(([cx, cy]) => Math.hypot(x - cx, y - cy) < 0.045);
    if (!overBeaker && z > SOURCE[2] + BEAKER.height + SAFE_OVER_RIM && filtered > DRIP_CUE_THRESHOLD) {
      return { time: t[i], position: [x, y, z], velocity: Array.from(tool.subarray(j + 3, j + 6)) };
    }
  }
  return null;
}

export function createPipettePlanner(vegam) {
  const poses = waypoints();
  const tip = buildVegamChain(vegam);
  tip.addFixed([0, 0, TIP_OFFSET - TCP_OFFSET], [0, 0, 0]);
  const out = poses.flat(), back = poses.slice().reverse().flat();

  function planMove(flat, cap, loaded) {
    const path = vegam.Path.blendedWaypoints(flat, DOF, 0.05);
    const limits = new vegam.Constraints();
    let result;
    try {
      limits.jointVelocity(DEFAULT_LIMITS.velocity);
      limits.jointAcceleration(DEFAULT_LIMITS.acceleration);
      limits.jointJerk(DEFAULT_LIMITS.jerk);
      if (cap !== undefined) limits.toolJerkNorm(tip, cap);
      result = vegam.plan(path, limits, { cycleTime: PIPETTE_SAMPLE_DT });
      if (!result.ok) throw new Error(`${result.status}: ${result.message}`);
      const { t, s, q, qd, qdd, qddd } = result.trajectory.sample(PIPETTE_SAMPLE_DT);
      const tool = tip.toolStates(q, qd, qdd, qddd);
      const speed = Float64Array.from(t, (_, i) => Math.hypot(tool[12 * i + 3], tool[12 * i + 4], tool[12 * i + 5]));
      const accel = Float64Array.from(t, (_, i) => Math.hypot(tool[12 * i + 6], tool[12 * i + 7], tool[12 * i + 8]));
      const jerk = Float64Array.from(t, (_, i) => Math.hypot(tool[12 * i + 9], tool[12 * i + 10], tool[12 * i + 11]));
      return { t, s, q, tool, speed, accel, jerk, duration: result.duration, drip: loaded ? dripCue(t, tool, jerk) : null };
    } finally {
      result?.trajectory?.delete();
      result?.bestAttempt?.delete();
      result?.path?.delete();
      limits.delete();
      path.delete();
    }
  }

  let baseline, returnMove;
  return {
    planPipette(cap = DEFAULT_TIP_JERK) {
      if (!Number.isFinite(cap) || cap < TIP_JERK_RANGE[0] || cap > TIP_JERK_RANGE[1]) {
        throw new Error('Tip jerk cap is outside the demo range');
      }
      baseline ??= planMove(out, undefined, true);
      returnMove ??= planMove(back, undefined, false);
      return { cap, baseline, protected: planMove(out, cap, true), returnMove };
    },
    delete() { tip.delete(); },
  };
}
