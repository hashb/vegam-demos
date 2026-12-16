import { DEFAULT_LIMITS, HOME } from '../bin-picking/cell.js';
import { DOF, buildVegamChain, ik, linearIk, tcpPose } from '../bin-picking/kinematics.js';
import { UR5_TORQUE_LIMITS } from '../ext/robots/ur5.js';
import {
  AIR_SPEED, CLEARANCE, CUT_Z, DEFAULT_SETTINGS, JOINT_STIFFNESS, MAX_FEED, PASS_X, RANGES, SPINDLE_CHAIN, STOCK,
} from './cell.js';

export const SAMPLE_DT = 0.008;
const GRID_STEP = 0.004;
const BLEND = 0.047;
const DOWN = [0, 0, -1];
const wrap = angle => Math.atan2(Math.sin(angle), Math.cos(angle));
const yawAt = q => { const pose = tcpPose(q); return Math.atan2(pose[4], pose[0]); };

// Keep local tool X along world Y. Wrist roll does not affect the position or
// the vertical spindle axis, and the feed constraint works in either direction.
function alignFeedAxis(q) {
  const phase = yawAt(q);
  const delta = wrap(Math.PI / 2 - phase);
  const positive = [...q.slice(0, 5), q[5] + delta];
  return Math.abs(wrap(yawAt(positive) - Math.PI / 2)) < 1e-5 ? positive : [...q.slice(0, 5), q[5] - delta];
}

export function rasterWaypoints() {
  const waypoints = [], spans = [];
  let previous, seed = Array.from(HOME);
  function add(point, linear = true) {
    const motion = previous && linear ? linearIk(previous, point, DOWN, seed, 0.00022) : null;
    if (previous && linear && !motion) throw new Error(`Unreachable milling line to ${point.join(', ')}`);
    if (motion) {
      for (const q of motion.slice(1)) waypoints.push(alignFeedAxis(q));
    } else {
      const result = ik(point, DOWN, seed);
      if (!result.ok || result.q[2] <= 0) throw new Error(`Unreachable milling waypoint ${point.join(', ')}`);
      waypoints.push(alignFeedAxis(Array.from(result.q)));
    }
    previous = point;
    seed = waypoints.at(-1);
    return waypoints.length - 1;
  }

  for (const [i, x] of PASS_X.entries()) {
    const direction = i % 2 ? -1 : 1;
    const start = direction > 0 ? STOCK.y0 : STOCK.y1;
    const end = direction > 0 ? STOCK.y1 : STOCK.y0;
    const lead = start - direction * 0.046;
    const exit = end + direction * 0.046;
    add([x, lead, CUT_Z + CLEARANCE]);
    add([x, lead, CUT_Z]);
    const rampStart = add([x, start - direction * 0.020, CUT_Z]);
    const cutStart = add([x, start, CUT_Z]);
    const cutEnd = add([x, end, CUT_Z]);
    const rampEnd = add([x, end + direction * 0.020, CUT_Z]);
    add([x, exit, CUT_Z]);
    add([x, exit, CUT_Z + CLEARANCE]);
    spans.push([rampStart, cutStart, cutEnd, rampEnd]);
  }
  return { flat: waypoints.flat(), spans };
}

function scheduleAt(s, schedule) {
  const knots = schedule.s, values = schedule.v;
  if (s <= knots[0]) return values[0];
  for (let i = 1; i < knots.length; ++i) {
    if (s <= knots[i]) {
      const f = (s - knots[i - 1]) / (knots[i] - knots[i - 1]);
      return values[i - 1] + f * (values[i] - values[i - 1]);
    }
  }
  return values.at(-1);
}

function validate({ tolerance, cuttingCoefficient, stiffnessScale }) {
  for (const [key, value] of Object.entries({ tolerance, cuttingCoefficient, stiffnessScale })) {
    const [lo, hi] = RANGES[key];
    if (!Number.isFinite(value) || value < lo || value > hi) throw new Error(`${key} is outside the demo range`);
  }
}

export function createMillingPlanner(vegam) {
  const { flat, spans } = rasterWaypoints();
  const chain = buildVegamChain(vegam);
  const model = vegam.RobotModel.fromChain(SPINDLE_CHAIN);
  const path = vegam.Path.blendedWaypoints(flat, DOF, BLEND);
  const knots = path.waypointPositions();
  const [start, end] = path.interval();
  const passSpans = spans.map(indices => indices.map(i => knots[i]));
  const engagement = { s: passSpans.flat(), v: passSpans.flatMap(() => [0, 1, 1, 0]) };
  const count = Math.ceil((end - start) / GRID_STEP);
  const geometryS = Float64Array.from({ length: count + 1 }, (_, i) => start + (end - start) * i / count);
  const q = path.eval(geometryS, 0), qs = path.eval(geometryS, 1);
  const zero = new Float64Array(q.length);
  const geometryTool = chain.toolStates(q, qs, zero, zero);
  const geometryContact = geometryS.map(s => scheduleAt(s, engagement));

  function fixedSafeFeed(cutter, tolerance) {
    const { displacement } = cutter.states(q, qs, geometryContact);
    let worst = 0;
    for (let i = 0; i < geometryS.length; ++i) {
      if (!geometryContact[i]) continue;
      const j = 3 * i;
      const perUnitPathSpeed = Math.hypot(displacement[j], displacement[j + 1], displacement[j + 2]);
      const feedPerUnitPathSpeed = Math.abs(geometryTool[i * 12 + 4]); // local X is world Y
      if (perUnitPathSpeed > 0 && feedPerUnitPathSpeed > 1e-9) worst = Math.max(worst, perUnitPathSpeed / feedPerUnitPathSpeed);
    }
    return Math.min(MAX_FEED, 0.995 * tolerance / worst);
  }

  function solve(cutter, tolerance, feed, adaptive) {
    const limits = new vegam.Constraints();
    let result;
    try {
      limits.jointVelocity(DEFAULT_LIMITS.velocity);
      limits.jointAcceleration(DEFAULT_LIMITS.acceleration);
      limits.toolVelocityNorm(chain, AIR_SPEED);
      limits.toolAccelerationNorm(chain, 2.5);
      const speedKnots = passSpans.flatMap(([lo, , , hi]) => [Math.max(start, lo - 0.025), lo, hi, Math.min(end, hi + 0.025)]);
      limits.toolFrameVelocity(model, feed, { axes: [0] }, {
        s: speedKnots,
        v: passSpans.flatMap(() => [AIR_SPEED / feed, 1, 1, AIR_SPEED / feed]),
      });
      limits.cuttingTorque(cutter, UR5_TORQUE_LIMITS, engagement);
      if (adaptive) limits.toolDeflection(cutter, tolerance, engagement);
      result = vegam.plan(path, limits, { algorithm: 'toppra', cycleTime: SAMPLE_DT });
      if (!result.ok) throw new Error(`${result.status}: ${result.message}`);
      const { t, s, q: joint, qd, qdd, qddd } = result.trajectory.sample(SAMPLE_DT);
      const tool = chain.toolStates(joint, qd, qdd, qddd);
      const contact = s.map(value => scheduleAt(value, engagement));
      const { compliance, displacement, processTorque } = cutter.states(joint, qd, contact);
      const torque = model.inverseDynamics(joint, qd, qdd);
      const speed = new Float64Array(t.length), error = new Float64Array(t.length), xyz = new Float64Array(3 * t.length);
      for (let i = 0; i < t.length; ++i) {
        const j = 3 * i, k = 12 * i;
        xyz.set(tool.subarray(k, k + 3), j);
        speed[i] = Math.hypot(tool[k + 3], tool[k + 4], tool[k + 5]);
        error[i] = Math.hypot(displacement[j], displacement[j + 1], displacement[j + 2]);
      }
      let maxTorqueRatio = 0;
      for (let i = 0; i < torque.length; ++i) {
        const ratio = Math.abs(torque[i] + processTorque[i]) / UR5_TORQUE_LIMITS[i % DOF];
        maxTorqueRatio = Math.max(maxTorqueRatio, ratio);
      }
      const passes = passSpans.map(([, lo, hi]) => [result.trajectory.timeAtPathPosition(lo), result.trajectory.timeAtPathPosition(hi)]);
      return { t, s, q: joint, xyz, speed, error, compliance, displacement, contact, passes, duration: result.duration, maxTorqueRatio };
    } finally {
      result?.trajectory?.delete();
      result?.bestAttempt?.delete();
      result?.path?.delete();
      limits.delete();
    }
  }

  return {
    plan(settings = {}) {
      const values = { ...DEFAULT_SETTINGS, ...settings };
      validate(values);
      const { tolerance, cuttingCoefficient, stiffnessScale } = values;
      const cutter = new vegam.CutterCompliance(model, JOINT_STIFFNESS.map(k => k * stiffnessScale), cuttingCoefficient);
      try {
        const metres = tolerance / 1000;
        const safeFeed = fixedSafeFeed(cutter, metres);
        return {
          settings: values, safeFeed,
          fixedFast: solve(cutter, metres, MAX_FEED, false),
          fixedSafe: solve(cutter, metres, safeFeed, false),
          adaptive: solve(cutter, metres, MAX_FEED, true),
        };
      } finally {
        cutter.delete();
      }
    },
    delete() { path.delete(); chain.delete(); model.delete(); },
  };
}
