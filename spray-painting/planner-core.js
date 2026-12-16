import { measureFilm } from './coating.js';
import { DEFAULT_LIMITS } from '../bin-picking/cell.js';
import { DOF, TCP_OFFSET, UR5_CHAIN, buildVegamChain, ik, tcpPose } from '../bin-picking/kinematics.js';
import { UR5_CHAIN as DYNAMIC_CHAIN } from '../ext/robots/ur5.js';
import { DOOR, doorDepth, STANDOFF, DEFAULT_SETTINGS, RANGES, JERK_LIMIT, SAMPLE_DT } from './cell.js';

const EDGE = DOOR.width / 2;
const LEAD = 0.13;

// A common path in metres. Tool Z points into the panel (+X), local X along
// the passes (+Y). This wrist branch preserves roll throughout the raster.
export function raster(vegam, spacing, tolerance) {
  const count = Math.round(DOOR.height / spacing);
  const points = [], S = [], passes = [];
  let seed = [-1, -1, 1, 0, Math.PI / 2, 0];
  let y = -EDGE - LEAD, z = DOOR.z + (count - 1) * spacing / 2;
  function line(toY, toZ) {
    const length = Math.hypot(toY - y, toZ - z);
    const n = Math.max(1, Math.ceil(length / 0.02));
    const start = S.at(-1) ?? 0;
    for (let i = points.length ? 1 : 0; i <= n; ++i) {
      points.push(y + (toY - y) * i / n, z + (toZ - z) * i / n);
      S.push(start + i * length / n);
    }
    y = toY;
    z = toZ;
  }
  for (let row = 0; row < count; ++row) {
    const direction = row % 2 ? -1 : 1;
    if (row) line(y, z - spacing);
    line(-direction * EDGE, z);
    const first = S.length - 1;
    line(direction * EDGE, z);
    passes.push({ first, last: S.length - 1, direction });
    line(direction * (EDGE + LEAD), z);
  }
  // Smooth the 2D raster in the panel plane so pathDeviation is specified
  // in metres and the gun follows the door profile at a fixed axial distance. Only the geometry
  // is reused. Both robot plans below compute their own timing.
  const rasterPath = vegam.Path.cubicSpline(points, 2, 'not-a-knot', S);
  const bounds = new vegam.Constraints();
  let rounded;
  try {
    bounds.jointVelocity([1, 1]);
    bounds.jointAcceleration([1, 1]);
    rounded = vegam.plan(rasterPath, bounds, { gridpoints: S, algorithm: 'toppra', pathDeviation: tolerance });
    if (!rounded.ok) throw new Error(rounded.message);
    const yz = rounded.path.eval(S, 0);
    const Q = S.map((_, i) => {
      const [y, z] = yz.subarray(2 * i, 2 * i + 2);
      const point = [doorDepth(y, z) - STANDOFF, y, z];
      const result = ik(point, [1, 0, 0], seed, { tol: 1e-9 });
      if (!result.ok) throw new Error('Panel is out of reach.');
      seed = Array.from(result.q);
      seed[5] = 0;
      return seed;
    });
    return { S, Q, passes };
  } finally {
    rounded?.path?.delete();
    rounded?.trajectory?.delete();
    rounded?.bestAttempt?.delete();
    rasterPath.delete();
    bounds.delete();
  }
}

// Tune the joint-only comparison for the requested traversal time. Integrate
// the limiting joint's travel time on each interval at full rated velocity.
function jointScale({ Q, passes }, speed) {
  let total = 0;
  for (const { first, last } of passes) {
    for (let i = first + 1; i <= last; ++i) {
      total += Math.max(...Q[i].map((v, j) => Math.abs(v - Q[i - 1][j]) / DEFAULT_LIMITS.velocity[j]));
    }
  }
  return total * speed / (DOOR.width * passes.length);
}

// Locate physical panel edges after corner smoothing.
function crossing(path, s, direction, edge) {
  let lo = s - 0.03, hi = s + 0.03;
  for (let i = 0; i < 22; ++i) {
    const mid = (lo + hi) / 2;
    if (direction * tcpPose(path.eval([mid], 0))[7] < edge) lo = mid;
    else hi = mid;
  }
  return (lo + hi) / 2;
}

export function createSprayPlanner(vegam) {
  const chain = buildVegamChain(vegam);
  const model = vegam.RobotModel.fromChain([UR5_CHAIN[0], ...DYNAMIC_CHAIN, { xyz: [0, 0, TCP_OFFSET] }]);

  function solve(path, program, settings, controlled) {
    const { S, passes } = program;
    const speed = settings.speed / 1000;
    const cap = controlled ? speed : jointScale(program, speed);
    const limits = new vegam.Constraints();
    let result;
    try {
      const schedule = { s: [], v: [] };
      for (const { first, last } of passes) {
        schedule.s.push(S[first] - 0.07, S[first] - 0.05, S[last] + 0.05, S[last] + 0.07);
        schedule.v.push(1, cap, cap, 1);
      }
      if (controlled) {
        limits.jointVelocity(DEFAULT_LIMITS.velocity);
        limits.toolFrameVelocity(model, 1, { axes: [0] }, schedule);
        limits.toolJerkNorm(chain, JERK_LIMIT);
      } else {
        limits.jointVelocity(DEFAULT_LIMITS.velocity, schedule);
      }
      limits.jointAcceleration(DEFAULT_LIMITS.acceleration);
      limits.jointJerk(DEFAULT_LIMITS.jerk);
      const gridpoints = [0];
      for (let i = 1; i < S.length; ++i) {
        gridpoints.push((S[i] + S[i - 1]) / 2, S[i]);
      }
      result = vegam.plan(path, limits, {
        algorithm: 'toppra3', gridpoints, cycleTime: SAMPLE_DT,
      });
      if (!result.ok) throw new Error(result.status + ' ' + result.message);
      const { trajectory, duration } = result;
      const times = passes.map(({ first, last, direction }) =>
        [crossing(result.path, S[first], direction, -EDGE), crossing(result.path, S[last], direction, EDGE)]
          .map(s => trajectory.timeAtPathPosition(s)));
      const { q, qd, qdd, qddd, t, s } = trajectory.sample(SAMPLE_DT);
      const tool = chain.toolStates(q, qd, qdd, qddd);
      const xyz = new Float64Array(3 * t.length);
      const feed = new Float64Array(t.length), jerk = new Float64Array(t.length);
      for (let i = 0; i < t.length; ++i) {
        const k = 12 * i;
        xyz.set(tool.subarray(k, k + 3), 3 * i);
        feed[i] = Math.abs(tool[k + 4]);
        jerk[i] = Math.hypot(tool[k + 9], tool[k + 10], tool[k + 11]);
      }
      const move = { q, t, s, xyz, feed, jerk, duration, passes: times };
      return Object.assign(move, measureFilm(move));
    } finally {
      result?.path?.delete();
      result?.trajectory?.delete();
      result?.bestAttempt?.delete();
      limits.delete();
    }
  }

  return {
    plan(options = {}) {
      const settings = { ...DEFAULT_SETTINGS, ...options };
      for (const [key, [lo, hi]] of Object.entries(RANGES)) {
        const value = settings[key];
        if (!Number.isFinite(value) || value < lo || value > hi) throw new Error('Invalid ' + key);
      }
      const program = raster(vegam, settings.spacing / 1000, settings.tolerance / 1000);
      const path = vegam.Path.cubicSpline(program.Q.flat(), DOF, 'not-a-knot', program.S);
      try {
        return { settings, controlled: solve(path, program, settings, true), joint: solve(path, program, settings, false) };
      } finally { path.delete(); }
    },
    delete() { chain.delete(); model.delete(); },
  };
}
