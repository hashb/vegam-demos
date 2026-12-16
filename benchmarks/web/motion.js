// The three six-axis transfers in ur5e/workload.py. Pose = pan, reach, height, roll.
const moves = {
  reach: [[0.9, 0.32, 0.32, 1], [-0.6, 0.62, 0.24, -0.7]],
  short: [[-0.4, 0.43, 0.24, 0.1], [0.45, 0.54, 0.23, 0.5]],
  cross: [[-1.15, 0.48, 0.28, -0.5], [1.05, 0.37, 0.34, 0.75]],
};

export const grids = [41, 81, 161, 321, 481, 641, 801];
export const waypointCounts = [5, 9, 11, 21, 41];
export const jerkLimit = 200;
const uniform = n => Array.from({length: n}, (_, i) => i / (n - 1));
const clamp = t => Math.max(0, Math.min(1, t));

// Start a fresh clock on play/resume. The first animation timestamp can
// precede the click handler's performance.now(), even on a fast device.
export function playbackLoop(start, duration) {
  let previous, progress = start;
  return (now, rate, loop = true) => {
    const elapsed = Math.max(0, now - (previous ?? now));
    previous = now;
    const next = progress + elapsed * rate / (1000 * duration);
    progress = loop ? next % 1 : Math.min(1, next);
    return progress;
  };
}

export function sampleIndex(samples, progress) {
  const last = samples.t.length - 1;
  // The final sample can be less than one full sampling interval away.
  if (progress >= 1) return last;
  return Math.min(last, Math.round(clamp(progress) * samples.duration / samples.t[1]));
}

function vertical([pan, radius, height, roll], dz) {
  const z = height + dz, a = 0.425, b = 0.3922;
  const elbow = Math.acos((radius ** 2 + z ** 2 - a ** 2 - b ** 2) / (2 * a * b));
  const lift = -Math.atan2(z, radius) - Math.atan2(b * Math.sin(elbow), a + b * Math.cos(elbow));
  return [pan, lift, elbow, -Math.PI / 2 - lift - elbow, -Math.PI / 2, roll];
}

function ramp(s, center) {
  const t = clamp((s - center + 0.05) / 0.1);
  return 0.1 * (t ** 3 - 0.5 * t ** 4) + Math.max(s - center - 0.05, 0);
}

export function transfer(move) {
  const [start, end] = moves[move];
  const from = vertical(start, 0), to = vertical(end, 0);
  return uniform(41).flatMap(s => {
    const first = ramp(s, 0.25), last = ramp(s, 0.75);
    const approach = vertical(start, 0.15 * (1 - 4 * (s - first)));
    const depart = vertical(end, 0.6 * last);
    return approach.map((q, i) => q + 2 * (first - last) * (to[i] - from[i]) + depart[i] - to[i]);
  });
}

// Include acceleration jumps in the second-order diagnostic, as in scene_retiming.py.
function differentiate({t, qdd, qddd}) {
  for (let i = 0; i < t.length; i++) {
    const left = Math.max(i - 1, 0), right = Math.min(i + 1, t.length - 1);
    for (let j = 0; j < 6; j++) {
      qddd[6*i+j] = (qdd[6*right+j] - qdd[6*left+j]) / (t[right] - t[left]);
    }
  }
}

// For a C² spline, q''(s) * sd² is continuous. The entire joint acceleration
// jump at a grid boundary is q'(s) times the change in path acceleration.
function largestStep(path, trajectory, grid) {
  const times = grid.map(s => trajectory.timeAtPathPosition(s));
  const {sd} = trajectory.evalAt(times);
  const tangent = path.eval(grid, 1);
  const acceleration = grid.slice(1).map((s, i) =>
    (sd[i+1] ** 2 - sd[i] ** 2) / (2 * (s - grid[i])));
  let largest = {magnitude: 0};
  for (let i = 1; i < acceleration.length; i++) {
    for (let joint = 0; joint < 6; joint++) {
      const magnitude = Math.abs(tangent[i*6+joint] * (acceleration[i] - acceleration[i-1]));
      if (magnitude > largest.magnitude) largest = {magnitude, joint, time: times[i]};
    }
  }
  return largest;
}

function solve(vegam, path, gridpoints, jerk, acceleration, scale, scene = false) {
  const limits = new vegam.Constraints();
  let result;
  try {
    limits.jointVelocity(Array(6).fill(Math.PI), scale);
    limits.jointAcceleration(Array(6).fill(acceleration), scale);
    if (jerk) limits.jointJerk(Array(6).fill(jerkLimit));
    result = vegam.plan(path, limits, {gridpoints, enforcement: jerk});
    if (!result.ok) throw new Error(result.message || result.status);
    const {trajectory, duration, computeTime} = result;
    const samples = scene ? trajectory.evalAt(uniform(4001).map(t => t * duration)) : trajectory.sample(0.002);
    if (scene && !jerk) samples.step = largestStep(path, trajectory, gridpoints);
    if (!jerk) differentiate(samples);
    return {...samples, duration, ms: computeTime * 1000};
  } finally {
    result?.trajectory?.delete();
    result?.bestAttempt?.delete();
    result?.path?.delete();
    limits.delete();
    path.delete();
  }
}

export function replay(vegam, move, count, jerk) {
  const path = vegam.Path.cubicSpline(transfer(move), 6, 'natural', uniform(41));
  const s = uniform(count);
  const v = s.map(x => {
    const t = clamp((Math.min(x, 1 - x) - 0.2) / 0.1);
    return 0.3 + 0.7 * t * t * (3 - 2 * t);
  });
  return solve(vegam, path, s, jerk, 15, {s, v});
}

// Use equally spaced poses from the same input, including both endpoints.
// WaypointSolver has no path coordinate for a varying limit schedule.
export function waypointReplay(vegam, move, count) {
  if (!waypointCounts.includes(count)) throw new Error('Unsupported waypoint count');
  const stride = 40 / (count - 1);
  const poses = transfer(move).filter((_, i) => Math.floor(i / 6) % stride === 0);
  const limits = value => Array(6).fill(value);
  const {trajectory, duration, computeTime, waypointTimes} = vegam.solveWaypoints(
    poses, 6, limits(Math.PI), limits(15), limits(jerkLimit));
  try {
    return {...trajectory.sample(0.002), duration, ms: computeTime * 1000, waypointTimes};
  } finally {
    trajectory.delete();
  }
}

// MotionBenchMaker UR5 bookshelf_small input 16. Use chord-length knots,
// clamped ends and 20 intervals per segment for both solvers.
export function bookshelf(vegam, points, jerk) {
  const distance = [0];
  for (let i = 1; i < points.length; i++) {
    distance.push(distance.at(-1) + Math.hypot(...points[i].map((x, j) => x - points[i-1][j])));
  }
  const knots = distance.map(x => x / distance.at(-1));
  const grid = knots.slice(1).flatMap((x, i) =>
    Array.from({length: 20}, (_, k) => knots[i] + (x - knots[i]) * k / 20));
  const path = vegam.Path.cubicSpline(points.flat(), 6, 'clamped', knots);
  return solve(vegam, path, [...grid, 1], jerk, 8, null, true);
}
