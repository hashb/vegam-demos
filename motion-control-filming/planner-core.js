import { ik, robotChain, buildVegamChain, DOF } from '../inspection/robot.js';
import { frameFrom, LIMITS } from '../inspection/cell.js';
import { MILK, FALL_TIME, SENSOR, FOCAL_LENGTH, PIXEL_LIMIT, SAMPLE_DT } from './cell.js';

const AIM = [MILK[0], MILK[1], MILK[2] + 0.036];
const HERO = 0.66;
const ANGULAR_SPEED = 1.8;
const ANGULAR_ACCELERATION = 7;
const CAMERA_JERK = 24;

function shotPath(vegam) {
  // Quadratic dolly arc with a shallow descent. The optical axis follows
  // the splash, including during motion through the hero pose.
  const start = [0.307, -0.442, 1.277];
  const control = [0.36, -0.40, 1.23];
  const end = [0.46, -0.16, 1.04];
  let seed = [-2.99, -1.19, 1.06, -0.57, -0.91, -2.65];
  const samples = Array.from({ length: 101 }, (_, i) => i / 100);
  const joints = samples.flatMap(u => {
    const p = start.map((v, j) => (1 - u) ** 2 * v + 2 * u * (1 - u) * control[j] + u ** 2 * end[j]);
    const axes = frameFrom(AIM.map((v, j) => v - p[j]), [0, 0, -1]);
    const solve = ik({ p, ...axes }, seed);
    if (!solve.ok) throw new Error('The camera cannot reach the shot path at ' + u);
    seed = solve.q;
    return Array.from(seed);
  });
  return { path: vegam.Path.cubicSpline(joints, DOF, 'not-a-knot', samples), samples };
}

export function createFilmPlanner(vegam) {
  const { path, samples } = shotPath(vegam);
  const model = vegam.RobotModel.fromChain(robotChain());
  const chain = buildVegamChain(vegam);
  const camera = new vegam.Camera(model, {
    fx: FOCAL_LENGTH, fy: FOCAL_LENGTH, cx: SENSOR.width / 2, cy: SENSOR.height / 2,
  });
  const points = [MILK, ...[-0.06, 0.06].flatMap(dx => [-0.05, 0.05].map(dy =>
    [MILK[0] + dx, MILK[1] + dy, MILK[2] + 0.08]))];
  const limits = new vegam.Constraints();
  limits.jointVelocity(LIMITS.velocity);
  limits.jointAcceleration(LIMITS.acceleration);
  limits.jointJerk(LIMITS.jerk);
  limits.toolJerkNorm(chain, CAMERA_JERK);
  limits.toolAngularVelocity(model, ANGULAR_SPEED);
  limits.toolAngularAcceleration(model, ANGULAR_ACCELERATION);
  limits.imageVelocity(camera, points, PIXEL_LIMIT);

  const solve = duration => vegam.plan(path, limits, { algorithm: 'toppra3', gridpoints: samples, duration });
  function take(duration, measure) {
    const result = solve(duration);
    try {
      if (!result.ok) throw new Error(result.message);
      const { trajectory } = result;
      const splash = trajectory.timeAtPathPosition(HERO);
      if (!measure) return { splash, duration: result.duration };
      const { t, s, q, qd } = trajectory.sample(SAMPLE_DT);
      const pixels = camera.project(q, qd, points);
      const motion = new Float64Array(t.length);
      const drift = new Float64Array(2 * t.length);
      const count = points.length;
      for (let i = 0; i < t.length; ++i) {
        for (let k = 0; k < count; ++k) {
          const j = 5 * (i * count + k);
          const speed = Math.hypot(pixels[j + 2], pixels[j + 3]);
          if (speed <= motion[i]) continue;
          motion[i] = speed;
          drift[2 * i] = pixels[j + 2];
          drift[2 * i + 1] = pixels[j + 3];
        }
      }
      const flash = trajectory.timeAtPathPosition(HERO);
      const release = splash - FALL_TIME;
      return { duration: result.duration, t, s, q, motion, drift, release, splash, flash };
    } finally {
      result.path?.delete();
      result.trajectory?.delete();
      result.bestAttempt?.delete();
    }
  }

  let fastest;
  return {
    plan(cue) {
      if (!Number.isFinite(cue) || cue <= 0) throw new Error('Enter a positive cue time.');
      fastest ??= take(0, false);
      const minimum = Math.max(FALL_TIME, fastest.splash);
      const feasible = cue >= minimum;
      // vegam stretches the time law uniformly. Scale total duration so
      // the interior hero pose lands on the requested cue.
      const duration = fastest.duration * (feasible ? cue : minimum) / fastest.splash;
      return { ...take(duration, true), minimum, feasible };
    },
    delete() { limits.delete(); camera.delete(); chain.delete(); model.delete(); path.delete(); },
  };
}
