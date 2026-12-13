import { buildChain, inverse, joints } from './kuka.js';
import { preset, surface, onGlass } from './parts.js';

const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const mix = (a, b, f) => a + f * (b - a);

// Resample by distance so neither hand speed nor pointer event rate sets
// the nozzle speed. A light smoothing pass rounds sharp turns in a sketch.
function resample(points, step) {
  const s = [0];
  for (let i = 1; i < points.length; i++) s.push(s[i-1] + distance(points[i], points[i-1]));
  const n = Math.max(4, Math.ceil(s.at(-1) / step));
  let j = 1;
  return Array.from({ length: n + 1 }, (_, i) => {
    const d = s.at(-1) * (i / n);
    while (s[j] < d && j < s.length-1) j++;
    return points[j].map((x, k) => mix(points[j-1][k], x, (d-s[j-1]) / (s[j]-s[j-1] || 1)));
  });
}

export function pattern(part, name, sketch) {
  const gear = part === 'gearbox';
  const p = name === 'custom' ? sketch.map(([x,y]) => onGlass(x,y)) : preset(part,name);
  if (p.length < 2) throw Error('Draw a longer line on the part.');
  let line = resample(p, gear ? .002 : .012);
  for (let k = 0; k < (name === 'custom' ? 24 : gear ? 18 : 5); k++) {
    line = line.map((v, i) => i === 0 || i === line.length-1 ? v :
      v.map((x, j) => (line[i-1][j] + 2*x + line[i+1][j]) / 4));
  }
  const path = resample(line, gear ? .007 : .027);
  if (path.slice(1).some((v, i) => distance(v, path[i]) < (gear ? .003 : .012)))
    throw Error('Try a longer stroke with wider turns.');
  return path.map(([u,v]) => surface(part,u,v));
}

export function interpolate(xs, ys, x) {
  if (x <= xs[0]) return ys[0];
  if (x >= xs.at(-1)) return ys.at(-1);
  let a = 0, b = xs.length-1;
  while (b-a > 1) {
    const m = (a+b) >> 1;
    if (xs[m] > x) b = m;
    else a = m;
  }
  return mix(ys[a], ys[b], (x-xs[a])/(xs[b]-xs[a]));
}

// Integrate flow over equal length bins, including acceleration from and to
// rest. Unlike instantaneous flow / velocity, this stays finite at each end.
function sample(chain, contact, trajectory, gap) {
  const { t, q, qd, qdd, qddd } = trajectory.sample(.004);
  const states = chain.toolStates(q, qd, qdd, qddd);
  // Speed is at the physical tip. Deposit volume per unit length uses the
  // contact point further along the axis, which moves on the glass.
  const surface = contact.toolStates(q, qd, qdd, qddd);
  const s = new Float64Array(t.length), speed = new Float64Array(t.length);
  for (let i = 0; i < t.length; i++) {
    const k = i*12;
    if (i) s[i] = s[i-1] + Math.hypot(...[0,1,2].map(j => surface[k+j]-surface[k+j-12]));
    speed[i] = Math.hypot(states[k+3], states[k+4], states[k+5]);
  }
  const x = t.map((_, i) => surface[12*i]), y = t.map((_, i) => surface[12*i+1]);
  const z = t.map((_, i) => surface[12*i+2]);
  const tilt = t.map((_, i) => 180/Math.PI*Math.acos(Math.min(1,(states[12*i+2]-z[i])/gap)));
  return { t, q, s, x, y, z, speed, tilt };
}

function profile(samples, target, duration) {
  const { t, s, speed } = samples;
  // A single speed override on the joint-only run gives both runs the
  // same cycle time and dispensed volume. Slowing down preserves joint limits.
  const stretch = duration / t.at(-1);
  for (let i = 0; i < t.length; i++) {
    t[i] *= stretch;
    speed[i] /= stretch;
  }
  const length = s.at(-1), n = Math.ceil(length / .005);
  const ratio = new Float64Array(n);
  let good = 0, prev = 0;
  for (let i = 0; i < n; i++) {
    const end = interpolate(s, t, length * ((i+1)/n));
    ratio[i] = target * (end-prev) * n / length;
    if (Math.abs(ratio[i]-1) <= .10) good++;
    prev = end;
  }
  return { ...samples, ratio, uniformity: good/n, length, duration };
}

export function plan(vegam, points, target) {
  const gap = points[0].gap;
  const chain = buildChain(vegam), contact = buildChain(vegam);
  contact.addFixed([gap,0,0],[0,0,0]);
  const positions = [0];
  for (let i = 1; i < points.length; i++)
    positions.push(positions[i-1] + Math.hypot(...points[i].xyz.map((x,j) => x-points[i-1].xyz[j])));
  let path;
  try {
    path = vegam.Path.cubicSpline(points.flatMap(inverse), 6, 'not-a-knot', positions);
    function solve(constrained) {
      const limits = new vegam.Constraints();
      let r;
      try {
        limits.jointVelocity(joints.map(j => j[4]*Math.PI/180));
        limits.jointAcceleration([3, 3, 3.5, 6, 6, 8]);
        limits.jointJerk([25, 25, 30, 50, 50, 60]);
        if (constrained) {
          limits.toolVelocityNorm(chain, target);
          limits.toolAccelerationNorm(chain, 1.8);
          limits.toolJerkNorm(chain, 18);
        }
        r = vegam.plan(path, limits, { algorithm: 'toppra3', intervals: points.length * 6 });
        if (!r.ok) throw Error('Unable to time this path. Try drawing smoother turns.');
        return sample(chain, contact, r.trajectory, gap);
      } finally {
        r?.trajectory?.delete();
        r?.bestAttempt?.delete();
        r?.path?.delete();
        limits.delete();
      }
    }
    const tool = solve(true), joint = solve(false);
    const duration = Math.max(tool.t.at(-1), joint.t.at(-1));
    return { tool:profile(tool,target,duration), joint:profile(joint,target,duration), target, count:points.length };
  } finally {
    path?.delete();
    contact.delete();
    chain.delete();
  }
}

// Each solve has its own uniform sampling period and possibly a shorter
// last interval. Use the actual period after the global speed override.
export function jointsAt(run, t) {
  const index = Math.min(Math.floor(t/run.t[1]),run.t.length-2);
  const w = (t-run.t[index])/(run.t[index+1]-run.t[index]);
  return Array.from({ length:6 }, (_,j) => {
    const k = index*6+j;
    return mix(run.q[k],run.q[k+6],w);
  });
}
