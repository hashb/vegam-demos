// Both profiles use the same sampling interval. Analytic jerk on a TOPPRA
// interval misses acceleration jumps at its ends, so compare Δa/Δt for both.
import { DOF } from './kinematics.js';

export const SAMPLE_DT = 0.004;
export const GRASP_DWELL = 0.15;
export const MODES = ['vegam', 'toppra'];

export function sampleIndex(ts, t) {
  if (t <= ts[0]) return [0, 0];
  if (t >= ts.at(-1)) return [ts.length - 1, 0];
  let lo = 0, hi = ts.length - 1;
  while (hi - lo > 1) {
    const m = (lo + hi) >> 1;
    if (ts[m] <= t) lo = m;
    else hi = m;
  }
  return [lo, (t - ts[lo]) / (ts[hi] - ts[lo])];
}

function interpolate(xs, ys, x) {
  const [i, w] = sampleIndex(xs, x);
  return w ? ys[i] + w * (ys[i + 1] - ys[i]) : ys[i];
}

// A mode change swaps clocks at the same point in the blended path. Anchor
// the release event explicitly so switching cannot repeat or skip a drop.
export function matchingTime(from, to, t) {
  const s = interpolate(from.t, from.progress, t);
  const mapped = interpolate(to.progress, to.t, s);
  if (from.tRelease == null) return mapped;
  if (t === from.tRelease) return to.tRelease;
  return t < from.tRelease ? Math.min(mapped, to.tRelease - 1e-9) : Math.max(mapped, to.tRelease);
}

export function measure(traj) {
  const { t, tool, qdd, tRelease } = traj;
  const jointJerk = new Float64Array(qdd.length);
  const toolJerk = new Float64Array(t.length);
  let peak = 0, peakTime = 0;
  for (let i = 1; i < t.length; ++i) {
    // Each rest-to-rest piece may have a short last interval. Interpolate
    // across that boundary to keep a uniform 4 ms measurement window.
    if (t[i] < SAMPLE_DT) continue;
    const [k, w] = sampleIndex(t, t[i] - SAMPLE_DT);
    const diff = (a, stride, j) => (a[i * stride + j] -
      ((1 - w) * a[k * stride + j] + w * a[(k + 1) * stride + j])) / SAMPLE_DT;
    for (let j = 0; j < DOF; ++j) jointJerk[i * DOF + j] = diff(qdd, DOF, j);
    toolJerk[i] = Math.hypot(diff(tool, 12, 6), diff(tool, 12, 7), diff(tool, 12, 8));
    if ((tRelease == null || t[i] <= tRelease) && toolJerk[i] > peak) {
      peak = toolJerk[i];
      peakTime = t[i];
    }
  }
  return { jointJerk, toolJerk, peak, peakTime };
}
