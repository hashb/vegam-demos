// Exercises the worker's actual WASM solvers. Run with node tests/planner-smoke.mjs
import assert from 'node:assert/strict';
import { createPlanner } from '../bin-picking/planner-core.js';
import { matchingTime, measure, sampleIndex, SAMPLE_DT } from '../bin-picking/motion.js';
import { tcpPose } from '../bin-picking/kinematics.js';
import { DEFAULT_LIMITS, TOTES, HOME } from '../bin-picking/cell.js';
import createVamp from '../wasm/vamp/ur5_wasm.js';
import createVegam from '../wasm/vegam/vegam.js';

const planner = createPlanner({ vegam: await createVegam(), vamp: await createVamp(), limits: DEFAULT_LIMITS });
const src = TOTES.source, dst = TOTES.target;
const grasp = [src.center[0] + 0.05, src.center[1] - 0.04, src.top + 0.08];
const qStart = planner.solveIk(grasp, [0, 0, -1], HOME, { requireValid: false });
assert.ok(qStart, 'grasp IK');
const req = {
  qStart,
  carry: { height: 0.1 },
  drop: [dst.center[0], dst.center[1], dst.top + 0.35],
  next: { point: [src.center[0] - 0.1, src.center[1] + 0.06, src.top + 0.05], normal: [0.2, 0, 0.98] },
};

function position(tr, t, joint) {
  const [i, w] = sampleIndex(tr.t, t);
  const offset = 6 * i + joint;
  return w ? tr.q[offset] + w * (tr.q[offset + 6] - tr.q[offset]) : tr.q[offset];
}

for (const [name, settings] of [['blended', {}], ['rest-to-rest', { blend: false }],
  ['stop at release', { flyBy: false }], ['RRT-Connect', { transfer: 'rrtc' }], ['home', {}]]) {
  const geom = planner.buildCycle(name === 'home' ? { ...req, next: null } : req, settings);
  const v = planner.timeParameterize(geom, settings);
  const b = planner.timeParameterize(geom, { ...settings, mode: 'toppra' });
  for (const r of [v, b]) {
    assert.ok(r.tRelease > 0 && r.tRelease < r.duration);
    assert.equal(r.collisions, 0);
    assert.ok(r.progress.every((x, i) => Number.isFinite(x) && (!i || x >= r.progress[i - 1] - 1e-10)));
    let vmax = 0;
    for (let i = 0; i < r.t.length && r.t[i] <= r.tRelease; ++i) {
      const pose = tcpPose(r.q.subarray(i * 6, i * 6 + 6));
      assert.ok(pose[10] < -0.99999999, `cup tilted at ${r.t[i]} s`);
      vmax = Math.max(vmax, Math.hypot(...r.tool.subarray(12 * i + 3, 12 * i + 6)));
    }
    assert.ok(vmax <= 1.01, `carrying TCP speed ${vmax}`);
    if (settings.blend === false || settings.flyBy === false) assert.equal(r.releaseRange, null);
    else assert.ok(r.releaseRange[0] < r.tRelease && r.tRelease < r.releaseRange[1]);
    assert.ok(Math.abs(r.t[1] - SAMPLE_DT) < 1e-10);
    if (name !== 'home') assert.ok(tcpPose(r.q.slice(-6))[10] < -0.99999999, 'vertical grasp');
  }
  assert.equal(matchingTime(v, b, v.tRelease), b.tRelease);
  for (let t = 0; t < v.duration; t += 0.01) {
    const u = matchingTime(v, b, t);
    assert.equal(t < v.tRelease, u < b.tRelease);
    assert.ok(Math.abs(matchingTime(b, v, u) - t) < 0.005);
    for (let j = 0; j < 6; ++j)
      assert.ok(Math.abs(position(v, t, j) - position(b, u, j)) < .001, 'switch preserves joint angles');
  }
  const vm = measure(v), bm = measure(b);
  assert.ok(vm.peak <= 41, `carry jerk ${vm.peak}`);
  assert.ok(bm.peak > vm.peak);
  if (name === 'blended') {
    const tighter = { carryTcpJerk: { on: true, limit: 15 }, carryJerkScale: 0.25 };
    assert.ok(measure(planner.timeParameterize(geom, tighter)).peak < 15.1);
    const baseline = planner.timeParameterize(geom, { ...tighter, mode: 'toppra' });
    assert.equal(b.duration, baseline.duration, 'vegam jerk controls must not change TOPPRA');
    assert.deepEqual(b.qdd, baseline.qdd);
  }
  console.log(`${name} — vegam ${v.duration.toFixed(2)} s, TOPPRA ${b.duration.toFixed(2)} s, peak carry jerk ${vm.peak.toFixed(1)} vs ${bm.peak.toFixed(1)} m/s³`);
}
const tilted = planner.solveIk(grasp, [-0.2, 0, -0.98], HOME, { requireValid: false });
assert.throws(() => planner.buildCycle({ ...req, qStart: tilted }, {}), /vertical grasp/);
const free = planner.buildCycle({ ...req, qStart: tilted }, { topDown: false });
assert.ok(tcpPose(free.waypoints.at(-1))[10] > -0.99);
assert.equal(planner.timeParameterize(free, { topDown: false }).collisions, 0);
