import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import { createMillingPlanner } from '../robot-milling/planner-core.js';
import { DEFAULT_SETTINGS, JOINT_STIFFNESS, MAX_FEED, PASS_X, SPINDLE_CHAIN } from '../robot-milling/cell.js';

const vegam = await createVegam();
const model = vegam.RobotModel.fromChain(SPINDLE_CHAIN);
const coefficient = DEFAULT_SETTINGS.cuttingCoefficient;
const cutter = new vegam.CutterCompliance(model, JOINT_STIFFNESS, coefficient);
const close = (a, b, tolerance = 1e-8) => assert.ok(Math.abs(a - b) < tolerance, `${a} ≈ ${b}`);
const max = values => values.reduce((p, v) => Math.max(p, v), 0);
const q = [-1.5, -1.2, 1.65, -2.0, -1.57, 0];
const qd = [0.18, -0.06, 0.14, 0.09, 0.17, 0.01];

// Independent finite differences of the tool point, including spindle length.
const h = 1e-5;
const columns = q.map((_, i) => {
  const left = model.toolPose(q.map((v, j) => v - (i === j ? h : 0)));
  const right = model.toolPose(q.map((v, j) => v + (i === j ? h : 0)));
  return [0, 1, 2].map(k => (right[12 + k] - left[12 + k]) / (2 * h));
});
const velocity = [0, 1, 2].map(k => columns.reduce((v, axis, i) => v + axis[k] * qd[i], 0));
const { compliance, displacement, processTorque } = cutter.states(q, qd);
for (let a = 0; a < 3; ++a) {
  let projected = 0;
  for (let b = 0; b < 3; ++b) {
    const c = columns.reduce((sum, axis, i) => sum + axis[a] * axis[b] / JOINT_STIFFNESS[i], 0);
    close(compliance[3 * b + a], c, 1e-12);
    projected -= c * coefficient * velocity[b];
  }
  close(displacement[a], projected, 1e-10);
}
for (const [i, axis] of columns.entries()) {
  close(processTorque[i], coefficient * axis.reduce((sum, v, k) => sum + v * velocity[k], 0), 1e-8);
}
const air = cutter.states(q, qd, 0);
assert.ok(air.displacement.every(v => v === 0) && air.processTorque.every(v => v === 0));
assert.throws(() => cutter.states(q, qd, 1.5));
cutter.delete();
model.delete();

const planner = createMillingPlanner(vegam);
try {
  const { fixedFast, fixedSafe, adaptive, safeFeed } = planner.plan();
  const tolerance = DEFAULT_SETTINGS.tolerance / 1000;
  assert.ok(safeFeed < MAX_FEED);
  assert.ok(max(fixedFast.error) > tolerance * 1.25);
  assert.ok(max(fixedSafe.error) <= tolerance * 1.001);
  assert.ok(max(adaptive.error) <= tolerance * 1.001);
  assert.ok(adaptive.duration < fixedSafe.duration * 0.92);
  for (const move of [fixedFast, fixedSafe, adaptive]) {
    assert.equal(move.passes.length, PASS_X.length);
    assert.ok(move.maxTorqueRatio < 1.002);
    assert.ok(move.speed.some((v, i) => move.contact[i] === 0 && v > MAX_FEED * 1.5));
    assert.ok(move.error.every((v, i) => move.contact[i] > 0 || v === 0));
  }
  const cutFeed = ([start, end]) => {
    const at = t => Math.min(adaptive.t.length - 1, Math.round(t / 0.008));
    return adaptive.speed[at((start + end) / 2)];
  };
  assert.ok(cutFeed(adaptive.passes[0]) > cutFeed(adaptive.passes.at(-1)) * 1.4);
  console.log(`Milling: ${fixedSafe.duration.toFixed(2)} s fixed vs ${adaptive.duration.toFixed(2)} s adaptive within ${DEFAULT_SETTINGS.tolerance} mm.`);
} finally {
  planner.delete();
}
