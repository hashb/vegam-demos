import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import createVamp from '../wasm/vamp/ur5_wasm.js';
import { DOF, column, tcpPose, translation } from '../bin-picking/kinematics.js';
import { createVampCollision } from '../bin-picking/vamp-collision.js';
import { obbHitsBox } from '../palletizing/collision.js';
import { LAB_OBSTACLES, RACK } from '../lab-transport/cell.js';
import { createPlanner, DEFAULT_FRICTION, FRICTION_RANGE, SAMPLE_DT, TOOL_JERK_LIMIT } from '../lab-transport/planner-core.js';
import { CUP, simulateLiquid } from '../lab-transport/liquid.js';

const [vegam, vamp] = await Promise.all([createVegam(), createVamp()]);
const close = (a, b, tolerance = 1e-8) => assert.ok(Math.abs(a - b) < tolerance, `${a} ≈ ${b}`);
const zero = [0, 0, 0];
const model = new vegam.RobotModel();
model.addPrismatic([0, 0, 0], [0, 0, 0], [1, 0, 0]);
model.addPrismatic([0, 0, 0], [0, 0, 0], [0, 0, 1]);
model.addRevolute([0, 0, 0], [0, 0, 0], [0, 1, 0]);

// Tool orientation rotates both gravity and acceleration into tray axes.
const angle = 0.12;
const [x, y, z] = model.toolSpecificForce([0, 0, angle], zero, [1.5, 0.4, 0]);
close(x, 1.5 * Math.cos(angle) - 10.21 * Math.sin(angle));
close(y, 0);
close(z, 1.5 * Math.sin(angle) + 10.21 * Math.cos(angle));

const path = vegam.Path.blendedWaypoints([0, 0, angle, 0.6, 0, angle], 3, 0.05);
const [start, end] = path.interval();
const strictAt = start + (end - start) * 0.65;
function slideTest(scale) {
  const limits = new vegam.Constraints();
  let result;
  try {
    limits.jointVelocity([4, 4, 4]);
    limits.jointAcceleration([8, 8, 8]);
    limits.jointJerk([100, 100, 100]);
    limits.trayFriction(model, 0.2, scale);
    result = vegam.plan(path, limits);
    assert.ok(result.ok, result.message);
    const { s, q, qd, qdd } = result.trajectory.sample(SAMPLE_DT);
    const forces = model.toolSpecificForce(q, qd, qdd);
    for (let i = 0; i < s.length; ++i) {
      const f = forces.subarray(3 * i, 3 * i + 3);
      if (!scale || s[i] >= strictAt) assert.ok(Math.hypot(f[0], f[1]) <= 0.201 * f[2]);
    }
    return result.duration;
  } finally {
    result?.trajectory?.delete();
    result?.path?.delete();
    result?.bestAttempt?.delete();
    limits.delete();
  }
}
const constant = slideTest();
const relaxed = slideTest({ s: [start, strictAt - 0.1, strictAt, end], v: [10, 10, 1, 1] });
assert.ok(relaxed < constant);
path.delete();
model.delete();

const planner = createPlanner(vegam);
try {
  const profiles = planner.planTransport();
  const { jointOnly, protected: limited } = profiles;
  assert.ok(limited.carry.duration > jointOnly.carry.duration);
  assert.ok(jointOnly.carry.planar.some((value, i) => value > jointOnly.carry.limit[i] * 1.1));
  assert.ok(limited.carry.planar.every((value, i) => value <= limited.carry.limit[i] * 1.002));
  assert.ok(limited.carry.jerk.every(value => value <= TOOL_JERK_LIMIT * 1.01));
  assert.ok(jointOnly.carry.liquid.spilledMl > limited.carry.liquid.spilledMl + 0.1);
  assert.equal(limited.empty.liquid, null);
  const collision = createVampCollision(vamp, LAB_OBSTACLES);
  const boxes = LAB_OBSTACLES.map(({ name, c, h }) => ({ name, min: c.map((v, i) => v - h[i]), max: c.map((v, i) => v + h[i]) }));
  try {
    for (const profile of [jointOnly, limited]) {
      for (const [phase, move] of Object.entries(profile)) {
        for (let i = 0; i < move.t.length; ++i) {
          const q = move.q.subarray(i * DOF, (i + 1) * DOF);
          assert.ok(collision.valid(q), `Robot collision during ${phase} at ${move.t[i]} s`);
          if (phase === 'carry') {
            const tcp = tcpPose(q);
            const u = [0, 1, 2].map(axis => column(tcp, axis));
            const c = translation(tcp).map((v, k) => v - u[2][k] * RACK.rimHeight / 2);
            const rack = { c, u, h: [RACK.width / 2, RACK.depth / 2, RACK.rimHeight / 2] };
            for (const obstacle of boxes) assert.ok(!obbHitsBox(rack, obstacle), `Rack hits ${obstacle.name} at ${move.t[i]} s`);
          }
        }
      }
    }
  } finally {
    collision.env.delete();
  }
  for (const friction of FRICTION_RANGE) {
    const carry = planner.planTransport(friction).protected.carry;
    assert.ok(carry.planar.every((value, i) => value <= carry.limit[i] * 1.002));
  }
  const still = simulateLiquid([0, SAMPLE_DT], [0, 0, 9.81, 0, 0, 9.81]);
  assert.equal(still.depth[1], CUP.fillDepth);
  assert.equal(still.spilledMl, 0);
  console.log(`Lab transport (${DEFAULT_FRICTION} friction): joint-only ${jointOnly.carry.duration.toFixed(2)} s, protected ${limited.carry.duration.toFixed(2)} s.`);
  console.log(`Estimated spill: ${jointOnly.carry.liquid.spilledMl.toFixed(2)} mL vs ${limited.carry.liquid.spilledMl.toFixed(2)} mL.`);
} finally {
  planner.delete();
}
