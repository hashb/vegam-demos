import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import createVamp from '../wasm/vamp/ur5_wasm.js';
import { DOF } from '../bin-picking/kinematics.js';
import { CONTROLLER_TICK, DOOR_TIME, POSES, TCP_LIMITS } from '../machine-tending/cell.js';
import { createPlanner } from '../machine-tending/planner-core.js';

const [vegam, vamp] = await Promise.all([createVegam(), createVamp()]);
const planner = createPlanner({ vegam, vamp });
const light = planner.planCycle({ mass: 0.5, machineCycle: 1 });
const heavy = planner.planCycle({ mass: 4, machineCycle: 4.25 });

const near = (actual, expected, tolerance = 1e-7) => assert.ok(Math.abs(actual - expected) < tolerance, `${actual} ≈ ${expected}`);
const peak = (values) => values.reduce((a, b) => Math.max(a, b), 0);

function check(plan) {
  const { moves } = plan;
  assert.deepEqual(moves.map(m => m.loaded), [true, false, false, false, true, false]);
  for (const [i, m] of moves.entries()) {
    assert.ok(m.t.length > 1);
    near(m.t.at(-1), m.duration);
    near(m.duration / CONTROLLER_TICK, Math.round(m.duration / CONTROLLER_TICK));
    assert.ok(peak(m.torque) <= 1.001, `${m.name} torque exceeds its limit`);
    assert.ok(m.speed.every((v, k) => v <= (m.slow[k] ? TCP_LIMITS.slowSpeed : TCP_LIMITS.freeSpeed) * 1.001));
    assert.ok(m.acceleration.every((v, k) => v <= (m.slow[k] ? TCP_LIMITS.slowAcceleration : TCP_LIMITS.freeAcceleration) * 1.001));
    const following = moves[(i + 1) % moves.length];
    m.q.subarray(-DOF).forEach((q, j) => near(q, following.q[j]));
  }
  moves[0].tcp.subarray(-3).forEach((p, i) => near(p, POSES.seat[i], 1e-5));
  moves[4].tcp.subarray(-3).forEach((p, i) => near(p, POSES.drop[i], 1e-5));
  assert.ok(moves[0].slow.includes(1) && moves[0].slow.includes(0));
  assert.ok(moves[0].speed.some((v, i) => !moves[0].slow[i] && v > TCP_LIMITS.slowSpeed * 1.4));
  near(plan.closeStart, moves[2].start);
  near(plan.openEnd, moves[2].end);
  near(plan.machineStart - plan.closeStart, DOOR_TIME);
  near(plan.openEnd - plan.openStart, DOOR_TIME);
  near(plan.machineEnd - plan.machineStart, plan.machineCycle);
  assert.ok(plan.openStart >= plan.machineEnd - 1e-8);
}

check(light);
check(heavy);
assert.ok(light.delay > 0);
near(light.moves[2].duration, light.moves[2].minimum);
assert.ok(heavy.delay < CONTROLLER_TICK);
near(heavy.moves[2].duration, heavy.machineCycle + 2 * DOOR_TIME, CONTROLLER_TICK);
assert.ok(heavy.moves[2].duration > heavy.moves[2].minimum);
assert.ok(peak(heavy.moves[0].torque) > peak(light.moves[0].torque) + 0.1);
near(peak(heavy.moves[1].torque), peak(light.moves[1].torque), 1e-5);
const modes = planner.planModes({ mass: 2.5, machineCycle: 4 });
assert.ok(modes.paced.idleWait < CONTROLLER_TICK);
assert.ok(modes.rush.idleWait > 1);
near(modes.paced.duration, modes.rush.duration, CONTROLLER_TICK);
assert.ok(peak(modes.paced.moves[2].acceleration) < peak(modes.rush.moves[2].acceleration) * 0.7);
assert.throws(() => planner.planCycle({ mass: 40 }), /outside the demo range/);
console.log(`Machine tending passes. Short cycle delays reopening by ${light.delay.toFixed(2)} s. The paced move lasts ${heavy.moves[2].duration.toFixed(2)} s.`);
