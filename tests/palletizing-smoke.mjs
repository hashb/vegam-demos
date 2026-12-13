// Suction grip constraint and the palletizing planner.
// Run with node tests/palletizing-smoke.mjs
import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import { createPlanner, DEFAULT_SETTINGS } from '../palletizing/planner-core.js';
import { placements, robotChain, casePayload, GRIPPER, PICK_TOP, MASS_RANGE } from '../palletizing/cell.js';
import { tcpPose, DOF } from '../bin-picking/kinematics.js';
import { cellBoxes, caseBox, collision } from '../palletizing/collision.js';

const vegam = await createVegam();
const planner = createPlanner({ vegam });
const Z = [0, 0, 0, 0, 0, 0];
const opts = { cups: GRIPPER.cups, pull: GRIPPER.pull, shear: GRIPPER.shear };

// --- The grip wrench. ---
{
  const qPick = planner.pickPose();
  assert.ok(Math.abs(tcpPose(qPick)[11] - PICK_TOP[2]) < 1e-5, 'pick pose');
  // The dynamics chain ends at the same TCP as the kinematics of the demos.
  const model = vegam.RobotModel.fromChain(robotChain());
  const T = model.toolPose(qPick), K = tcpPose(qPick);
  for (let r = 0; r < 3; ++r) {
    assert.ok(Math.abs(T[12 + r] - K[4 * r + 3]) < 1e-9, 'TCP position');
    for (let c = 0; c < 3; ++c) assert.ok(Math.abs(T[4 * c + r] - K[4 * r + c]) < 1e-9, 'TCP rotation');
  }
  // Held still, cup down: each cup carries a quarter of the weight, no shear.
  const p = casePayload(8);
  model.setPayload(p.mass, p.com, p.inertia);
  const grip = new vegam.SuctionGrip(model, opts);
  const r = grip.ratios(qPick, Z, Z);
  for (let c = 0; c < 4; ++c) {
    assert.ok(Math.abs(r[c] - 8 * 9.81 / 4 / GRIPPER.pull) < 1e-6, `static pull, cup ${c}`);
    assert.ok(r[4 + c] < 1e-6, `static shear, cup ${c}`);
  }
  const w = grip.wrench(qPick, Z, Z);
  assert.ok(Math.abs(w[2] + 8 * 9.81) < 1e-6, 'the cups pull the case up (-z of the tool)');
  // Moving: with the case's centre of mass at the TCP, the force is m (a - g)
  // in the tool frame, with a from the TCP's acceleration.
  model.setPayload(3, [0, 0, 0]);
  const point = new vegam.SuctionGrip(model, opts);
  const q = [0.3, -1.3, 1.5, -1.8, -1.4, 0.4], qd = [0.5, -0.4, 0.8, 1.1, -0.6, 0.9], qdd = [2, -1, 3, -2, 1.5, 4];
  const h = 1e-4;
  const tcp = (tt) => {
    const qq = q.map((v, i) => v + qd[i] * tt + 0.5 * qdd[i] * tt * tt);
    const P = model.toolPose(qq);
    return [P[12], P[13], P[14]];
  };
  const [a, b, c] = [tcp(-h), tcp(0), tcp(h)];
  const acc = a.map((_, i) => (a[i] - 2 * b[i] + c[i]) / (h * h));
  const P = model.toolPose(q);
  const f = point.wrench(q, qd, qdd);
  for (let i = 0; i < 3; ++i) {
    // Tool-frame force rotated back to world.
    const world = P[i] * f[0] + P[4 + i] * f[1] + P[8 + i] * f[2];
    const expect = 3 * (acc[i] - [0, 0, -9.81][i]);
    assert.ok(Math.abs(world - expect) < 1e-3, `grip force ${i}: ${world} vs ${expect}`);
  }
  for (const o of [grip, point, model]) o.delete();
  assert.throws(() => new vegam.SuctionGrip(vegam.RobotModel.fromChain(robotChain()), { cups: [[0, 0], [1, 0]], pull: 1, shear: 1 }), /at least 3 cups/);
  console.log('Suction grip: static load sharing and the payload force check out');
}

// --- Planned cycles. ---
const s = { ...DEFAULT_SETTINGS, pattern: 'interlock', layers: 4 };
const all = placements(s.pattern, s.layers);
assert.equal(all.length, 24);
const picks = [all[0], all[5], all[12], all.at(-1)];
const t0 = performance.now();
const k = planner.tuneFixed(s);
assert.ok(k > 0.05 && k < 1, `fixed scale ${k}`);
console.log(`Fixed limits tuned to ${(100 * k).toFixed(0)}% in ${((performance.now() - t0) / 1000).toFixed(1)} s`);
let dropped = 0;
for (const pl of picks) {
  const prev = { cycleTime: 0 };
  for (const mass of [MASS_RANGE[0], 5, MASS_RANGE[1]]) {
    const r = planner.planCycle(pl, { ...s, mass }, 'torque');
    for (const move of [r.carry, r.ret]) assert.ok(move.torquePeak <= 1.01, `torque ${move.torquePeak}`);
    assert.ok(r.carry.gripPeak <= 1.01, `grip ${r.carry.gripPeak}`);
    assert.ok(r.cycleTime >= prev.cycleTime - 1e-3, 'a heavier case is not faster');
    // Placed where it should be, on the vertical tool axis.
    const end = r.carry.q.slice(-6);
    const T = tcpPose(end);
    assert.ok(Math.hypot(T[3] - pl.top[0], T[7] - pl.top[1], T[11] - pl.top[2]) < 1e-3, 'placement');
    assert.ok(T[10] < -0.9999, 'cup facing down');
    prev.cycleTime = r.cycleTime;
    const fixed = planner.cycleTime(pl, { ...s, mass }, 'fixed', k);
    assert.ok(fixed.torquePeak <= 1.01 && fixed.gripPeak <= 1.01, 'fixed limits hold');
    assert.ok(fixed.cycleTime > r.cycleTime, 'torque-aware is faster than fixed limits');
    const max = planner.cycleTime(pl, { ...s, mass }, 'max');
    if (max.gripPeak > 1) ++dropped;
    if (mass === MASS_RANGE[1] && pl === picks[0])
      console.log(`${mass} kg, first case: torque + grip ${r.cycleTime.toFixed(2)} s, fixed ${fixed.cycleTime.toFixed(2)} s, ` +
        `untuned ${max.cycleTime.toFixed(2)} s (grip ${(100 * max.gripPeak).toFixed(0)}%)`);
  }
}
assert.ok(dropped > 0, 'the untuned limits overload the cups with heavy cases');
// Friction and motor derating in the torque model: still within limits.
// (Friction can also help braking, so the cycle is not always slower.)
{
  const plain = planner.planCycle(all[0], { ...s, mass: 7 }, 'torque');
  const r = planner.planCycle(all[0], { ...s, mass: 7, friction: true, derating: true }, 'torque');
  assert.ok(r.carry.torquePeak <= 1.01 && r.ret.torquePeak <= 1.01, 'with friction and derating');
  console.log(`With friction and derating, 7 kg: ${r.cycleTime.toFixed(2)} s (without: ${plain.cycleTime.toFixed(2)} s)`);
}
// --- Collisions. ---
{
  // The checker: the case may rest on the belt, but not sit inside a case.
  const qPick = planner.pickPose();
  assert.equal(collision(qPick, true, cellBoxes()), null, 'the case on the belt');
  const pl = all[6];  // first case of layer 2
  const qPlace = planner.solveIk(pl.top, pl.yaw, qPick);
  const below = all.filter((p) => p.layer === 0);
  assert.equal(collision(qPlace, true, [...cellBoxes(), ...below.map((p) => caseBox(p, true))]), null, 'on the layer below');
  assert.equal(collision(qPlace, true, [...cellBoxes(), caseBox(pl)])?.robot, 'case', 'in an occupied slot');
  assert.equal(collision(qPlace, true, [...cellBoxes(), ...below.map((p) => caseBox(p))])?.robot, 'case',
    'touching a box it does not rest on');
  assert.equal(collision(qPlace, false, [...cellBoxes(), caseBox(pl)]), null, 'the cups on the case');

  // Every cycle of both patterns, as planned (the timed trajectory, not only
  // the path the planner checked), clears the cell and the stack.
  const t1 = performance.now();
  let checked = 0;
  for (const pattern of ['column', 'interlock']) {
    const ps = { ...s, pattern };
    const list = placements(pattern, 4);
    for (const p of list) {
      const r = planner.planCycle(p, { ...ps, mass: 6 }, 'torque');
      const stack = list.slice(0, p.index);
      const moves = [
        [r.carry, true, [...cellBoxes(p.layer === 0), ...stack.map((c) => caseBox(c, c.layer === p.layer - 1))]],
        [r.ret, false, [...cellBoxes(), ...stack.map((c) => caseBox(c)), caseBox(p)]],
      ];
      for (const [move, holding, boxes] of moves) {
        for (let i = 0; i < move.t.length; ++i) {
          const c = collision(Array.from(move.q.subarray(i * DOF, (i + 1) * DOF)), holding, boxes);
          assert.equal(c, null, `${pattern} case ${p.index + 1} at ${move.t[i].toFixed(3)} s: ${JSON.stringify(c)}`);
          ++checked;
        }
      }
    }
  }
  // After a dropped case: from anywhere on a carry, home and back to the pick.
  {
    const pl = all[8];
    const r = planner.planCycle(pl, { ...s, mass: 9 }, 'max');
    for (const f of [0.2, 0.5, 0.8]) {
      const i = Math.floor(f * (r.carry.t.length - 1));
      const qStop = Array.from(r.carry.q.subarray(i * DOF, (i + 1) * DOF));
      const rec = planner.planRecovery(qStop, pl, s);
      const end = Array.from(rec.approach.q.slice(-DOF));
      assert.ok(end.every((v, j) => Math.abs(v - planner.pickPose()[j]) < 1e-6), 'recovery ends at the pick');
      assert.ok(rec.home.torquePeak <= 1.01 && rec.approach.torquePeak <= 1.01, 'recovery within torque limits');
    }
  }
  console.log(`Collisions: none in ${checked} samples of 48 cycles (${((performance.now() - t1) / 1000).toFixed(1)} s)`);
}
console.log('ok');
