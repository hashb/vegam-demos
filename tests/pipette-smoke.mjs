import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import createVamp from '../wasm/vamp/ur5_wasm.js';
import { DOF, column, linkPoses, translation } from '../bin-picking/kinematics.js';
import { createVampCollision } from '../bin-picking/vamp-collision.js';
import { BEAKER, DESTINATION, PIPETTE, PIPETTE_OBSTACLES, SOURCE, TIP_OFFSET } from '../lab-transport/pipette-cell.js';
import { createPipettePlanner, DEFAULT_TIP_JERK, TIP_JERK_RANGE } from '../lab-transport/pipette-planner.js';

const [vegam, vamp] = await Promise.all([createVegam(), createVamp()]);
const planner = createPipettePlanner(vegam);
const collision = createVampCollision(vamp, PIPETTE_OBSTACLES);
const peak = move => move.jerk.reduce((p, value) => Math.max(p, value), 0);
const close = (a, b, tol = 1e-7) => assert.ok(Math.abs(a - b) < tol, `${a} ≈ ${b}`);

try {
  const { baseline, protected: limited, returnMove } = planner.planPipette();
  assert.ok(peak(baseline) > DEFAULT_TIP_JERK * 2);
  assert.ok(peak(limited) <= DEFAULT_TIP_JERK * 1.001);
  assert.ok(limited.duration > baseline.duration);
  assert.ok(baseline.drip);
  assert.equal(limited.drip, null);
  for (const cap of TIP_JERK_RANGE) assert.ok(peak(planner.planPipette(cap).protected) <= cap * 1.001);

  for (const [i, move] of [baseline, limited, returnMove].entries()) {
    const start = i === 2 ? DESTINATION : SOURCE, end = i === 2 ? SOURCE : DESTINATION;
    for (let axis = 0; axis < 2; ++axis) {
      close(move.tool[axis], start[axis], 1e-5);
      close(move.tool[(move.t.length - 1) * 12 + axis], end[axis], 1e-5);
    }
    for (let k = 0; k < move.t.length; ++k) {
      const q = move.q.subarray(k * DOF, (k + 1) * DOF);
      assert.ok(collision.valid(q), `Arm collision in move ${i} at ${move.t[k]} s`);
      const flange = linkPoses(q).flange;
      const base = translation(flange), dir = column(flange, 2);
      const point = fraction => base.map((value, axis) => value + TIP_OFFSET * fraction * dir[axis]);
      const tip = point(1);
      // The constrained and reported position is the nozzle, not the arm flange.
      tip.forEach((v, axis) => close(v, move.tool[k * 12 + axis]));
      for (let j = 0; j <= 28; ++j) {
        const p = point(j / 28);
        const hit = PIPETTE_OBSTACLES.find(({ c, h }) => p.every((v, axis) => Math.abs(v - c[axis]) < h[axis] + PIPETTE.barrelRadius));
        assert.ok(!hit, `Pipette enters ${hit?.name} in move ${i} at ${move.t[k]} s`);
      }
      if (tip[2] < SOURCE[2] + BEAKER.height + 0.001) {
        assert.ok([SOURCE, DESTINATION].some(([x, y]) => Math.hypot(tip[0] - x, tip[1] - y) < BEAKER.radius - PIPETTE.barrelRadius));
      }
    }
  }
  console.log(`Pipette tip jerk: ${peak(baseline).toFixed(1)} m/s³ with joint limits, ${peak(limited).toFixed(1)} m/s³ with the ${DEFAULT_TIP_JERK} m/s³ tip cap.`);
} finally {
  collision.env.delete();
  planner.delete();
}
