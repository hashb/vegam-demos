import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import createVamp from '../wasm/vamp/ur5_wasm.js';
import { createVampCollision } from '../bin-picking/vamp-collision.js';
import { tcpPose } from '../bin-picking/kinematics.js';
import { createSprayPlanner } from '../spray-painting/planner-core.js';
import { DEFAULT_SETTINGS, JERK_LIMIT, DOOR, doorDepth, STANDOFF } from '../spray-painting/cell.js';
import { createFilm, COLS, ROWS } from '../spray-painting/coating.js';

const planner = createSprayPlanner(await createVegam());
const { env, valid } = createVampCollision(await createVamp(), [
  // Curved car door body + upper sash and rolling paint stand behind it
  { c: [0.94, -0.01, 1.04], h: [0.035, 0.45, 0.30] },
  { c: [1.12, 0.0, 0.61], h: [0.27, 0.34, 0.61] },
]);
try {
  const { controlled, joint } = planner.plan();
  assert.equal(controlled.passes.length, 6);
  assert.ok(controlled.variation < joint.variation);
  assert.ok(controlled.inBand > 70 && joint.inBand < 55);
  assert.ok(Math.abs(controlled.mean - joint.mean) < 1);
  assert.ok(Math.max(...joint.jerk) > JERK_LIMIT);
  for (const move of [joint, controlled]) {
    let end = 0;
    for (const [on, off] of move.passes) {
      assert.ok(end < on && on < off && off < move.duration);
      end = off;
    }
    for (let i = 0; i < move.t.length; ++i) {
      const q = move.q.subarray(i * 6, i * 6 + 6);
      assert.ok(valid(q), 'UR5 clearance from door and paint stand');
      const spraying = move.passes.some(([a, b]) => move.t[i] >= a && move.t[i] <= b);
      const edgeDistance = Math.abs(move.xyz[3 * i + 1]) - DOOR.width / 2;
      assert.ok(spraying ? edgeDistance <= 1e-5 : edgeDistance >= -1e-5);
      if (spraying) {
        const pose = tcpPose(q);
        assert.ok(Math.abs(doorDepth(pose[7], pose[11]) - pose[3] - STANDOFF) < 1e-5);
        assert.ok(pose[2] > 0.99999 && pose[4] > 0.99999, 'along the fixed spray axis with X along pass');
        if (move === controlled) assert.ok(Math.abs(move.feed[i] * 1000 - DEFAULT_SETTINGS.speed) < 1);
      }
    }
    const filmAt = createFilm(move);
    assert.equal(move.film.length, COLS * ROWS);
    const firstTurn = move.t.findIndex(t => t > move.passes[0][1]);
    const firstPass = filmAt(firstTurn).slice();
    assert.ok(firstPass.some(v => v > 0));
    assert.deepEqual(filmAt(firstTurn + 5), firstPass);
    assert.deepEqual(filmAt(move.t.length - 1), move.film);
    assert.deepEqual(filmAt(firstTurn), firstPass);
    assert.ok(filmAt(0).every(v => v === 0));
  }
  const tight = planner.plan({ speed: 320, spacing: 50, tolerance: 1 }).controlled;
  const rounded = planner.plan({ speed: 320, spacing: 50, tolerance: 8 }).controlled;
  assert.equal(tight.passes.length, 8);
  assert.ok(rounded.duration < tight.duration);
  for (const move of [controlled, tight, rounded]) assert.ok(Math.max(...move.jerk) <= JERK_LIMIT * 1.001);
  assert.throws(() => planner.plan({ speed: NaN }), /Invalid speed/);
  console.log('Spray painting passes. Area in target with tool speed ' + controlled.inBand.toFixed(1) +
    '%, joint limits alone ' + joint.inBand.toFixed(1) + '%.');
} finally {
  env.delete();
  planner.delete();
}
