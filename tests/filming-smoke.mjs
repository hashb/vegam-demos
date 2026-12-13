import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import { createFilmPlanner } from '../motion-control-filming/planner-core.js';
import { DEFAULT_CUE, FALL_TIME, PIXEL_LIMIT, SAMPLE_DT } from '../motion-control-filming/cell.js';

const planner = createFilmPlanner(await createVegam());
try {
  const early = planner.plan(0.25);
  assert.equal(early.feasible, false);
  assert.ok(Math.abs(early.splash - early.minimum) < 1e-7);
  assert.ok(early.release > 0);
  for (const cue of [DEFAULT_CUE, 4.5]) {
    const take = planner.plan(cue);
    assert.equal(take.feasible, true);
    assert.ok(Math.abs(take.splash - cue) < 1e-7);
    assert.equal(take.flash, take.splash);
    assert.ok(Math.abs(take.splash - take.release - FALL_TIME) < 1e-7);
    assert.ok(take.motion.every(speed => speed <= PIXEL_LIMIT * 1.001));

    // Retiming the take must preserve the camera pose at the flash.
    const sample = Math.round(take.flash / SAMPLE_DT);
    const fastest = Math.round(early.flash / SAMPLE_DT);
    for (let j = 0; j < 6; ++j) assert.ok(Math.abs(take.q[6 * sample + j] - early.q[6 * fastest + j]) < 0.012);
    assert.deepEqual(planner.plan(cue).q, take.q);
  }
  assert.ok(early.motion.every(speed => speed <= PIXEL_LIMIT * 1.001));
  const modes = planner.planModes(DEFAULT_CUE);
  assert.ok(modes.fastest.motion.every(speed => speed <= PIXEL_LIMIT * 1.001));
  assert.ok(Math.max(...modes.joint.motion) > PIXEL_LIMIT * 1.25);
  assert.ok(Math.max(...modes.fastest.jerk) < Math.max(...modes.joint.jerk) * 0.6);
  console.log('Filming cue, release, flash, repeatability, and image-space cap verified.');
} finally {
  planner.delete();
}
