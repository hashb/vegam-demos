// Run with node tests/benchmarks-smoke.mjs from the gallery root.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import createVegam from '../wasm/vegam/vegam.js';
import { bookshelf, grids, jerkLimit, replay, transfer, waypointCounts, waypointReplay } from '../benchmarks/web/motion.js';

const vegam = await createVegam();
const read = path => readFileSync(new URL('../benchmarks/' + path, import.meta.url), 'utf8');
const close = (a, b) => assert.ok(Math.abs(a - b) < 1e-6, `${a} differs from ${b}`);
const peak = values => Math.max(...values.map(Math.abs));
const rows = read('ur5e/results/m4-max/summary.csv').trim().split('\n').slice(1);
let count = 0;
for (const line of rows) {
  const [output, move, engine, n, , , duration] = line.split(',');
  if (output !== 'constant' || engine !== 'vegam') continue;
  assert.ok(grids.includes(+n));
  const second = replay(vegam, move, +n, false);
  const third = replay(vegam, move, +n, true);
  close(second.duration, +duration);
  for (const samples of [second, third]) {
    assert.ok(samples.ms >= 0);
    close(samples.t[0], 0);
    close(samples.t[1], 0.002);
    close(samples.t.at(-1), samples.duration);
    for (const key of ['q', 'qd', 'qdd', 'qddd']) {
      assert.equal(samples[key].length, 6 * samples.t.length);
      assert.ok(samples[key].every(Number.isFinite));
    }
  }
  for (let j = 0; j < 6; j++) {
    close(second.q[j], third.q[j]);
    close(second.q.at(j - 6), third.q.at(j - 6));
  }
  assert.ok(peak(second.qddd) > jerkLimit);
  assert.ok(peak(third.qddd) <= jerkLimit);
  count++;
}
assert.equal(count, 3 * grids.length);

// Same default 11-pose inputs solved with the native C++ WaypointSolver.
const native = { reach: 1.27548125358, cross: 1.42289143973, short: 1.02100903168 };
for (const [move, duration] of Object.entries(native)) {
  const poses = transfer(move);
  for (const n of waypointCounts) {
    const samples = waypointReplay(vegam, move, n);
    assert.ok(samples.ms >= 0);
    if (n === 11) close(samples.duration, duration);
    assert.equal(samples.waypointTimes.length, n);
    close(samples.t.at(-1), samples.duration);
    close(samples.t[1], 0.002);
    assert.ok(peak(samples.qd) <= Math.PI + 1e-6);
    assert.ok(peak(samples.qdd) <= 15 + 1e-6);
    assert.ok(peak(samples.qddd) <= jerkLimit + 1e-6);
    // Reconstruct each pose from the closest 2 ms sample using velocity.
    // With acceleration <= 15 rad/s² the remainder is below 8e-6 rad.
    samples.waypointTimes.forEach((t, i) => {
      const k = i === n - 1 ? samples.t.length - 1 : Math.round(t / 0.002);
      for (let j = 0; j < 6; j++) {
        const q = samples.q[k*6+j] + (t - samples.t[k]) * samples.qd[k*6+j];
        assert.ok(Math.abs(q - poses[i * (40 / (n - 1)) * 6 + j]) < 8e-6);
      }
    });
  }
}

const points = JSON.parse(read('web/bookshelf-small-16.json'));
const second = bookshelf(vegam, points, false);
const third = bookshelf(vegam, points, true);
const wrist = sample => peak(sample.qddd.filter((_, i) => i % 6 === 4)) / jerkLimit;
// Native scene study, bookshelf_small input 16. The step comes from the
// path tangent and solved grid speeds, independent of the jerk plot samples.
assert.equal(second.t.length, 4001);
assert.equal(third.t.length, 4001);
assert.equal(second.step.joint, 4);
close(second.step.time, 1.621844512647061);
close(second.step.magnitude, 8.96204068212206);
close(wrist(second), 57.12014420679063);
assert.ok(wrist(third) <= 1);
close(second.duration, 1.7155451118592056);
close(third.duration, 1.7919455375506799);
console.log(`${2 * count} grid replays, ${3 * waypointCounts.length} waypoint replays and both bookshelf trajectories passed.`);
