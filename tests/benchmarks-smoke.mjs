// Run with node tests/benchmarks-smoke.mjs from the gallery root.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import createVegam from '../wasm/vegam/vegam.js';
import {
  bookshelf, grids, jerkLimit, playbackLoop, replay, sampleIndex, transfer, waypointCounts, waypointReplay,
} from '../benchmarks/web/motion.js';

const vegam = await createVegam();
const read = path => readFileSync(new URL('../benchmarks/' + path, import.meta.url), 'utf8');
const close = (a, b) => assert.ok(Math.abs(a - b) < 1e-6, `${a} differs from ${b}`);
const peak = values => Math.max(...values.map(Math.abs));

// A new frame clock ignores the click time and any time spent paused.
const play = playbackLoop(0, 1);
close(play(1000, 1), 0);
close(play(1200, 1), 0.2);
const resume = playbackLoop(0.2, 1);
close(resume(5000, 1), 0.2);
close(resume(5500, 2), 0.2); // one whole loop
close(resume(9000, 0.25), 0.075); // carry the remainder into the next loop
close(resume(9500, 1, false), 0.575); // disabling looping preserves the current position
assert.equal(resume(10000, 1, false), 1); // finish at the final pose, even after a late frame
const once = playbackLoop(0, 1);
close(once(0, 1, false), 0);
close(once(1100, 1, true), 0.1); // enable looping mid-move
const times = {t: [0, 0.002, 0.004, 0.0041], duration: 0.0041};
assert.equal(sampleIndex(times, -0.01), 0);
assert.equal(sampleIndex(times, 1), 3);

function checkPlayback(samples) {
  const advance = playbackLoop(0, samples.duration);
  for (const now of [0, 16, 32, 1000, 5000, 10000]) {
    const progress = advance(now, 2);
    assert.ok(progress >= 0 && progress < 1);
    const index = sampleIndex(samples, progress);
    assert.ok(Number.isFinite(samples.t[index]));
    assert.ok(Number.isFinite(samples.qddd[6 * index + 5]));
  }
}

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
    checkPlayback(samples);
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
    checkPlayback(samples);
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
