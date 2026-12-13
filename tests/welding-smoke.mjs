// Tool-frame limits and the arc welding planner.
// Run with node tests/welding-smoke.mjs
import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import { createPlanner, MODES } from '../arc-welding/planner-core.js';
import { robotChain, DOF } from '../arc-welding/robot.js';
import { collision, cellBoxes } from '../arc-welding/collision.js';

const vegam = await createVegam();
const planner = createPlanner({ vegam });

// --- Tool-frame states against finite differences of the tool pose. ---
{
  const model = vegam.RobotModel.fromChain(robotChain([[0, 0, 0.7], [0, -0.3, 0]]));
  const q = [0.3, -0.4, 0.2, 0.5, -0.9, 1.1], qd = [0.5, -0.4, 0.8, 1.1, -0.6, 0.9];
  const qdd = [2, -1, 3, -2, 1.5, 4], qddd = [10, 5, -8, 20, -15, 12];
  const at = (t) => q.map((v, i) => v + qd[i] * t + qdd[i] * t * t / 2 + qddd[i] * t * t * t / 6);
  const pos = (t) => { const P = model.toolPose(at(t)); return [P[12], P[13], P[14]]; };
  const h = 1e-3, p = [-2, -1, 0, 1, 2].map((k) => pos(k * h));
  const world = [
    p[0].map((_, i) => (p[3][i] - p[1][i]) / (2 * h)),
    p[0].map((_, i) => (p[3][i] - 2 * p[2][i] + p[1][i]) / (h * h)),
    p[0].map((_, i) => (p[4][i] - 2 * p[3][i] + 2 * p[1][i] - p[0][i]) / (2 * h * h * h)),
  ];
  const P = model.toolPose(q);
  const f = model.toolFrameStates(q, qd, qdd, qddd);
  for (let k = 0; k < 3; ++k) assert.ok(Math.abs(f[k] - P[12 + k]) < 1e-12, 'tool position');
  world.forEach((v, d) => {
    for (let a = 0; a < 3; ++a) {
      // Tool-frame component a: column a of the tool rotation dotted with the world vector.
      const expect = P[4 * a] * v[0] + P[4 * a + 1] * v[1] + P[4 * a + 2] * v[2];
      const got = f[3 + 3 * d + a], tol = [1e-4, 1e-3, 1e-2][d] * Math.max(1, Math.abs(expect));
      assert.ok(Math.abs(got - expect) < tol, `derivative ${d + 1}, axis ${a}: ${got} vs ${expect}`);
    }
  });
  model.delete();
  console.log('Tool frame: velocity, acceleration and jerk match finite differences');
}

// --- The welding program in every mode. ---
const boxes = cellBoxes();
function check(settings, label) {
  const prog = planner.buildProgram(settings);
  const s = prog.settings;
  const out = {};
  for (const mode of MODES) {
    const r = planner.plan(prog, mode);
    out[mode] = r;
    // Arcs come on and off in order, each lasting at least length / travel.
    let last = 0;
    for (const a of r.arcs) {
      assert.ok(a.on >= last && a.off > a.on, `${label} ${mode}: arc times in order`);
      assert.ok(a.off - a.on >= a.length / (s.travel * 1.02), `${label} ${mode}: arc faster than the travel speed`);
      last = a.off;
    }
    // No collisions anywhere along the sampled motion.
    const n = r.t.length;
    for (let i = 0; i < n; i += 2) {
      const hit = collision(Array.from(r.q.subarray(i * DOF, i * DOF + DOF)), boxes);
      assert.equal(hit, null, `${label} ${mode}: collision at t=${r.t[i].toFixed(2)} s: ${hit && `${hit.robot} / ${hit.obstacle}`}`);
    }
  }
  // Torch-frame limits hold travel at the target; the world-frame TCP speed
  // limit and joints-only plans don't.
  assert.ok(out.frame.uniformity > 0.95, `${label}: frame uniformity ${out.frame.uniformity}`);
  if (s.weave) {
    assert.ok(out.norm.uniformity < 0.5, `${label}: norm uniformity ${out.norm.uniformity}`);
    assert.ok(out.norm.duration > out.frame.duration, `${label}: norm slower than frame`);
  }
  assert.ok(out.joint.uniformity < out.frame.uniformity, `${label}: joint uniformity ${out.joint.uniformity}`);
  console.log(`${label}: ${MODES.map((m) => `${m} ${out[m].duration.toFixed(1)} s, ${Math.round(100 * out[m].uniformity)}% on target`).join('; ')}; no collisions`);
}

check({}, 'Defaults');
check({ stitch: '30/30' }, 'Stitch 30/30');
check({ weave: false, travel: 0.018 }, 'No weave, 18 mm/s');
console.log('ok');
