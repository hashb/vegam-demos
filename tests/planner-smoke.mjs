// Plans one pick cycle in Node.js with the same code as the web worker:
//   node tests/planner-smoke.mjs
import assert from 'node:assert/strict';
import { createPlanner } from '../bin-picking/planner-core.js';
import { DEFAULT_LIMITS, TOTES, HOME } from '../bin-picking/cell.js';
import createVamp from '../wasm/vamp/ur5_wasm.js';
import createVegam from '../wasm/vegam/vegam.js';

const planner = createPlanner({ vegam: await createVegam(), vamp: await createVamp(), limits: DEFAULT_LIMITS });
const src = TOTES.source, dst = TOTES.target;
const n = [0.2, 0, 0.98].map((v, _, a) => v / Math.hypot(...a));
const qStart = planner.solveIk([src.center[0] + 0.05, src.center[1] - 0.04, src.top + 0.08], n.map((v) => -v), HOME, { requireValid: false });
assert.ok(qStart, 'grasp IK');
const req = {
  qStart,
  carry: { height: 0.1 },
  drop: [dst.center[0], dst.center[1], dst.top + 0.35],
  next: { point: [src.center[0] - 0.1, src.center[1] + 0.06, src.top + 0.05], normal: [0, 0, 1] },
};
for (const [name, settings] of [['blended', {}], ['rest-to-rest', { blend: false }], ['RRT-Connect', { transfer: 'rrtc' }]]) {
  const geom = planner.buildCycle(req, settings);
  const r = planner.timeParametrize(geom, settings);
  let vmax = 0;
  for (let i = 0; i < r.t.length; ++i) {
    if (!geom.labels[r.seg[i]].carry) continue;
    vmax = Math.max(vmax, Math.hypot(r.tool[12 * i + 3], r.tool[12 * i + 4], r.tool[12 * i + 5]));
  }
  assert.ok(vmax <= 1.0 * 1.01, `carrying TCP speed ${vmax}`);
  assert.equal(r.collisions, 0);
  console.log(`${name}: ${r.duration.toFixed(2)} s, ${r.stops} stop(s), transfers: ${geom.stats.methods.join(', ')}`);
}
