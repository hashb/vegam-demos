import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import { createDualArmPlanner } from '../two-robot-sync/planner-core.js';

const vegam = await createVegam();
const planner = createDualArmPlanner(vegam);

try {
  for (const armBSpeed of [80, 100, 65]) {
    const p = planner.plan({ armBSpeed });
    const fmt = (m) =>
      `${m.duration.toFixed(2)}s (gap ${(m.arrivalGap * 1000).toFixed(0)}ms, spanErr ${m.peakSpanErrMm.toFixed(1)}mm, skew ${m.maxSyncSkewMs.toFixed(0)}ms)`;
    console.log(`Arm B ${armBSpeed}%:`);
    console.log('  coupled    :', fmt(p.coupled));
    console.log('  stepSynced :', fmt(p.stepSynced));
    console.log('  endSynced  :', fmt(p.endSynced));
    console.log('  independent:', fmt(p.independent));

    assert.ok(p.coupled.peakSpanErrMm < 4.0, `coupled span error too high: ${p.coupled.peakSpanErrMm}`);
    assert.ok(p.coupled.maxSyncSkewMs < 1e-3, 'coupled sync skew must be 0');
    assert.ok(p.stepSynced.maxSyncSkewMs < 1e-3, 'stepSynced sync skew must be 0');
    assert.ok(p.endSynced.arrivalGap < 0.01, 'endSynced arrival gap must be ~0');
    assert.ok(p.coupled.duration < p.stepSynced.duration, 'coupled 12-DOF blended should be faster than step-by-step');
    assert.ok(p.independent.peakSpanErrMm > p.coupled.peakSpanErrMm * 4,
      'independent should show much larger panel separation error than coupled');
  }
  console.log('ok');
} finally {
  planner.delete();
}
