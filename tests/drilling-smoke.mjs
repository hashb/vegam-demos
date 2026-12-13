import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import { createDrillingPlanner } from '../hole-drilling/planner-core.js';

const vegam = await createVegam();
const planner = createDrillingPlanner(vegam);

try {
  for (const cfg of [
    { pattern: '24', thrustForce: 185, plungeFeed: 36 },
    { pattern: '16', thrustForce: 198, plungeFeed: 45 },
    { pattern: '32', thrustForce: 155, plungeFeed: 32, deflectionCap: true },
  ]) {
    const p = planner.plan(cfg);
    console.log(
      `${cfg.pattern} holes (${cfg.thrustForce}N, ${cfg.plungeFeed}mm/s${cfg.deflectionCap ? ', defl' : ''}): ` +
      `blended ${p.blended.duration.toFixed(2)}s (${p.blended.perHole.toFixed(2)}s/hole, peak ${(p.blended.maxTorqueRatio * 100).toFixed(1)}%, feed ${(p.blended.maxPlungeFeed * 1000).toFixed(1)}mm/s) | ` +
      `rest-to-rest ${p.restToRest.duration.toFixed(2)}s (${p.restToRest.perHole.toFixed(2)}s/hole) | ` +
      `no-process ${p.noWrench.duration.toFixed(2)}s (peak ${(p.noWrench.maxTorqueRatio * 100).toFixed(1)}%, feed ${(p.noWrench.maxPlungeFeed * 1000).toFixed(0)}mm/s, over ${p.noWrench.overloadSamples})`,
    );
    assert.ok(p.blended.duration < p.restToRest.duration * 0.85, 'blended should beat rest-to-rest');
    assert.ok(p.blended.maxTorqueRatio <= 1.02, `blended exceeded torque limit: ${p.blended.maxTorqueRatio}`);
    assert.ok(p.blended.maxPlungeFeed * 1000 <= cfg.plungeFeed * 1.05, 'blended plunge feed should respect cap');
    assert.ok(p.noWrench.maxTorqueRatio > 1.05, 'no-process mode should overload motor torque under thrust');
  }
  console.log('ok');
} finally {
  planner.delete();
}
