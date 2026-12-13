import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import { createDrawingPlanner } from '../robot-drawing/planner-core.js';
import { imageToStrokes } from '../robot-drawing/strokes.js';

const vegam = await createVegam();
const planner = createDrawingPlanner(vegam);

try {
  for (const preset of ['portrait', 'cat', 'mandala']) {
    const p = planner.plan({ preset });
    assert.ok(p.strokeCount >= 20, `${preset}: too few strokes (${p.strokeCount})`);
    assert.ok(p.blended.duration < p.restToRest.duration * 0.85,
      `${preset}: blended (${p.blended.duration.toFixed(2)}s) should beat rest-to-rest (${p.restToRest.duration.toFixed(2)}s)`);
    assert.ok(p.blended.uniformity > p.jointsOnly.uniformity + 0.15,
      `${preset}: blended uniformity (${(p.blended.uniformity * 100).toFixed(1)}%) should beat joints-only (${(p.jointsOnly.uniformity * 100).toFixed(1)}%)`);
    assert.ok(p.blended.peakPenJerk <= p.settings.toolJerk * 1.15,
      `${preset}: blended peak jerk ${p.blended.peakPenJerk.toFixed(1)} > limit ${p.settings.toolJerk}`);
    console.log(
      `${preset}: ${p.strokeCount} strokes (${p.waypointCount} wp) | ` +
      `blended ${p.blended.duration.toFixed(2)}s (${p.blended.solveMs.toFixed(0)}ms, ${(p.blended.uniformity * 100).toFixed(1)}% uniform) | ` +
      `rest-to-rest ${p.restToRest.duration.toFixed(2)}s (${(p.restToRest.uniformity * 100).toFixed(1)}%) | ` +
      `joints-only ${p.jointsOnly.duration.toFixed(2)}s (${(p.jointsOnly.uniformity * 100).toFixed(1)}%)`,
    );
  }

  // Test synthetic image-to-strokes edge detection (a circle + square on white canvas).
  const w = 128, h = 128;
  const rgba = new Uint8ClampedArray(w * h * 4).fill(255);
  for (let y = 0; y < h; ++y) {
    for (let x = 0; x < w; ++x) {
      const r = Math.hypot(x - 64, y - 64);
      const inRing = r < 38 && r > 33;
      const inBox = (x >= 20 && x <= 108 && (Math.abs(y - 20) <= 2 || Math.abs(y - 108) <= 2)) ||
                    (y >= 20 && y <= 108 && (Math.abs(x - 20) <= 2 || Math.abs(x - 108) <= 2));
      if (inRing || inBox) {
        const k = (y * w + x) * 4;
        rgba[k] = rgba[k + 1] = rgba[k + 2] = 20;
      }
    }
  }
  const extracted = imageToStrokes(rgba, w, h);
  assert.ok(extracted.length >= 2, `imageToStrokes returned ${extracted.length} strokes`);
  const customPlan = planner.plan({ strokes: extracted, drawSpeed: 140, toolJerk: 30 });
  assert.ok(customPlan.blended.duration > 0 && customPlan.blended.duration < customPlan.restToRest.duration);
  console.log(`imageToStrokes: extracted ${extracted.length} strokes -> planned in ${customPlan.blended.solveMs.toFixed(0)}ms (${customPlan.blended.duration.toFixed(2)}s vs ${customPlan.restToRest.duration.toFixed(2)}s)`);
} finally {
  planner.delete();
}
