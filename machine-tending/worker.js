import createVegam from '../wasm/vegam/vegam.js';
import createVamp from '../wasm/vamp/ur5_wasm.js';
import { createPlanner } from './planner-core.js';

const ready = Promise.all([createVegam(), createVamp()])
  .then(([vegam, vamp]) => createPlanner({ vegam, vamp }));

self.onmessage = async ({ data: { id, settings } }) => {
  try {
    const t0 = performance.now();
    const plans = (await ready).planModes(settings);
    const ms = performance.now() - t0;
    const buffers = new Set();
    for (const plan of [plans.paced, plans.rush]) {
      for (const move of plan.moves) {
        for (const value of Object.values(move)) {
          if (ArrayBuffer.isView(value)) buffers.add(value.buffer);
        }
      }
    }
    self.postMessage({ id, plans, ms }, [...buffers]);
  } catch (error) {
    self.postMessage({ id, error: error.message });
  }
};
