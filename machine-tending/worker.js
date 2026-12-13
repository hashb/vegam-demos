import createVegam from '../wasm/vegam/vegam.js';
import createVamp from '../wasm/vamp/ur5_wasm.js';
import { createPlanner } from './planner-core.js';

const ready = Promise.all([createVegam(), createVamp()])
  .then(([vegam, vamp]) => createPlanner({ vegam, vamp }));

self.onmessage = async ({ data: { id, settings } }) => {
  try {
    const plan = (await ready).planCycle(settings);
    const buffers = plan.moves.flatMap(move => Object.values(move).filter(ArrayBuffer.isView).map(view => view.buffer));
    self.postMessage({ id, plan }, buffers);
  } catch (error) {
    self.postMessage({ id, error: error.message });
  }
};
