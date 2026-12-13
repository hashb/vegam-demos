import createVegam from '../wasm/vegam/vegam.js';
import { createMillingPlanner } from './planner-core.js';

const ready = createVegam().then(createMillingPlanner);
self.onmessage = async ({ data: { settings, id } }) => {
  try {
    const plan = (await ready).plan(settings);
    const buffers = [plan.adaptive, plan.fixedSafe, plan.fixedFast]
      .flatMap(profile => Object.values(profile).filter(ArrayBuffer.isView).map(view => view.buffer));
    self.postMessage({ id, plan }, buffers);
  } catch (error) {
    self.postMessage({ id, error: error.message });
  }
};
