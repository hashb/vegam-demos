import createVegam from '../wasm/vegam/vegam.js';
import { createSprayPlanner } from './planner-core.js';

const ready = createVegam().then(createSprayPlanner);
self.onmessage = async ({ data: { settings, id } }) => {
  try {
    const plan = (await ready).plan(settings);
    const buffers = [plan.controlled, plan.joint]
      .flatMap(profile => Object.values(profile).filter(ArrayBuffer.isView).map(view => view.buffer));
    self.postMessage({ id, plan }, buffers);
  } catch (error) {
    self.postMessage({ id, error: error.message });
  }
};
