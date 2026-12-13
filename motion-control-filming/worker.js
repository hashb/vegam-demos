import createVegam from '../wasm/vegam/vegam.js';
import { createFilmPlanner } from './planner-core.js';

const ready = createVegam().then(createFilmPlanner);
self.onmessage = async ({ data: { id, cue } }) => {
  try {
    const take = (await ready).plan(cue);
    const buffers = Object.values(take).filter(ArrayBuffer.isView).map(view => view.buffer);
    self.postMessage({ id, take }, buffers);
  } catch (error) {
    self.postMessage({ id, error: error.message });
  }
};
