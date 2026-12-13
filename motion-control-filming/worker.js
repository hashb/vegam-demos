import createVegam from '../wasm/vegam/vegam.js';
import { createFilmPlanner } from './planner-core.js';

const ready = createVegam().then(createFilmPlanner);
self.onmessage = async ({ data: { id, cue } }) => {
  try {
    const takes = (await ready).planModes(cue);
    const buffers = new Set();
    for (const take of [takes.timed, takes.fastest, takes.joint]) {
      for (const value of Object.values(take)) {
        if (ArrayBuffer.isView(value)) buffers.add(value.buffer);
      }
    }
    self.postMessage({ id, takes }, [...buffers]);
  } catch (error) {
    self.postMessage({ id, error: error.message });
  }
};
