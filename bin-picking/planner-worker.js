// Build the path once, then run both time parameterizations on it.
import createVegam from '../wasm/vegam/vegam.js';
import createVamp from '../wasm/vamp/ur5_wasm.js';
import { createPlanner } from './planner-core.js';
import { DEFAULT_LIMITS } from './cell.js';
import { MODES, SAMPLE_DT } from './motion.js';

let planner;

self.onmessage = async ({ data }) => {
  const { type, id, settings } = data;
  try {
    if (type === 'init') {
      const [vegam, vamp] = await Promise.all([createVegam(), createVamp()]);
      planner = createPlanner({ vegam, vamp, limits: DEFAULT_LIMITS });
      self.postMessage({ type: 'ready', vegam: vegam.version() });
      return;
    }
    const geom = data.geom ?? planner.buildCycle(data.req, settings);
    const profiles = {}, transfer = [];
    for (const mode of MODES) {
      const traj = planner.timeParameterize(geom, { ...settings, mode }, SAMPLE_DT);
      profiles[mode] = traj;
      for (const a of Object.values(traj)) if (ArrayBuffer.isView(a)) transfer.push(a.buffer);
    }
    self.postMessage({ type, id, geom, profiles }, transfer);
  } catch (err) {
    self.postMessage({ type: 'error', id, message: String(err.message || err) });
  }
};
