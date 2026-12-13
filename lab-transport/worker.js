import createVegam from '../wasm/vegam/vegam.js';
import { createPlanner } from './planner-core.js';
import { createPipettePlanner } from './pipette-planner.js';

const ready = createVegam();
let tray, pipette;
self.onmessage = async ({ data: { friction, cap, id } }) => {
  try {
    const vegam = await ready;
    let profiles;
    if (cap !== undefined) {
      pipette ??= createPipettePlanner(vegam);
      profiles = pipette.planPipette(cap);
    } else {
      tray ??= createPlanner(vegam);
      profiles = tray.planTransport(friction);
    }
    self.postMessage({ id, profiles });
  } catch (error) {
    self.postMessage({ id, error: error.message });
  }
};
