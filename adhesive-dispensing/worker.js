import createVegam from '../wasm/vegam/vegam.js';
import { pattern, plan } from './planner.js';

const ready = createVegam();
onmessage = async ({ data: { part, name, sketch, target } }) => {
  try {
    const result = plan(await ready, pattern(part, name, sketch), target);
    postMessage(result);
  } catch (error) {
    postMessage({ error: error.message || 'Could not load the motion planner.' });
  }
};
