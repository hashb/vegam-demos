import createVegam from '../wasm/vegam/vegam.js';
import { createDrillingPlanner } from './planner-core.js';

let planner;
const ready = createVegam().then((vegam) => {
  planner = createDrillingPlanner(vegam);
});

self.onmessage = async ({ data }) => {
  try {
    await ready;
    if (data.type === 'plan') {
      self.postMessage({ type: 'planned', id: data.id, plan: planner.plan(data.settings) });
    }
  } catch (error) {
    self.postMessage({ type: 'error', id: data.id, message: error.message || String(error) });
  }
};
