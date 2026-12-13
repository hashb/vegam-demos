// Plans in a web worker. Two instances: one plans the cycle to play next, the
// other tunes the fixed limits and fills the statistics.
import createVegam from '../wasm/vegam/vegam.js';
import { createPlanner, MODES } from './planner-core.js';
import { placements, MASS_RANGE } from './cell.js';

let planner;
let generation = 0;  // stats requests: a newer one cancels the older

const send = (msg, buffers = []) => self.postMessage(msg, buffers);
const pause = () => new Promise((resolve) => setTimeout(resolve, 0));

self.onmessage = async ({ data }) => {
  const { type, id, settings } = data;
  try {
    if (type === 'init') {
      const vegam = await createVegam();
      planner = createPlanner({ vegam });
      send({ type: 'ready', version: vegam.version() });
      return;
    }
    if (type === 'cycle') {
      // The next case in every mode (fixed only once its scale is known).
      const pl = placements(settings.pattern, settings.layers)[data.index];
      const out = {}, buffers = [];
      for (const mode of MODES) {
        if (mode === 'fixed' && !data.k) continue;
        out[mode] = planner.planCycle(pl, settings, mode, data.k);
        for (const move of [out[mode].carry, out[mode].ret])
          for (const v of Object.values(move)) if (ArrayBuffer.isView(v)) buffers.push(v.buffer);
      }
      send({ type, id, index: data.index, profiles: out }, buffers);
      return;
    }
    if (type === 'recover') {
      // After a dropped case: home, then down to pick the next case.
      const pl = placements(settings.pattern, settings.layers)[data.index];
      const r = planner.planRecovery(data.q, pl, settings);
      const buffers = [];
      for (const move of [r.home, r.approach])
        for (const v of Object.values(move)) if (ArrayBuffer.isView(v)) buffers.push(v.buffer);
      send({ type, id, recovery: r }, buffers);
      return;
    }
    if (type === 'stats') {
      const gen = ++generation;
      const s = settings;
      const t0 = performance.now();
      const k = data.k ?? planner.tuneFixed(s);
      send({ type: 'tuned', id, k, ms: performance.now() - t0 });
      const all = placements(s.pattern, s.layers);
      // Every placement at the current mass, torque-aware and fixed.
      for (const pl of all) {
        await pause();
        if (gen !== generation) return;
        // Each case at its own mass when the weights are mixed.
        const mass = data.masses?.[pl.index];
        const torque = planner.cycleTime(pl, s, 'torque', 1, mass);
        const fixed = planner.cycleTime(pl, s, 'fixed', k, mass);
        send({ type: 'placement', id, index: pl.index, layer: pl.layer, torque, fixed });
      }
      // Cases per minute against mass: the mean over the first and last case
      // of each layer. Fixed limits do not depend on the mass.
      const sample = all.filter((p, i) => i === all.length - 1 || all[i + 1].layer !== p.layer || p.inLayer === 0);
      for (let m = MASS_RANGE[0]; m <= MASS_RANGE[1]; ++m) {
        let sum = 0;
        for (const pl of sample) {
          await pause();
          if (gen !== generation) return;
          sum += planner.cycleTime(pl, s, 'torque', 1, m).cycleTime;
        }
        send({ type: 'mass', id, mass: m, cycleTime: sum / sample.length });
      }
      send({ type: 'stats-done', id });
      return;
    }
  } catch (err) {
    send({ type: 'error', id, message: String(err.message || err) });
  }
};
