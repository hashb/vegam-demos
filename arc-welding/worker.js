// Plans the welding program in a web worker. The page runs one worker per
// mode, so the three plans are computed in parallel.
import createVegam from '../wasm/vegam/vegam.js';
import { createPlanner } from './planner-core.js';

let planner;
const send = (msg, buffers = []) => self.postMessage(msg, buffers);

self.onmessage = async ({ data }) => {
  const { type, id } = data;
  try {
    if (type === 'init') {
      const vegam = await createVegam();
      planner = createPlanner({ vegam });
      send({ type: 'ready', version: vegam.version() });
      return;
    }
    if (type === 'plan') {
      const prog = planner.buildProgram(data.settings);
      const profile = planner.plan(prog, data.mode);
      const zones = prog.zones.map(({ kind, seam, s0, s1, u0, u1 }) => ({ kind, seam, s0, s1, u0, u1 }));
      const buffers = [profile.t, profile.q, profile.s, profile.tcp, profile.travel, profile.cross, profile.speed,
        profile.zone, ...Object.values(profile.ratio)].map((a) => a.buffer).filter((b, i, all) => all.indexOf(b) === i);
      send({ type, id, mode: data.mode, profile, zones, settings: prog.settings }, buffers);
    }
  } catch (err) {
    send({ type: 'error', id, message: String(err.message || err) });
  }
};
