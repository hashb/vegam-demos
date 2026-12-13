// Plans the inspection tour in a web worker. The page runs one worker per
// mode, so the three plans are computed in parallel.
import createVegam from '../wasm/vegam/vegam.js';
import { createPlanner } from './planner-core.js';

let planner, tour;
const send = (msg, buffers = []) => self.postMessage(msg, buffers);

self.onmessage = async ({ data }) => {
  const { type, id } = data;
  try {
    if (type === 'init') {
      const vegam = await createVegam();
      planner = createPlanner({ vegam });
      tour = planner.buildTour();
      send({ type: 'ready', version: vegam.version() });
      return;
    }
    if (type === 'plan') {
      const p = planner.plan(tour, data.mode, data.settings);
      const captures = tour.captures.map(({ name, s, standoff, points }, k) => ({ name, s, standoff, points, ...p.captures[k] }));
      const profile = { ...p, captures };
      const buffers = [p.t, p.q, p.s, p.cam, p.speed, p.pixel, p.nearest, p.inWindow, ...Object.values(p.ratio)]
        .map((a) => a.buffer).filter((b, i, all) => all.indexOf(b) === i);
      send({ type, id, mode: data.mode, profile }, buffers);
    }
  } catch (err) {
    send({ type: 'error', id, message: String(err.message || err) });
  }
};
