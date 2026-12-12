// Web worker running the planner (VAMP and vegam WebAssembly modules), so
// planning never blocks rendering.
import createVegam from '../wasm/vegam/vegam.js';
import createVamp from '../wasm/vamp/ur5_wasm.js';
import { createPlanner } from './planner-core.js';
import { DEFAULT_LIMITS } from './cell.js';

let planner = null;
const geometries = new Map();  // id -> cycle geometry, for re-timing

function pack(id, geom, traj) {
  const transfer = [traj.t.buffer, traj.q.buffer, traj.qd.buffer, traj.qdd.buffer, traj.qddd.buffer,
    traj.seg.buffer, traj.tool.buffer];
  return [{ id, geom: geom && { waypoints: geom.waypoints, labels: geom.labels, keys: geom.keys,
    release: geom.release, stats: geom.stats }, traj }, transfer];
}

self.onmessage = async (e) => {
  const { type, id } = e.data;
  try {
    if (type === 'init') {
      const [vegam, vamp] = await Promise.all([createVegam(), createVamp()]);
      planner = createPlanner({ vegam, vamp, limits: DEFAULT_LIMITS });
      self.postMessage({ type: 'ready', vegam: vegam.version() });
    } else if (type === 'plan') {
      const geom = planner.buildCycle(e.data.req, e.data.settings);
      geometries.set(id, geom);
      if (geometries.size > 8) geometries.delete(geometries.keys().next().value);
      const traj = planner.timeParametrize(geom, e.data.settings);
      const [msg, transfer] = pack(id, geom, traj);
      self.postMessage({ type: 'planned', ...msg }, transfer);
    } else if (type === 'retime') {
      const geom = geometries.get(e.data.geomId);
      if (!geom) throw new Error('unknown geometry');
      const traj = planner.timeParametrize(geom, e.data.settings);
      const [msg, transfer] = pack(id, geom, traj);
      self.postMessage({ type: 'retimed', ...msg, geomId: e.data.geomId }, transfer);
    }
  } catch (err) {
    self.postMessage({ type: 'error', id, request: type, message: String(err && err.message || err) });
  }
};
