// Image-space velocity and the fly-by inspection planner.
// Run with node tests/inspection-smoke.mjs
import assert from 'node:assert/strict';
import createVegam from '../wasm/vegam/vegam.js';
import { createPlanner, DEFAULT_SETTINGS, speedCap } from '../inspection/planner-core.js';
import { robotChain, cameraPose, DOF } from '../inspection/robot.js';
import { INTRINSICS, BOARD_TOP } from '../inspection/cell.js';

const vegam = await createVegam();

// --- Camera.project against a pinhole projection of the forward kinematics. ---
{
  const model = vegam.RobotModel.fromChain(robotChain());
  const camera = new vegam.Camera(model, INTRINSICS);
  const q = [-1.6, -1.2, 1.7, -2.0, -1.6, 0.2], qd = [0.4, -0.3, 0.5, 0.8, -0.6, 1.1];
  // Pinhole projection from the JavaScript kinematics (row-major camera pose).
  const project = (qq, p) => {
    const T = cameraPose(qq);
    const d = [p[0] - T[3], p[1] - T[7], p[2] - T[11]];
    const c = [0, 1, 2].map((k) => T[k] * d[0] + T[4 + k] * d[1] + T[8 + k] * d[2]);
    return [INTRINSICS.fx * c[0] / c[2] + INTRINSICS.cx, INTRINSICS.fy * c[1] / c[2] + INTRINSICS.cy, c[2]];
  };
  // Points in front of the camera at this pose.
  const T = cameraPose(q);
  const o = [T[3], T[7], T[11]], z = [T[2], T[6], T[10]], x = [T[0], T[4], T[8]];
  const points = [[0.2, 0], [0.25, 0.03], [0.3, -0.02]].map(([depth, side]) => o.map((v, k) => v + depth * z[k] + side * x[k]));
  const out = camera.project(q, qd, points);
  const h = 1e-6;
  points.forEach((p, i) => {
    const [u, v, depth] = project(q, p);
    const r = out.subarray(5 * i, 5 * i + 5);
    assert.ok(Math.abs(r[0] - u) < 1e-6 && Math.abs(r[1] - v) < 1e-6, `pixel position ${i}`);
    assert.ok(Math.abs(r[4] - depth) < 1e-12, `depth ${i}`);
    const [u1, v1] = project(q.map((qq, j) => qq + h * qd[j]), p), [u0, v0] = project(q.map((qq, j) => qq - h * qd[j]), p);
    const du = (u1 - u0) / (2 * h), dv = (v1 - v0) / (2 * h);
    assert.ok(Math.abs(r[2] - du) < 1e-3 * Math.max(1, Math.abs(du)), `du/dt ${i}: ${r[2]} vs ${du}`);
    assert.ok(Math.abs(r[3] - dv) < 1e-3 * Math.max(1, Math.abs(dv)), `dv/dt ${i}: ${r[3]} vs ${dv}`);
  });
  // Pixel velocity is linear in the joint velocities.
  const twice = camera.project(q, qd.map((v) => 2 * v), points);
  for (let i = 0; i < points.length; ++i)
    for (const k of [2, 3]) assert.ok(Math.abs(twice[5 * i + k] - 2 * out[5 * i + k]) < 1e-9 * Math.max(1, Math.abs(out[5 * i + k])), 'linear in qd');
  // A point behind the camera is not imaged.
  const behind = camera.project(q, qd, [o.map((v, k) => v - 0.1 * z[k])]);
  assert.ok(behind[4] < 0 && Number.isNaN(behind[0]), 'point behind the camera');
  assert.throws(() => new vegam.Camera(model, { fx: 0 }), /fx and fy must be positive/);
  camera.delete();
  model.delete();
  console.log('Camera: pixel positions and velocities match the kinematics and finite differences');
}

// --- The inspection tour in every mode. ---
const planner = createPlanner({ vegam });
const tour = planner.buildTour();
const sample = (p, i) => ({ q: p.q.subarray(i * DOF, (i + 1) * DOF) });

function check(settings, label) {
  const s = { ...DEFAULT_SETTINGS, ...settings };
  const out = {};
  for (const mode of ['image', 'tool', 'stop']) {
    const r = planner.plan(tour, mode, s);
    out[mode] = r;
    // Captures in order, each at its path position.
    let last = 0;
    r.captures.forEach((c, k) => {
      assert.ok(c.t > last && c.t < r.duration, `${mode}: capture ${k} in order`);
      last = c.t;
    });
    // Joint limits hold (TOPPRA3 with enforcement, a little slack for sampling).
    for (const k of ['velocity', 'acceleration', 'jerk', 'camera'])
      assert.ok(Math.max(...r.ratio[k]) < 1.02, `${mode}: ${k} ${Math.max(...r.ratio[k])}`);
    // The camera stays above the board.
    for (let i = 0; i < r.t.length; ++i) assert.ok(r.cam[3 * i + 2] > BOARD_TOP + 0.1, `${mode}: camera above the board`);
    sample(r, 0);
  }
  const { image, tool, stop } = out;
  // Image speed: every image within the allowed blur, and the pixel speed
  // within the limit throughout the capture windows.
  for (const c of image.captures) assert.ok(c.blur <= s.blur * 1.005, `image: blur ${c.blur}`);
  assert.ok(Math.max(...image.ratio.image) < 1.02, `image: pixel speed ratio ${Math.max(...image.ratio.image)}`);
  // Camera speed cap: the camera speed stays under the cap in the windows.
  assert.ok(Math.max(...tool.ratio.cap) < 1.02, `tool: speed cap ratio ${Math.max(...tool.ratio.cap)}`);
  // Stop and go: no motion during the exposures.
  for (const c of stop.captures) assert.equal(c.blur, 0, 'stop: still at every capture');
  const blurred = tool.captures.filter((c) => c.blur > s.blur * 1.005).length;
  console.log(`${label}: image ${image.duration.toFixed(2)} s (worst ${Math.max(...image.captures.map((c) => c.blur)).toFixed(2)} px), ` +
    `tool ${tool.duration.toFixed(2)} s (${blurred} blurred, worst ${Math.max(...tool.captures.map((c) => c.blur)).toFixed(2)} px), ` +
    `stop ${stop.duration.toFixed(2)} s; cap ${(1000 * speedCap(s, 0.22)).toFixed(0)} mm/s`);
  return { ...out, blurred };
}

// Defaults: fly-by with the image limit is the fastest and sharp; the
// camera speed cap is slower and still blurs where the camera pans.
{
  const r = check({}, 'Defaults');
  assert.ok(r.image.duration < r.tool.duration, 'image speed beats the camera speed cap');
  assert.ok(r.image.duration < r.stop.duration, 'fly-by beats stop and go');
  assert.ok(r.blurred > 0, 'the camera speed cap blurs the panning capture');
  const pan = r.tool.captures.find((c, k) => tour.captures[k].name === 'Header J1, middle');
  assert.ok(pan.blur > 1.5 * DEFAULT_SETTINGS.blur, `pan blur ${pan.blur}`);
}
// A short exposure: both fly-by plans are fast and sharp.
check({ exposure: 100e-6 }, 'Exposure 100 us');
// A narrow window, a longer exposure.
check({ exposure: 600e-6, window: 0.005 }, 'Exposure 600 us, window 5 mm');
console.log('ok');
