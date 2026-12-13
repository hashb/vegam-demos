// RNEA dynamics and joint torque limits of the extension module (ext/).
// Run with node tests/dynamics.mjs
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import createVegam from '../wasm/vegam/vegam.js';
import { UR5_CHAIN, UR5_TORQUE_LIMITS } from '../ext/robots/ur5.js';

const vegam = await createVegam();
const fixture = JSON.parse(readFileSync(new URL('./fixtures/ur5e_dynamics.json', import.meta.url)));
const close = (a, b, tol, what) => {
  assert.equal(a.length, b.length, what);
  for (let i = 0; i < a.length; ++i)
    assert.ok(Math.abs(a[i] - b[i]) <= tol * (1 + Math.abs(b[i])), `${what}[${i}]: ${a[i]} vs ${b[i]}`);
};

// --- RNEA against Pinocchio (UR5e from vegam's URDF; fixed links lumped). ---
{
  const model = vegam.RobotModel.fromChain(fixture.chain);
  assert.equal(model.dof(), 6);
  close(model.gravity(), fixture.gravity, 0, 'gravity');
  const loaded = vegam.RobotModel.fromChain(fixture.chain);
  const p = fixture.payload;
  loaded.setPayload(p.mass, p.com, p.inertia);
  assert.equal(loaded.payload().mass, p.mass);
  for (const s of fixture.samples) {
    close(model.inverseDynamics(s.q, s.qd, s.qdd), s.tau, 1e-9, 'tau');
    close(loaded.inverseDynamics(s.q, s.qd, s.qdd), s.tauPayload, 1e-9, 'tau with payload');
    close(model.massMatrix(s.q), s.massMatrix, 1e-9, 'M(q)');
    const T = model.toolPose(s.q);  // column-major
    close([0, 1, 2, 3].flatMap((r) => [0, 1, 2, 3].map((c) => T[c * 4 + r])), s.toolPose.flat(), 1e-12, 'tool pose');
  }
  // Many samples at once: flat arrays, 6 values per sample.
  const all = (k) => fixture.samples.flatMap((s) => s[k]);
  close(model.inverseDynamics(all('q'), all('qd'), all('qdd')), all('tau'), 1e-9, 'batched tau');
  model.delete();
  loaded.delete();
  console.log(`RNEA matches Pinocchio at ${fixture.samples.length} random states, with and without payload`);
}

// --- Sanity checks on the UR5 model of the demos. ---
const ur5 = () => vegam.RobotModel.fromChain(UR5_CHAIN);
const Z = [0, 0, 0, 0, 0, 0];
{
  const m = ur5();
  const q = [0.3, -1.2, 1.4, -1.6, -1.57, 0.2];
  const g = m.inverseDynamics(q, Z, Z);
  assert.ok(Math.abs(g[0]) < 1e-12, 'no gravity torque about the vertical base axis');
  m.setGravity([0, 0, 9.81]);
  close(m.inverseDynamics(q, Z, Z), g.map((x) => -x), 1e-12, 'reversed gravity');
  m.setGravity([0, 0, 0]);
  close(m.inverseDynamics(q, Z, Z), Z, 0, 'no gravity, at rest');
  m.setGravity([0, 0, -9.81]);
  m.setPayload(0, [0, 0, 0.1]);
  close(m.inverseDynamics(q, Z, Z), g, 1e-12, 'zero payload');
  // A point mass at the flange adds m g times its lever arm, by virtual work:
  // tau_extra = J^T (0, 0, m g) with J from finite differences of the flange position.
  m.setPayload(5, [0, 0, 0]);
  const extra = m.inverseDynamics(q, Z, Z).map((x, i) => x - g[i]);
  const flange = (qq) => { const T = m.toolPose(qq); return [T[12], T[13], T[14]]; };
  for (let j = 0; j < 6; ++j) {
    const h = 1e-6, qp = q.slice(), qm = q.slice();
    qp[j] += h; qm[j] -= h;
    const dz = (flange(qp)[2] - flange(qm)[2]) / (2 * h);
    assert.ok(Math.abs(extra[j] - 5 * 9.81 * dz) < 1e-6, `payload gravity torque, joint ${j}`);
  }
  const M = m.massMatrix(q);
  for (let i = 0; i < 6; ++i) {
    assert.ok(M[i * 6 + i] > 0, 'positive diagonal');
    for (let j = 0; j < 6; ++j) assert.ok(Math.abs(M[i * 6 + j] - M[j * 6 + i]) < 1e-12, 'symmetric M');
  }
  m.delete();
}

// --- Torque-limited plans. ---
const waypoints = [
  [-0.9, -1.9, 1.9, -1.57, -1.57, 0],
  [-0.2, -1.1, 0.9, -1.4, -1.57, 0.4],
  [0.8, -1.3, 1.6, -1.9, -1.57, 1.0],
  [1.4, -2.0, 2.1, -1.7, -1.57, 1.2],
].flat();
// Loose velocity and acceleration limits, so that the torque limits bind.
const vmax = [6, 6, 6, 8, 8, 8], amax = [100, 100, 100, 150, 150, 150];
function planWith(mass, extra = () => {}) {
  const path = vegam.Path.blendedWaypoints(waypoints, 6, 0.1);
  const limits = new vegam.Constraints();
  limits.jointVelocity(vmax);
  limits.jointAcceleration(amax);
  const model = ur5();
  model.setPayload(mass, [0, 0, 0.12], [0.02, 0.02, 0.02]);
  limits.jointTorque(model, UR5_TORQUE_LIMITS);
  extra(limits, model);
  const r = vegam.plan(path, limits, { algorithm: 'toppra' });
  assert.ok(r.ok, `${r.status}: ${r.message}`);
  const smp = r.trajectory.sample(0.002);
  const tau = model.inverseDynamics(smp.q, smp.qd, smp.qdd);
  let peak = 0;
  for (let i = 0; i < tau.length; ++i) peak = Math.max(peak, Math.abs(tau[i]) / UR5_TORQUE_LIMITS[i % 6]);
  const out = { duration: r.duration, peak, model, smp, r };
  r.trajectory.delete(); r.path.delete(); path.delete(); limits.delete();
  return out;
}
{
  const runs = [0, 3, 6, 9].map((mass) => planWith(mass));
  for (const [i, run] of runs.entries()) {
    assert.ok(run.peak <= 1.005, `torque within limits, ${run.peak}`);
    if (i) assert.ok(run.duration > runs[i - 1].duration, 'heavier payload takes longer');
    run.model.delete();
  }
  console.log(`Torque-limited UR5: ${runs.map((r) => `${r.duration.toFixed(3)} s (peak ${r.peak.toFixed(3)})`).join(', ')} for 0, 3, 6, 9 kg`);

  // Asymmetric limits, friction, derating and a path-varying scale are accepted.
  const lo = UR5_TORQUE_LIMITS.map((x) => -x), hi = UR5_TORQUE_LIMITS;
  const v = planWith(3, (limits, model) => {
    limits.jointTorque(model, [lo, hi], { fs: 2, fv: [1, 1, 1, 0.2, 0.2, 0.2], torqueSpeedSlope: 5 }, { s: [0, 1], v: [1, 0.9] });
  });
  assert.ok(v.duration >= runs[1].duration);
  v.model.delete();

  // Torque rate (third order, TOPPRA3), through the same RNEA.
  const path = vegam.Path.blendedWaypoints(waypoints, 6, 0.1);
  const limits = new vegam.Constraints();
  limits.jointVelocity(vmax);
  limits.jointAcceleration(amax);
  limits.jointJerk(vmax.map((x) => 400));
  const model = ur5();
  model.setPayload(6, [0, 0, 0.12]);
  limits.jointTorque(model, UR5_TORQUE_LIMITS);
  limits.jointTorqueRate(model, UR5_TORQUE_LIMITS.map((x) => 4 * x));
  const r = vegam.plan(path, limits);
  assert.ok(r.ok, `${r.status}: ${r.message}`);
  assert.ok(r.maxLimitRatio <= 1.01, `torque-rate plan ratio ${r.maxLimitRatio}`);
  console.log(`Torque and torque-rate limits (TOPPRA3): ${r.duration.toFixed(3)} s, max limit ratio ${r.maxLimitRatio.toFixed(3)}`);
  r.trajectory.delete(); r.path.delete(); path.delete(); limits.delete();

  // Process wrench torque: verify J^T F against finite differences of toolPose,
  // and check that processTorque enforces ID + scale(s) J^T F <= limit.
  {
    const m = ur5();
    const q0 = [0.3, -1.1, 1.4, -1.2, 0.8, 0.2];
    const fTool = [15, -20, 80];
    const mTool = [1.5, -0.8, 2.2];
    const tauW = m.wrenchTorque(q0, fTool, mTool);
    // Finite-difference check for the translational part (moment = 0):
    const tauF = m.wrenchTorque(q0, fTool);
    const T0 = m.toolPose(q0);
    // Column-major 4x4: R * fTool
    const fw = [
      T0[0] * fTool[0] + T0[4] * fTool[1] + T0[8] * fTool[2],
      T0[1] * fTool[0] + T0[5] * fTool[1] + T0[9] * fTool[2],
      T0[2] * fTool[0] + T0[6] * fTool[1] + T0[10] * fTool[2],
    ];
    const eps = 1e-6;
    for (let j = 0; j < 6; ++j) {
      const qp = [...q0]; qp[j] += eps;
      const qm = [...q0]; qm[j] -= eps;
      const Tp = m.toolPose(qp), Tm = m.toolPose(qm);
      const dp = [(Tp[12] - Tm[12]) / (2 * eps), (Tp[13] - Tm[13]) / (2 * eps), (Tp[14] - Tm[14]) / (2 * eps)];
      const expected = dp[0] * fw[0] + dp[1] * fw[1] + dp[2] * fw[2];
      assert.ok(Math.abs(tauF[j] - expected) < 1e-5, `wrenchTorque joint ${j}: ${tauF[j]} vs ${expected}`);
    }
    assert.ok(Math.abs(tauW[5] - mTool[2]) < 1e-5, `wrist_3 axial moment: ${tauW[5]} vs ${mTool[2]}`);

    const pwPath = vegam.Path.blendedWaypoints(waypoints, 6, 0.1);
    const [s0, s1] = pwPath.interval();
    const eng = { s: [s0, 0.3 * s1, 0.35 * s1, 0.65 * s1, 0.7 * s1, s1], v: [0, 0, 1, 1, 0, 0] };
    const lim0 = new vegam.Constraints();
    lim0.jointVelocity(vmax);
    lim0.jointAcceleration(amax);
    lim0.jointTorque(m, UR5_TORQUE_LIMITS);
    const r0 = vegam.plan(pwPath, lim0, { algorithm: 'toppra' });

    const lim1 = new vegam.Constraints();
    lim1.jointVelocity(vmax);
    lim1.jointAcceleration(amax);
    lim1.processTorque(m, UR5_TORQUE_LIMITS, { force: [0, 0, -90] }, eng);
    const r1 = vegam.plan(pwPath, lim1, { algorithm: 'toppra' });
    assert.ok(r0.ok && r1.ok, `processTorque solve failed: ${r1.status} ${r1.message}`);
    assert.ok(r1.maxLimitRatio <= 1.01, `processTorque ratio ${r1.maxLimitRatio}`);
    const smp = r1.trajectory.sample(0.005);
    const tauDyn = m.inverseDynamics(smp.q, smp.qd, smp.qdd);
    const tauExt = m.wrenchTorque(smp.q, [0, 0, -90], null, smp.s.map((sv) => {
      if (sv <= 0.3 * s1 || sv >= 0.7 * s1) return 0;
      if (sv >= 0.35 * s1 && sv <= 0.65 * s1) return 1;
      return sv < 0.35 * s1 ? (sv - 0.3 * s1) / (0.05 * s1) : (0.7 * s1 - sv) / (0.05 * s1);
    }));
    let peak = 0;
    for (let i = 0; i < tauDyn.length; ++i)
      peak = Math.max(peak, Math.abs(tauDyn[i] + tauExt[i]) / UR5_TORQUE_LIMITS[i % 6]);
    assert.ok(peak <= 1.01, `sampled total torque ratio ${peak}`);
    assert.ok(r1.duration > r0.duration, `processTorque duration ${r1.duration} <= ${r0.duration}`);
    console.log(`Process wrench torque: ${r0.duration.toFixed(3)} s (no load) -> ${r1.duration.toFixed(3)} s (90 N wrench, peak ${peak.toFixed(3)})`);
    r0.trajectory.delete(); r0.path.delete();
    r1.trajectory.delete(); r1.path.delete();
    lim0.delete(); lim1.delete(); pwPath.delete(); m.delete();
  }

  // A copy of the model is taken when the constraint is added.
  const c = new vegam.Constraints();
  model.setPayload(0, [0, 0, 0]);
  c.jointTorque(model, UR5_TORQUE_LIMITS);
  model.setPayload(30, [0, 0, 0]);
  const p2 = vegam.Path.blendedWaypoints(waypoints, 6, 0.1);
  assert.ok(vegam.plan(p2, c).ok, 'the 30 kg payload set afterwards is not in the constraint');
  // Bad input throws a JavaScript Error.
  assert.throws(() => c.jointTorque(model, [1, 2, 3]), /one value per joint/);
  assert.throws(() => model.inverseDynamics([0, 0], Z, Z), /multiple of dof|values/);
  assert.throws(() => vegam.RobotModel.fromChain([{ type: 'ball' }]), /unknown joint type/);
  c.delete(); p2.delete(); model.delete();
}
console.log('ok');
