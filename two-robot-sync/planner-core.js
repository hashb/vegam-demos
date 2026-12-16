import { DEFAULT_LIMITS, HOME } from '../bin-picking/cell.js';
import { DOF, ik, tcpPose } from '../bin-picking/kinematics.js';
import {
  ARM_A_BASE, ARM_B_BASE, CONTROLLER_TICK, DEFAULT_SETTINGS, PANEL, RANGES,
  SAMPLE_DT, SYNC_POSES, gripperTargets,
} from './cell.js';

const SUBSTEPS = 6; // rigid-body pose interpolation subdivisions per segment
const SEED_A = [-1.45, -1.45, 1.55, -1.65, -Math.PI / 2, 0];
const SEED_B = [-1.65, -1.45, 1.55, -1.65, -Math.PI / 2, 0];

function validate(settings) {
  for (const key of ['armBSpeed', 'blend']) {
    const [lo, hi] = RANGES[key];
    const v = settings[key];
    if (!Number.isFinite(v) || v < lo || v > hi)
      throw new Error(`${key} (${v}) is outside [${lo}, ${hi}]`);
  }
}

function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
function add(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
function lerp3(a, b, f) { return [a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])]; }

function solveArmIk(worldTarget, approach, baseOffset, seed, label) {
  const localTarget = sub(worldTarget, baseOffset);
  const res = ik(localTarget, approach, seed);
  if (!res.ok || res.q[2] <= 0)
    throw new Error(`Unreachable ${label} pose at (${worldTarget.map((x) => x.toFixed(3)).join(', ')})`);
  return Array.from(res.q);
}

// World TCP position and approach axis for an arm at configuration q.
function worldTcp(q, baseOffset) {
  const T = tcpPose(q);
  return {
    p: [T[3] + baseOffset[0], T[7] + baseOffset[1], T[11] + baseOffset[2]],
    z: [T[2], T[6], T[10]],
  };
}

export function buildGeometry() {
  const wpsA = [], wpsB = [], wps12 = [];
  const syncIndices = []; // waypoint index of each SYNC_POSES station
  const segWpsA = [], segWpsB = [];

  let seedA = SEED_A, seedB = SEED_B;

  for (let k = 0; k < SYNC_POSES.length; ++k) {
    if (k === 0) {
      const { pA, pB, approach } = gripperTargets(SYNC_POSES[0]);
      const qA = solveArmIk(pA, approach, ARM_A_BASE, seedA, 'Arm A WP0');
      const qB = solveArmIk(pB, approach, ARM_B_BASE, seedB, 'Arm B WP0');
      syncIndices.push(0);
      wpsA.push(qA); wpsB.push(qB); wps12.push([...qA, ...qB]);
      seedA = qA; seedB = qB;
      continue;
    }

    const prev = SYNC_POSES[k - 1], curr = SYNC_POSES[k];
    const segA = [wpsA.at(-1)], segB = [wpsB.at(-1)];
    for (let s = 1; s <= SUBSTEPS; ++s) {
      const f = s / SUBSTEPS;
      const pose = { p: lerp3(prev.p, curr.p, f), rpy: lerp3(prev.rpy, curr.rpy, f) };
      const { pA, pB, approach } = gripperTargets(pose);
      const qA = solveArmIk(pA, approach, ARM_A_BASE, seedA, `Arm A seg${k}.${s}`);
      const qB = solveArmIk(pB, approach, ARM_B_BASE, seedB, `Arm B seg${k}.${s}`);
      wpsA.push(qA); wpsB.push(qB); wps12.push([...qA, ...qB]);
      segA.push(qA); segB.push(qB);
      seedA = qA; seedB = qB;
    }
    syncIndices.push(wpsA.length - 1);
    segWpsA.push(segA);
    segWpsB.push(segB);
  }

  return {
    flatA: wpsA.flat(),
    flatB: wpsB.flat(),
    flat12: wps12.flat(),
    syncIndices,
    segWpsA,
    segWpsB,
    syncPointsA: syncIndices.map((idx) => worldTcp(wpsA[idx], ARM_A_BASE).p),
    syncPointsB: syncIndices.map((idx) => worldTcp(wpsB[idx], ARM_B_BASE).p),
  };
}

function limitsFor(vegam, scale) {
  const l = new vegam.Constraints();
  l.jointVelocity(DEFAULT_LIMITS.velocity.map((v) => v * scale));
  l.jointAcceleration(DEFAULT_LIMITS.acceleration.map((v) => v * scale));
  l.jointJerk(DEFAULT_LIMITS.jerk.map((v) => v * scale));
  return l;
}

function limits12For(vegam, scaleB) {
  const l = new vegam.Constraints();
  l.jointVelocity([...DEFAULT_LIMITS.velocity, ...DEFAULT_LIMITS.velocity.map((v) => v * scaleB)]);
  l.jointAcceleration([...DEFAULT_LIMITS.acceleration, ...DEFAULT_LIMITS.acceleration.map((v) => v * scaleB)]);
  l.jointJerk([...DEFAULT_LIMITS.jerk, ...DEFAULT_LIMITS.jerk.map((v) => v * scaleB)]);
  return l;
}

function planSingle(vegam, flat, dof, blend, limits, duration = null) {
  const path = vegam.Path.blendedWaypoints(flat, dof, blend);
  let res;
  try {
    const opts = { cycleTime: CONTROLLER_TICK };
    if (duration != null) opts.duration = duration;
    res = vegam.plan(path, limits, opts);
    if (!res.ok) throw new Error(`${res.status}: ${res.message}`);
    const knots = path.waypointPositions();
    const [s0, s1] = path.interval();
    return { path, res, knots, s0, s1 };
  } catch (err) {
    res?.trajectory?.delete();
    res?.bestAttempt?.delete();
    res?.path?.delete();
    path.delete();
    throw err;
  }
}

// Sample a trajectory on an explicit time grid [0, dt, ..., T_total], clamping
// at its final pose if T_total > traj.duration (when the faster arm waits!).
function sampleOnGrid(traj, duration, s0, s1, times, dof) {
  const n = times.length;
  const q = new Float64Array(n * dof);
  const prog = new Float64Array(n);
  const clamped = Float64Array.from(times, (t) => Math.min(t, duration));
  const ev = traj.evalAt(clamped);
  q.set(ev.q);
  const span = Math.max(1e-9, s1 - s0);
  for (let i = 0; i < n; ++i) prog[i] = ((ev.s[i] - s0) / span) * 100;
  return { q, prog };
}

function buildCombinedResult(times, qA, qB, progA, progB, syncTimesA, syncTimesB, durA, durB, segmentNotes) {
  const n = times.length;
  const tcpA = new Float64Array(n * 3);
  const tcpB = new Float64Array(n * 3);
  const spanErrMm = new Float64Array(n);
  let peakSpanErrMm = 0;

  for (let i = 0; i < n; ++i) {
    const qa = qA.subarray(i * DOF, (i + 1) * DOF);
    const qb = qB.subarray(i * DOF, (i + 1) * DOF);
    const a = worldTcp(qa, ARM_A_BASE).p;
    const b = worldTcp(qb, ARM_B_BASE).p;
    tcpA.set(a, i * 3);
    tcpB.set(b, i * 3);
    const dist = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    const errMm = Math.abs(dist - PANEL.gripSpan) * 1000;
    spanErrMm[i] = errMm;
    if (errMm > peakSpanErrMm) peakSpanErrMm = errMm;
  }

  let maxSyncSkewMs = 0;
  for (let k = 0; k < syncTimesA.length; ++k) {
    maxSyncSkewMs = Math.max(maxSyncSkewMs, Math.abs(syncTimesA[k] - syncTimesB[k]) * 1000);
  }

  return {
    t: times,
    qA, qB,
    progA, progB,
    tcpA, tcpB,
    spanErrMm,
    syncTimesA,
    syncTimesB,
    durationA: durA,
    durationB: durB,
    duration: Math.max(durA, durB),
    arrivalGap: Math.abs(durA - durB),
    peakSpanErrMm,
    maxSyncSkewMs,
    segmentNotes,
  };
}

function makeTimeGrid(totalDur) {
  const n = Math.max(2, Math.ceil(totalDur / SAMPLE_DT) + 1);
  return Float64Array.from({ length: n }, (_, i) => Math.min(totalDur, i * SAMPLE_DT));
}

export function createDualArmPlanner(vegam) {
  const geom = buildGeometry();

  return {
    plan(input = {}) {
      const settings = { ...DEFAULT_SETTINGS, ...input };
      validate(settings);
      const scaleB = settings.armBSpeed / 100;
      const blend = settings.blend;

      const limA = limitsFor(vegam, 1.0);
      const limB = limitsFor(vegam, scaleB);
      const lim12 = limits12For(vegam, scaleB);

      try {
        // 1) Independent time-optimal plans on the full blended path
        const indA = planSingle(vegam, geom.flatA, DOF, blend, limA);
        const indB = planSingle(vegam, geom.flatB, DOF, blend, limB);
        let independent, endSynced;
        try {
          const indDur = Math.max(indA.res.duration, indB.res.duration);
          const indT = makeTimeGrid(indDur);
          const sA = sampleOnGrid(indA.res.trajectory, indA.res.duration, indA.s0, indA.s1, indT, DOF);
          const sB = sampleOnGrid(indB.res.trajectory, indB.res.duration, indB.s0, indB.s1, indT, DOF);
          const syncA = geom.syncIndices.map((idx) => indA.res.trajectory.timeAtPathPosition(indA.knots[idx]));
          const syncB = geom.syncIndices.map((idx) => indB.res.trajectory.timeAtPathPosition(indB.knots[idx]));
          independent = buildCombinedResult(
            indT, sA.q, sB.q, sA.prog, sB.prog, syncA, syncB,
            indA.res.duration, indB.res.duration, null,
          );

          // 2) End-synced: stretch the faster arm to max(T_A, T_B) with `duration`
          const targetDur = Math.max(indA.res.duration, indB.res.duration);
          const endT = makeTimeGrid(targetDur);
          let stretchA = null, stretchB = null;
          try {
            const useA = indA.res.duration < targetDur - 1e-4
              ? (stretchA = planSingle(vegam, geom.flatA, DOF, blend, limA, targetDur))
              : indA;
            const useB = indB.res.duration < targetDur - 1e-4
              ? (stretchB = planSingle(vegam, geom.flatB, DOF, blend, limB, targetDur))
              : indB;
            const eA = sampleOnGrid(useA.res.trajectory, useA.res.duration, useA.s0, useA.s1, endT, DOF);
            const eB = sampleOnGrid(useB.res.trajectory, useB.res.duration, useB.s0, useB.s1, endT, DOF);
            const eSyncA = geom.syncIndices.map((idx) => useA.res.trajectory.timeAtPathPosition(useA.knots[idx]));
            const eSyncB = geom.syncIndices.map((idx) => useB.res.trajectory.timeAtPathPosition(useB.knots[idx]));
            endSynced = buildCombinedResult(
              endT, eA.q, eB.q, eA.prog, eB.prog, eSyncA, eSyncB,
              useA.res.duration, useB.res.duration, null,
            );
          } finally {
            for (const item of [stretchA, stretchB]) {
              item?.res?.trajectory?.delete();
              item?.res?.bestAttempt?.delete();
              item?.res?.path?.delete();
              item?.path?.delete();
            }
          }
        } finally {
          for (const item of [indA, indB]) {
            item.res.trajectory.delete();
            item.res.bestAttempt?.delete();
            item.res.path?.delete();
            item.path.delete();
          }
        }

        // 3) Step-synced: plan every segment for both arms, take max(T_A,k, T_B,k),
        //    and stretch the faster arm with `duration` so every sync waypoint lines up!
        const nSeg = geom.segWpsA.length;
        const stepTList = [], stepQAList = [], stepQBList = [], stepProgA = [], stepProgB = [];
        const stepSyncTimes = [0];
        const segmentNotes = [];
        let offset = 0;

        for (let k = 0; k < nSeg; ++k) {
          const flatA = geom.segWpsA[k].flat();
          const flatB = geom.segWpsB[k].flat();
          const segBlend = Math.min(blend, 0.03);
          const rawA = planSingle(vegam, flatA, DOF, segBlend, limA);
          const rawB = planSingle(vegam, flatB, DOF, segBlend, limB);
          let stA = null, stB = null;
          try {
            const segDur = Math.max(rawA.res.duration, rawB.res.duration);
            const useA = rawA.res.duration < segDur - 1e-4
              ? (stA = planSingle(vegam, flatA, DOF, segBlend, limA, segDur))
              : rawA;
            const useB = rawB.res.duration < segDur - 1e-4
              ? (stB = planSingle(vegam, flatB, DOF, segBlend, limB, segDur))
              : rawB;

            segmentNotes.push({
              segment: k + 1,
              tA: rawA.res.duration,
              tB: rawB.res.duration,
              synced: segDur,
              bottleneck: rawA.res.duration >= rawB.res.duration ? 'A' : 'B',
            });

            const segGrid = makeTimeGrid(segDur);
            const evA = sampleOnGrid(useA.res.trajectory, useA.res.duration, useA.s0, useA.s1, segGrid, DOF);
            const evB = sampleOnGrid(useB.res.trajectory, useB.res.duration, useB.s0, useB.s1, segGrid, DOF);
            const startIdx = stepTList.length ? 1 : 0;
            const p0 = (k / nSeg) * 100;
            const dp = 100 / nSeg;
            for (let i = startIdx; i < segGrid.length; ++i) {
              stepTList.push(offset + segGrid[i]);
              stepProgA.push(p0 + (evA.prog[i] / 100) * dp);
              stepProgB.push(p0 + (evB.prog[i] / 100) * dp);
              for (let j = 0; j < DOF; ++j) {
                stepQAList.push(evA.q[i * DOF + j]);
                stepQBList.push(evB.q[i * DOF + j]);
              }
            }
            offset += segDur;
            stepSyncTimes.push(offset);
          } finally {
            for (const item of [rawA, rawB, stA, stB]) {
              item?.res?.trajectory?.delete();
              item?.res?.bestAttempt?.delete();
              item?.res?.path?.delete();
              item?.path?.delete();
            }
          }
        }
        const stepSynced = buildCombinedResult(
          Float64Array.from(stepTList),
          Float64Array.from(stepQAList),
          Float64Array.from(stepQBList),
          Float64Array.from(stepProgA),
          Float64Array.from(stepProgB),
          stepSyncTimes,
          [...stepSyncTimes],
          offset,
          offset,
          segmentNotes,
        );

        // 4) Coupled 12-DOF: one 12-joint blended path with shared limits!
        const c12 = planSingle(vegam, geom.flat12, 12, blend, lim12);
        let coupled;
        try {
          const cDur = c12.res.duration;
          const cT = makeTimeGrid(cDur);
          const ev12 = sampleOnGrid(c12.res.trajectory, cDur, c12.s0, c12.s1, cT, 12);
          const qA12 = new Float64Array(cT.length * DOF);
          const qB12 = new Float64Array(cT.length * DOF);
          for (let i = 0; i < cT.length; ++i) {
            qA12.set(ev12.q.subarray(i * 12, i * 12 + DOF), i * DOF);
            qB12.set(ev12.q.subarray(i * 12 + DOF, (i + 1) * 12), i * DOF);
          }
          const cSync = geom.syncIndices.map((idx) => c12.res.trajectory.timeAtPathPosition(c12.knots[idx]));
          coupled = buildCombinedResult(
            cT, qA12, qB12, ev12.prog, new Float64Array(ev12.prog), cSync, [...cSync],
            cDur, cDur, null,
          );
        } finally {
          c12.res.trajectory.delete();
          c12.res.bestAttempt?.delete();
          c12.res.path?.delete();
          c12.path.delete();
        }

        return {
          settings,
          syncPointsA: geom.syncPointsA,
          syncPointsB: geom.syncPointsB,
          syncNames: SYNC_POSES.map((p) => p.name),
          coupled,
          stepSynced,
          endSynced,
          independent,
        };
      } finally {
        limA.delete();
        limB.delete();
        lim12.delete();
      }
    },
    delete() {},
  };
}
