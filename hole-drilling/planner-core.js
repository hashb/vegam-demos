import { DEFAULT_LIMITS, HOME } from '../bin-picking/cell.js';
import { DOF, buildVegamChain, ik, linearIk } from '../bin-picking/kinematics.js';
import { UR5_TORQUE_LIMITS } from '../ext/robots/ur5.js';
import {
  AIR_SPEED, CLEARANCE, CONTROLLER_TICK, DEFAULT_SETTINGS, DRILL_CHAIN,
  DRILL_SEED, JOINT_STIFFNESS, PLUNGE_DEPTH, RANGES, RETRACT_SPEED,
  generateHoles, panelPoint,
} from './cell.js';

export const SAMPLE_DT = CONTROLLER_TICK * 2; // 8 ms plot/render sampling (ticks are 4 ms)
const BLEND = 0.036;
const SPINDLE_REACTION_MOMENT = [0, 0, 2.2]; // N·m cutting torque about drill Z

function validate(settings) {
  for (const key of ['thrustForce', 'plungeFeed']) {
    const [lo, hi] = RANGES[key];
    const v = settings[key];
    if (!Number.isFinite(v) || v < lo || v > hi)
      throw new Error(`${key} (${v}) is outside [${lo}, ${hi}]`);
  }
}

function solvePose(point, approach, seed) {
  const res = ik(point, approach, seed);
  if (!res.ok || res.q[2] <= 0)
    throw new Error(`Unreachable drill pose (${point.map((x) => x.toFixed(3)).join(', ')})`);
  return Array.from(res.q);
}

export function buildHoleWaypoints(holes) {
  const waypoints = [];
  const holeSpans = []; // { hoverInIdx, entryIdx, bottomIdx, retractIdx }
  const rrMoves = [];   // { type: 'air'|'plunge'|'retract', holeIdx, waypoints }

  let seed = solvePose(panelPoint(holes[0].alpha, holes[0].y, -CLEARANCE), holes[0].approach, DRILL_SEED);

  for (let i = 0; i < holes.length; ++i) {
    const h = holes[i];
    const pHover = panelPoint(h.alpha, h.y, -CLEARANCE);
    const pEntry = panelPoint(h.alpha, h.y, -0.003);
    const pBottom = panelPoint(h.alpha, h.y, PLUNGE_DEPTH);

    const qHover = solvePose(pHover, h.approach, seed);
    if (i > 0) {
      rrMoves.push({ type: 'air', holeIdx: i, waypoints: [waypoints.at(-1), qHover] });
    }
    const hoverInIdx = waypoints.length;
    waypoints.push(qHover);
    seed = qHover;

    // Straight plunge along local surface normal (entry -> bottom).
    const qEntry = solvePose(pEntry, h.approach, seed);
    const plungeLine = linearIk(pEntry, pBottom, h.approach, qEntry, 0.00025);
    if (!plungeLine) throw new Error(`Straight plunge failed at hole ${i + 1}`);

    const entryIdx = waypoints.length;
    waypoints.push(qEntry);
    const plungeQs = [qEntry];
    for (const q of plungeLine.slice(1)) {
      const arr = Array.from(q);
      waypoints.push(arr);
      plungeQs.push(arr);
    }
    const bottomIdx = waypoints.length - 1;
    seed = waypoints.at(-1);

    // Retract straight out along normal back to hover clearance.
    const retractIdx = waypoints.length;
    waypoints.push(qHover);
    seed = qHover;

    holeSpans.push({ hoverInIdx, entryIdx, bottomIdx, retractIdx });

    // Rest-to-rest program: approach to entry, plunge to bottom, retract to hover.
    rrMoves.push({ type: 'air', holeIdx: i, waypoints: [qHover, qEntry] });
    rrMoves.push({ type: 'plunge', holeIdx: i, waypoints: plungeQs });
    rrMoves.push({ type: 'retract', holeIdx: i, waypoints: [plungeQs.at(-1), qHover] });
  }

  return { flat: waypoints.flat(), holeSpans, rrMoves };
}

function scheduleAt(s, schedule) {
  const knots = schedule.s, vals = schedule.v;
  if (s <= knots[0]) return vals[0];
  for (let i = 1; i < knots.length; ++i) {
    if (s <= knots[i]) {
      const ds = knots[i] - knots[i - 1];
      const f = ds > 1e-12 ? (s - knots[i - 1]) / ds : 1;
      return vals[i - 1] + f * (vals[i] - vals[i - 1]);
    }
  }
  return vals.at(-1);
}

function buildSchedules(knots, holeSpans, start, end, plungeFeed) {
  const airRatio = Math.max(1.0, AIR_SPEED / plungeFeed);
  const retractRatio = Math.max(1.0, RETRACT_SPEED / plungeFeed);
  const latAirRatio = Math.max(1.0, AIR_SPEED / 0.008);

  const zS = [], zV = [];
  const latS = [], latV = [];
  const engS = [], engV = [];

  const push = (sArr, vArr, sk, vk) => {
    if (sArr.length && sk < sArr.at(-1)) sk = sArr.at(-1);
    if (sArr.length && Math.abs(sk - sArr.at(-1)) < 1e-7) {
      vArr[vArr.length - 1] = vk;
      return;
    }
    sArr.push(sk);
    vArr.push(vk);
  };

  push(zS, zV, start, airRatio);
  push(latS, latV, start, latAirRatio);
  push(engS, engV, start, 0);

  for (const { hoverInIdx, entryIdx, bottomIdx, retractIdx } of holeSpans) {
    const sHover = knots[hoverInIdx];
    const sEntry = knots[entryIdx];
    const sBot = knots[bottomIdx];
    const sRet = knots[retractIdx];
    const dIn = sEntry - sHover;
    const dPlunge = sBot - sEntry;
    const dOut = sRet - sBot;

    // Drill-axis speed: fast air -> plungeFeed during plunge -> retractSpeed on retract -> air.
    push(zS, zV, sHover + 0.45 * dIn, airRatio);
    push(zS, zV, sEntry, 1.0);
    push(zS, zV, sBot, 1.0);
    push(zS, zV, sBot + 0.12 * dOut, retractRatio);
    push(zS, zV, sRet, airRatio);

    // Lateral speed in drill frame: tightly capped to avoid side-loading the bit during plunge.
    push(latS, latV, sHover + 0.55 * dIn, latAirRatio);
    push(latS, latV, sEntry, 1.0);
    push(latS, latV, sBot + 0.15 * dOut, 1.0);
    push(latS, latV, sRet, latAirRatio);

    // Thrust wrench engagement: ramps on as drill bit enters skin, drops off right after bottom.
    push(engS, engV, sEntry, 0);
    push(engS, engV, sEntry + 0.12 * dPlunge, 1);
    push(engS, engV, sBot, 1);
    push(engS, engV, sBot + 0.10 * dOut, 0);
  }

  push(zS, zV, end, airRatio);
  push(latS, latV, end, latAirRatio);
  push(engS, engV, end, 0);

  return {
    zScale: { s: zS, v: zV },
    latScale: { s: latS, v: latV },
    engagement: { s: engS, v: engV },
  };
}

function evaluateTrajectory(t, q, qd, qdd, qddd, engSamples, holeCompleteTimes, plungeWindows,
                            model, chain, thrustForce, solveMs) {
  const n = t.length;
  const tool = chain.toolStates(q, qd, qdd, qddd);
  const frame = model.toolFrameStates(q, qd, qdd, qddd);
  const tauDyn = model.inverseDynamics(q, qd, qdd);
  const force = [0, 0, thrustForce];
  const tauExt = model.wrenchTorque(q, force, SPINDLE_REACTION_MOMENT, engSamples);

  const xyz = new Float64Array(n * 3);
  const feedZ = new Float64Array(n);
  const speed = new Float64Array(n);
  const torqueRatio = new Float64Array(n);
  const thrustRatio = new Float64Array(n);
  const worstJoint = new Uint8Array(n);

  let maxTorqueRatio = 0;
  let maxThrustRatio = 0;
  let maxPlungeFeed = 0;
  let overloadSamples = 0;

  for (let i = 0; i < n; ++i) {
    const k = i * 12;
    xyz[i * 3] = tool[k]; xyz[i * 3 + 1] = tool[k + 1]; xyz[i * 3 + 2] = tool[k + 2];
    speed[i] = Math.hypot(tool[k + 3], tool[k + 4], tool[k + 5]);
    feedZ[i] = frame[k + 5]; // local tool +Z velocity (+ into panel, - retracting)
    if (engSamples[i] > 0.5 && feedZ[i] > maxPlungeFeed) maxPlungeFeed = feedZ[i];

    let peakTot = 0, peakExt = 0, wj = 0;
    for (let j = 0; j < DOF; ++j) {
      const idx = i * DOF + j;
      const lim = UR5_TORQUE_LIMITS[j];
      const rTot = Math.abs(tauDyn[idx] + tauExt[idx]) / lim;
      const rExt = Math.abs(tauExt[idx]) / lim;
      if (rTot > peakTot) { peakTot = rTot; wj = j; }
      if (rExt > peakExt) peakExt = rExt;
    }
    torqueRatio[i] = peakTot;
    thrustRatio[i] = peakExt;
    worstJoint[i] = wj;
    if (peakTot > maxTorqueRatio) maxTorqueRatio = peakTot;
    if (peakExt > maxThrustRatio) maxThrustRatio = peakExt;
    if (peakTot > 1.015) ++overloadSamples;
  }

  return {
    t, q, xyz, feedZ, speed,
    engagement: engSamples,
    torqueRatio, thrustRatio, worstJoint,
    holeCompleteTimes, plungeWindows,
    duration: n ? t[n - 1] : 0,
    perHole: holeCompleteTimes.length ? (n ? t[n - 1] : 0) / holeCompleteTimes.length : 0,
    maxTorqueRatio,
    maxThrustRatio,
    maxPlungeFeed,
    overloadSamples,
    solveMs,
  };
}

export function createDrillingPlanner(vegam) {
  const chain = buildVegamChain(vegam);
  const model = vegam.RobotModel.fromChain(DRILL_CHAIN);
  const cutter = new vegam.CutterCompliance(model, JOINT_STIFFNESS, 420);
  const cache = new Map();

  function getPattern(pattern) {
    if (cache.has(pattern)) return cache.get(pattern);
    const holes = generateHoles(pattern);
    const geom = buildHoleWaypoints(holes);
    const entry = { holes, ...geom };
    cache.set(pattern, entry);
    return entry;
  }

  function solveBlended(geom, settings, includeWrench) {
    const plungeFeed = settings.plungeFeed / 1000;
    const path = vegam.Path.blendedWaypoints(geom.flat, DOF, BLEND);
    const limits = new vegam.Constraints();
    let result;
    try {
      const knots = path.waypointPositions();
      const [start, end] = path.interval();
      const { zScale, latScale, engagement } = buildSchedules(knots, geom.holeSpans, start, end, plungeFeed);

      if (includeWrench) {
        limits.jointVelocity(DEFAULT_LIMITS.velocity);
        limits.jointAcceleration([12, 12, 16, 22, 22, 22]);
        limits.toolFrameVelocity(model, plungeFeed, { axes: [2] }, zScale);
        limits.toolFrameVelocity(model, 0.008, { axes: [0, 1] }, latScale);
        limits.toolAccelerationNorm(chain, 6.0);
        limits.processTorque(
          model,
          UR5_TORQUE_LIMITS,
          { force: [0, 0, settings.thrustForce], moment: SPINDLE_REACTION_MOMENT },
          engagement,
        );
        if (settings.deflectionCap) {
          limits.toolDeflection(cutter, 0.00035, engagement);
        }
      } else {
        limits.jointVelocity(DEFAULT_LIMITS.velocity);
        limits.jointAcceleration([22, 22, 28, 40, 40, 40]);
      }

      const t0 = performance.now();
      result = vegam.plan(path, limits, { algorithm: 'toppra', cycleTime: CONTROLLER_TICK });
      const solveMs = performance.now() - t0;
      if (!result.ok) throw new Error(`${result.status}: ${result.message}`);

      const { t, s, q, qd, qdd, qddd } = result.trajectory.sample(SAMPLE_DT);
      const engSamples = Float64Array.from(s, (sv) => scheduleAt(sv, engagement));
      const holeCompleteTimes = geom.holeSpans.map((sp) => result.trajectory.timeAtPathPosition(knots[sp.bottomIdx]));
      const plungeWindows = geom.holeSpans.map((sp) => [
        result.trajectory.timeAtPathPosition(knots[sp.entryIdx]),
        result.trajectory.timeAtPathPosition(knots[sp.bottomIdx]),
      ]);
      return evaluateTrajectory(
        t, q, qd, qdd, qddd, engSamples, holeCompleteTimes, plungeWindows,
        model, chain, settings.thrustForce, solveMs,
      );
    } finally {
      result?.trajectory?.delete();
      result?.bestAttempt?.delete();
      result?.path?.delete();
      limits.delete();
      path.delete();
    }
  }

  function solveRestToRest(geom, settings) {
    const plungeFeed = settings.plungeFeed / 1000;
    const tList = [], qList = [], qdList = [], qddList = [], qdddList = [], engList = [];
    const holeCompleteTimes = [];
    const plungeWindows = [];
    let offset = 0;
    let totalSolveMs = 0;

    for (const seg of geom.rrMoves) {
      const flat = seg.waypoints.flat();
      const path = vegam.Path.blendedWaypoints(flat, DOF, 0.015);
      const limits = new vegam.Constraints();
      let result;
      try {
        const [s0, s1] = path.interval();
        const isPlunge = seg.type === 'plunge';
        const isRetract = seg.type === 'retract';
        const eng = isPlunge
          ? { s: [s0, s0 + 0.12 * (s1 - s0), s1], v: [0, 1, 1] }
          : null;

        limits.jointVelocity(DEFAULT_LIMITS.velocity);
        limits.jointAcceleration([10, 10, 12, 18, 18, 18]);
        limits.toolAccelerationNorm(chain, 6.0);
        if (isPlunge) {
          limits.toolFrameVelocity(model, plungeFeed, { axes: [2] });
          limits.toolFrameVelocity(model, 0.008, { axes: [0, 1] });
          limits.processTorque(
            model, UR5_TORQUE_LIMITS,
            { force: [0, 0, settings.thrustForce], moment: SPINDLE_REACTION_MOMENT },
            eng,
          );
          if (settings.deflectionCap) limits.toolDeflection(cutter, 0.00035, eng);
        } else {
          limits.toolFrameVelocity(model, isRetract ? RETRACT_SPEED : AIR_SPEED);
          limits.jointTorque(model, UR5_TORQUE_LIMITS);
        }

        const t0 = performance.now();
        result = vegam.plan(path, limits, { algorithm: 'toppra', cycleTime: CONTROLLER_TICK });
        totalSolveMs += performance.now() - t0;
        if (!result.ok) throw new Error(`Rest-to-rest: ${result.status} ${result.message}`);

        const { t, s, q, qd, qdd, qddd } = result.trajectory.sample(SAMPLE_DT);
        if (isPlunge) {
          plungeWindows.push([offset, offset + result.duration]);
          holeCompleteTimes.push(offset + result.duration);
        }
        const startIdx = tList.length ? 1 : 0;
        for (let i = startIdx; i < t.length; ++i) {
          tList.push(offset + t[i]);
          engList.push(isPlunge ? scheduleAt(s[i], eng) : 0);
          for (let j = 0; j < DOF; ++j) {
            qList.push(q[i * DOF + j]);
            qdList.push(qd[i * DOF + j]);
            qddList.push(qdd[i * DOF + j]);
            qdddList.push(qddd[i * DOF + j]);
          }
        }
        offset += result.duration;
      } finally {
        result?.trajectory?.delete();
        result?.bestAttempt?.delete();
        result?.path?.delete();
        limits.delete();
        path.delete();
      }
    }

    return evaluateTrajectory(
      Float64Array.from(tList),
      Float64Array.from(qList),
      Float64Array.from(qdList),
      Float64Array.from(qddList),
      Float64Array.from(qdddList),
      Float64Array.from(engList),
      holeCompleteTimes,
      plungeWindows,
      model, chain, settings.thrustForce, totalSolveMs,
    );
  }

  return {
    plan(input = {}) {
      const settings = { ...DEFAULT_SETTINGS, ...input };
      validate(settings);
      const geom = getPattern(settings.pattern);
      const blended = solveBlended(geom, settings, true);
      const restToRest = solveRestToRest(geom, settings);
      const noWrench = solveBlended(geom, settings, false);
      return {
        settings,
        holes: geom.holes,
        blended,
        restToRest,
        noWrench,
      };
    },
    delete() {
      cutter.delete();
      model.delete();
      chain.delete();
    },
  };
}
