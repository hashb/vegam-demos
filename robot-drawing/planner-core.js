import { DEFAULT_LIMITS, HOME } from '../bin-picking/cell.js';
import { DOF, buildVegamChain, ik } from '../bin-picking/kinematics.js';
import {
  AIR_SPEED, BOARD, DEFAULT_SETTINGS, PEN_APPROACH, RANGES, TOOL_ACCEL,
  boardToWorld, worldToBoard,
} from './cell.js';
import { PRESETS, normalizeStrokes } from './strokes.js';

export const SAMPLE_DT = 0.008;
// Unloaded pen-carrying UR5 joint limits (slightly crisper jerk than a heavy payload).
const PEN_JOINT_LIMITS = {
  velocity: DEFAULT_LIMITS.velocity,
  acceleration: [10, 10, 12, 18, 18, 18],
  jerk: [120, 120, 150, 220, 220, 220],
};

function validate(settings) {
  for (const key of ['drawSpeed', 'toolJerk', 'blend']) {
    const [lo, hi] = RANGES[key];
    const v = settings[key];
    if (!Number.isFinite(v) || v < lo || v > hi)
      throw new Error(`${key} (${v}) is outside [${lo}, ${hi}]`);
  }
}

function solvePoint(point, seed) {
  const res = ik(point, PEN_APPROACH, seed);
  if (!res.ok || res.q[2] <= 0)
    throw new Error(`Unreachable drawing point (${point.map((x) => x.toFixed(3)).join(', ')})`);
  return Array.from(res.q);
}

// Subdivide only very long segments (> ~45 mm on paper) so IK stays planar without
// introducing redundant micro-corners along smooth strokes.
function subdivideLongSegments(pts) {
  const out = [pts[0]];
  for (let i = 1; i < pts.length; ++i) {
    const a = pts[i - 1], b = pts[i];
    const d = Math.hypot(b[0] - a[0], b[1] - a[1]);
    const n = Math.max(1, Math.ceil(d / 0.28));
    for (let k = 1; k <= n; ++k) {
      const f = k / n;
      out.push([a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])]);
    }
  }
  return out;
}

export function buildJointWaypoints(strokes) {
  if (!strokes.length) throw new Error('Drawing has no strokes');
  const waypoints = [];
  const strokeSpans = [];
  const rrSegments = []; // separate rest-to-rest moves (lift, travel, lower, stroke)

  let seed = solvePoint(boardToWorld(0, 0, BOARD.lift), HOME);

  for (let si = 0; si < strokes.length; ++si) {
    const st = subdivideLongSegments(strokes[si]);
    const pFirst = boardToWorld(st[0][0], st[0][1], 0);
    const pHover = boardToWorld(st[0][0], st[0][1], BOARD.lift);

    if (si === 0) {
      const qHover = solvePoint(pHover, seed);
      const qFirst = solvePoint(pFirst, qHover);
      waypoints.push(qHover);
      seed = qHover;
      rrSegments.push({ penDown: false, waypoints: [qHover, qFirst] });
    } else {
      const prevSt = strokes[si - 1];
      const prevEnd = prevSt.at(-1);
      const qPrevEnd = waypoints.at(-1);
      const qPrevLift = solvePoint(boardToWorld(prevEnd[0], prevEnd[1], BOARD.lift), qPrevEnd);
      const qNextHover = solvePoint(pHover, qPrevLift);
      const qNextStart = solvePoint(pFirst, qNextHover);

      // Blended path uses a smooth mid-air arch for short hops, or two raised
      // waypoints for longer travels across the board.
      const hopDist = Math.hypot(st[0][0] - prevEnd[0], st[0][1] - prevEnd[1]);
      if (hopDist < 0.28) {
        const midU = 0.5 * (prevEnd[0] + st[0][0]);
        const midV = 0.5 * (prevEnd[1] + st[0][1]);
        const qApex = solvePoint(boardToWorld(midU, midV, BOARD.lift), qPrevEnd);
        waypoints.push(qApex);
        seed = qApex;
      } else {
        waypoints.push(qPrevLift, qNextHover);
        seed = qNextHover;
      }

      // Traditional stop-and-go robot program: stop to lift, travel, stop to lower.
      rrSegments.push({ penDown: false, waypoints: [qPrevEnd, qPrevLift] });
      rrSegments.push({ penDown: false, waypoints: [qPrevLift, qNextHover] });
      rrSegments.push({ penDown: false, waypoints: [qNextHover, qNextStart] });
    }

    const downIdx = waypoints.length;
    const strokeQs = [];
    for (const [u, v] of st) {
      const q = solvePoint(boardToWorld(u, v, 0), seed);
      waypoints.push(q);
      strokeQs.push(q);
      seed = q;
    }
    const upIdx = waypoints.length - 1;
    strokeSpans.push({ downIdx, upIdx });
    rrSegments.push({ penDown: true, waypoints: strokeQs });

    if (si === strokes.length - 1) {
      const last = st.at(-1);
      const qEndLift = solvePoint(boardToWorld(last[0], last[1], BOARD.lift), seed);
      waypoints.push(qEndLift);
      rrSegments.push({ penDown: false, waypoints: [strokeQs.at(-1), qEndLift] });
    }
  }

  return { flat: waypoints.flat(), count: waypoints.length, strokeSpans, rrSegments };
}

function makeSpeedScale(knots, strokeSpans, start, end, drawSpeed, airSpeed) {
  const ratio = Math.max(1.0, airSpeed / drawSpeed);
  const s = [], v = [];
  const push = (sk, vk) => {
    if (s.length && sk < s.at(-1)) sk = s.at(-1);
    if (s.length && Math.abs(sk - s.at(-1)) < 1e-7) {
      v[v.length - 1] = Math.min(v[v.length - 1], vk);
      return;
    }
    s.push(sk);
    v.push(vk);
  };
  push(start, ratio);
  for (const { downIdx, upIdx } of strokeSpans) {
    const sBefore = knots[downIdx - 1];
    const sDown = knots[downIdx];
    const sUp = knots[upIdx];
    const sAfter = knots[upIdx + 1];
    push(sBefore + 0.55 * (sDown - sBefore), ratio);
    push(sDown, 1.0);
    push(sUp, 1.0);
    push(sUp + 0.45 * (sAfter - sUp), ratio);
  }
  push(end, ratio);
  return { s, v };
}

function summarize(t, q, xyz, uv, penDown, speed, jerk, windows, drawSpeed, solveMs) {
  let drawnLen = 0, uniformLen = 0, peakPenJerk = 0, speedSum = 0;
  for (let i = 1; i < t.length; ++i) {
    if (!penDown[i]) continue;
    const j0 = (i - 1) * 3, j1 = i * 3;
    const ds = Math.hypot(xyz[j1] - xyz[j0], xyz[j1 + 1] - xyz[j0 + 1], xyz[j1 + 2] - xyz[j0 + 2]);
    if (penDown[i - 1]) {
      drawnLen += ds;
      speedSum += speed[i] * ds;
      if (Math.abs(speed[i] - drawSpeed) <= 0.15 * drawSpeed) uniformLen += ds;
    }
    if (jerk[i] > peakPenJerk) peakPenJerk = jerk[i];
  }
  return {
    t, q, xyz, uv, penDown, speed, jerk, windows,
    duration: t.length ? t.at(-1) : 0,
    solveMs,
    uniformity: drawnLen > 1e-6 ? uniformLen / drawnLen : 1,
    meanDrawSpeed: drawnLen > 1e-6 ? speedSum / drawnLen : 0,
    peakPenJerk,
  };
}

function extractSamples(t, q, qd, qdd, qddd, chain, penDownMask, windows, drawSpeed, solveMs) {
  const n = t.length;
  const tool = chain.toolStates(q, qd, qdd, qddd);
  const xyz = new Float64Array(n * 3);
  const uv = new Float64Array(n * 2);
  const speed = new Float64Array(n);
  const jerk = new Float64Array(n);
  for (let i = 0; i < n; ++i) {
    const k = i * 12;
    const px = tool[k], py = tool[k + 1], pz = tool[k + 2];
    xyz[i * 3] = px; xyz[i * 3 + 1] = py; xyz[i * 3 + 2] = pz;
    const b = worldToBoard([px, py, pz]);
    uv[i * 2] = b.u; uv[i * 2 + 1] = b.v;
    speed[i] = Math.hypot(tool[k + 3], tool[k + 4], tool[k + 5]);
    jerk[i] = Math.hypot(tool[k + 9], tool[k + 10], tool[k + 11]);
  }
  return summarize(t, q, xyz, uv, penDownMask, speed, jerk, windows, drawSpeed, solveMs);
}

export function createDrawingPlanner(vegam) {
  const chain = buildVegamChain(vegam);

  function solveSingle(path, knots, strokeSpans, settings, useToolLimits) {
    const drawSpeed = settings.drawSpeed / 1000;
    const [start, end] = path.interval();
    const limits = new vegam.Constraints();
    let result;
    try {
      limits.jointVelocity(PEN_JOINT_LIMITS.velocity);
      limits.jointAcceleration(PEN_JOINT_LIMITS.acceleration);
      limits.jointJerk(PEN_JOINT_LIMITS.jerk);
      if (useToolLimits) {
        const scale = makeSpeedScale(knots, strokeSpans, start, end, drawSpeed, AIR_SPEED);
        limits.toolVelocityNorm(chain, drawSpeed, scale);
        limits.toolAccelerationNorm(chain, TOOL_ACCEL);
        limits.toolJerkNorm(chain, settings.toolJerk);
      }
      const t0 = performance.now();
      result = vegam.plan(path, limits, { cycleTime: SAMPLE_DT });
      const solveMs = performance.now() - t0;
      if (!result.ok) throw new Error(`${result.status}: ${result.message}`);
      const { t, s, q, qd, qdd, qddd } = result.trajectory.sample(SAMPLE_DT);
      const windows = strokeSpans.map(({ downIdx, upIdx }) => [
        result.trajectory.timeAtPathPosition(knots[downIdx]),
        result.trajectory.timeAtPathPosition(knots[upIdx]),
      ]);
      const penDown = new Uint8Array(t.length);
      let wIdx = 0;
      for (let i = 0; i < t.length; ++i) {
        const sv = s[i];
        while (wIdx < strokeSpans.length && sv > knots[strokeSpans[wIdx].upIdx]) ++wIdx;
        if (wIdx < strokeSpans.length && sv >= knots[strokeSpans[wIdx].downIdx]) penDown[i] = 1;
      }
      return extractSamples(t, q, qd, qdd, qddd, chain, penDown, windows, drawSpeed, solveMs);
    } finally {
      result?.trajectory?.delete();
      result?.bestAttempt?.delete();
      result?.path?.delete();
      limits.delete();
    }
  }

  function solveRestToRest(rrSegments, settings) {
    const drawSpeed = settings.drawSpeed / 1000;
    const tList = [], qList = [], qdList = [], qddList = [], qdddList = [], penList = [];
    const windows = [];
    let offset = 0;
    let totalSolveMs = 0;

    for (const seg of rrSegments) {
      const flat = seg.waypoints.flat();
      const path = vegam.Path.blendedWaypoints(flat, DOF, Math.min(settings.blend, 0.025));
      const limits = new vegam.Constraints();
      let result;
      try {
        limits.jointVelocity(PEN_JOINT_LIMITS.velocity);
        limits.jointAcceleration(PEN_JOINT_LIMITS.acceleration);
        limits.jointJerk(PEN_JOINT_LIMITS.jerk);
        limits.toolVelocityNorm(chain, seg.penDown ? drawSpeed : AIR_SPEED);
        limits.toolAccelerationNorm(chain, TOOL_ACCEL);
        limits.toolJerkNorm(chain, settings.toolJerk);
        const t0 = performance.now();
        result = vegam.plan(path, limits, { cycleTime: SAMPLE_DT });
        totalSolveMs += performance.now() - t0;
        if (!result.ok) throw new Error(`Rest-to-rest: ${result.status} ${result.message}`);
        const { t, q, qd, qdd, qddd } = result.trajectory.sample(SAMPLE_DT);
        if (seg.penDown) windows.push([offset, offset + result.duration]);
        const startIdx = tList.length ? 1 : 0;
        for (let i = startIdx; i < t.length; ++i) {
          tList.push(offset + t[i]);
          penList.push(seg.penDown ? 1 : 0);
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

    return extractSamples(
      Float64Array.from(tList),
      Float64Array.from(qList),
      Float64Array.from(qdList),
      Float64Array.from(qddList),
      Float64Array.from(qdddList),
      chain,
      Uint8Array.from(penList),
      windows,
      drawSpeed,
      totalSolveMs,
    );
  }

  return {
    plan(input = {}) {
      const settings = { ...DEFAULT_SETTINGS, ...input };
      validate(settings);
      const rawStrokes = input.strokes && input.strokes.length
        ? input.strokes
        : (PRESETS[settings.preset] || PRESETS.portrait).build();
      const strokes = normalizeStrokes(rawStrokes, { eps: 0.02, maxStrokes: 65, minLen: 0.025 });
      const { flat, count, strokeSpans, rrSegments } = buildJointWaypoints(strokes);
      const path = vegam.Path.blendedWaypoints(flat, DOF, settings.blend);
      try {
        const knots = path.waypointPositions();
        const blended = solveSingle(path, knots, strokeSpans, settings, true);
        const restToRest = solveRestToRest(rrSegments, settings);
        const jointsOnly = solveSingle(path, knots, strokeSpans, settings, false);
        return {
          settings: { ...settings, strokes: undefined },
          strokeCount: strokes.length,
          waypointCount: count,
          strokes,
          blended,
          restToRest,
          jointsOnly,
        };
      } finally {
        path.delete();
      }
    },
    delete() { chain.delete(); },
  };
}
