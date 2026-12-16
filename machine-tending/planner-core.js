import { DEFAULT_LIMITS, HOME } from '../bin-picking/cell.js';
import { DOF, buildVegamChain, ik, linearIk } from '../bin-picking/kinematics.js';
import { createVampCollision } from '../bin-picking/vamp-collision.js';
import { UR5_TORQUE_LIMITS } from '../ext/robots/ur5.js';
import {
  BLANK, CELL_BOXES, CONTROLLER_TICK, CYCLE_RANGE, DEFAULT_SETTINGS, DOOR, DOOR_TIME,
  MASS_RANGE, POSES, SLOW_X, TCP_LIMITS, robotChain, setBlank,
} from './cell.js';

const DOWN = [0, 0, -1];
const BLEND = 0.045;
const GEOMETRY_STEP = 0.004;
const GRIP_DWELL = 0.144;
const MOVES = [
  { name: 'Load blank', route: ['pick', 'pickHigh', 'via', 'ready', 'approach', 'seatHigh', 'seat'], loaded: true },
  { name: 'Clear door', route: ['seat', 'seatHigh', 'approach', 'ready'] },
  { name: 'Pace to CNC', route: ['ready', 'parkNear', 'parkFar', 'via', 'ready'], shutter: true },
  { name: 'Enter CNC', route: ['ready', 'approach', 'seatHigh', 'seat'] },
  { name: 'Unload part', route: ['seat', 'seatHigh', 'approach', 'ready', 'via', 'dropHigh', 'drop'], loaded: true },
  { name: 'Return to infeed', route: ['drop', 'dropHigh', 'pickHigh', 'pick'] },
];
const STRAIGHTS = [['pick', 'pickHigh'], ['drop', 'dropHigh'], ['approach', 'seatHigh'], ['seatHigh', 'seat']];
const POINTS = { ...POSES, parkNear: [0.25, -0.13, 1.10], parkFar: [0.31, 0.17, 1.12] };

export function inSlowZone(x, y) {
  return x >= SLOW_X && y < 0.04;
}

function blankHits(x, y, z, { c, h }) {
  const dx = Math.max(0, Math.abs(x - c[0]) - h[0]);
  const dy = Math.max(0, Math.abs(y - c[1]) - h[1]);
  return Math.hypot(dx, dy) < BLANK.radius + 0.002 && z > c[2] - h[2] && z - BLANK.height < c[2] + h[2];
}

function solvePoses() {
  return Object.fromEntries(Object.entries(POINTS).map(([name, xyz]) => {
    const result = ik(xyz, DOWN, HOME);
    if (!result.ok || result.q[2] <= 0) throw new Error(`Unreachable pose ${name}`);
    const q = Array.from(result.q);
    q[5] = 0;
    return [name, q];
  }));
}

function waypoints(route, poses) {
  const path = [poses[route[0]]];
  for (let i = 1; i < route.length; ++i) {
    const from = route[i - 1], to = route[i];
    if (STRAIGHTS.some((pair) => pair.includes(from) && pair.includes(to))) {
      const line = linearIk(POINTS[from], POINTS[to], DOWN, poses[from]);
      if (!line) throw new Error(`No straight move from ${from} to ${to}`);
      for (const q of line.slice(1, -1)) path.push([...q.slice(0, 5), 0]);
    }
    path.push(poses[to]);
  }
  return path.flat();
}

function slowSpans(s, xyz) {
  const spans = [];
  let start = -1;
  for (let i = 0; i <= s.length; ++i) {
    const near = i < s.length && inSlowZone(xyz[i * 12], xyz[i * 12 + 1]);
    if (near && start < 0) start = Math.max(0, i - 2);
    if (!near && start >= 0) {
      const lo = s[start], hi = s[Math.min(i + 1, s.length - 1)];
      const last = spans.at(-1);
      if (last && lo - last[1] < 0.12) last[1] = hi;
      else spans.push([lo, hi]);
      start = -1;
    }
  }
  return spans;
}

function scaleFor(spans, start, end, slow, fast) {
  const s = [], v = [];
  for (const [lo, hi] of spans) {
    if (lo > start) { s.push(Math.max(start, lo - 0.06)); v.push(fast / slow); }
    s.push(lo, hi); v.push(1, 1);
    if (hi < end) { s.push(Math.min(end, hi + 0.06)); v.push(fast / slow); }
  }
  return s.length ? { s, v } : undefined;
}

export function createPlanner({ vegam, vamp }) {
  const chain = buildVegamChain(vegam);
  const model = vegam.RobotModel.fromChain(robotChain());
  let geometry;

  function buildGeometry() {
    const poses = solvePoses();
    const open = createVampCollision(vamp, CELL_BOXES);
    const closed = createVampCollision(vamp, [...CELL_BOXES, DOOR]);
    try {
      return MOVES.map((move) => {
        const flat = waypoints(move.route, poses);
        const path = vegam.Path.blendedWaypoints(flat, DOF, BLEND);
        try {
          const [start, end] = path.interval();
          const count = Math.ceil((end - start) / GEOMETRY_STEP);
          const s = Float64Array.from({ length: count + 1 }, (_, i) => start + (end - start) * i / count);
          const q = path.eval(s, 0);
          const zero = new Float64Array(q.length);
          const xyz = chain.toolStates(q, zero, zero, zero);
          const { valid } = move.shutter ? closed : open;
          for (let i = 0; i <= count; ++i) {
            const at = q.subarray(i * DOF, (i + 1) * DOF);
            if (!valid(at)) {
              const point = Array.from(xyz.subarray(i * 12, i * 12 + 3), x => x.toFixed(3));
              throw new Error(`${move.name}: VAMP rejected the arm near TCP (${point.join(', ')})`);
            }
            if (move.loaded) {
              const hit = CELL_BOXES.find(box => blankHits(xyz[i * 12], xyz[i * 12 + 1], xyz[i * 12 + 2], box));
              if (hit) throw new Error(`${move.name}: blank hits ${hit.id}`);
            }
          }
          return { ...move, flat, start, end, spans: slowSpans(s, xyz) };
        } finally {
          path.delete();
        }
      });
    } finally {
      open.env.delete();
      closed.env.delete();
    }
  }

  function samplePlan(plan, spans, minimumDuration) {
    const { t, q, qd, qdd, qddd } = plan.trajectory.sample(CONTROLLER_TICK);
    const tau = model.inverseDynamics(q, qd, qdd);
    const tool = chain.toolStates(q, qd, qdd, qddd);
    const tcp = new Float64Array(t.length * 3);
    const speed = new Float64Array(t.length), acceleration = new Float64Array(t.length);
    const torque = Float64Array.from(tau, (value, i) => Math.abs(value) / UR5_TORQUE_LIMITS[i % DOF]);
    const slow = new Uint8Array(t.length);
    for (let i = 0; i < t.length; ++i) {
      const j = i * 12;
      tcp.set(tool.subarray(j, j + 3), i * 3);
      slow[i] = inSlowZone(tool[j], tool[j + 1]);
      speed[i] = Math.hypot(tool[j + 3], tool[j + 4], tool[j + 5]);
      acceleration[i] = Math.hypot(tool[j + 6], tool[j + 7], tool[j + 8]);
    }
    return {
      t, q, tcp, slow, speed, acceleration, torque, duration: plan.duration, minimum: minimumDuration,
      windows: spans.map(([lo, hi]) => [plan.trajectory.timeAtPathPosition(lo), plan.trajectory.timeAtPathPosition(hi)]),
    };
  }

  function timeMove(move, duration, includeMinimum = false) {
    const path = vegam.Path.blendedWaypoints(move.flat, DOF, BLEND);
    const limits = new vegam.Constraints();
    let minimum, timed;
    try {
      const { slowSpeed, freeSpeed, slowAcceleration, freeAcceleration } = TCP_LIMITS;
      const { start, end, spans } = move;
      limits.jointVelocity(DEFAULT_LIMITS.velocity);
      limits.jointAcceleration(DEFAULT_LIMITS.acceleration);
      limits.jointJerk(DEFAULT_LIMITS.jerk);
      limits.jointTorque(model, UR5_TORQUE_LIMITS);
      limits.toolVelocityNorm(chain, spans.length ? slowSpeed : freeSpeed, scaleFor(spans, start, end, slowSpeed, freeSpeed));
      limits.toolAccelerationNorm(chain, spans.length ? slowAcceleration : freeAcceleration,
        scaleFor(spans, start, end, slowAcceleration, freeAcceleration));

      const options = { cycleTime: CONTROLLER_TICK };
      minimum = vegam.plan(path, limits, options);
      if (!minimum.ok) throw new Error(`${move.name}: ${minimum.status} ${minimum.message}`);
      if (duration > minimum.duration) {
        timed = vegam.plan(path, limits, { ...options, duration });
        if (!timed.ok) throw new Error(`${move.name}: ${timed.status} ${timed.message}`);
      }
      const primary = samplePlan(timed ?? minimum, spans, minimum.duration);
      if (!includeMinimum) return primary;
      const fastest = timed ? samplePlan(minimum, spans, minimum.duration) : primary;
      return { primary, fastest };
    } finally {
      for (const plan of [minimum, timed]) {
        plan?.trajectory?.delete();
        plan?.bestAttempt?.delete();
        plan?.path?.delete();
      }
      limits.delete();
      path.delete();
    }
  }

  function assembleCycle(rawMoves, mass, machineCycle, paced) {
    let start = 0;
    const moves = rawMoves.map((result, index) => {
      const move = geometry[index];
      const name = !paced && index === 2 ? 'Exterior move' : move.name;
      const end = start + result.duration;
      const phase = { ...result, name, loaded: !!move.loaded, start, end };
      if (!paced && index === 2) {
        const minWindow = machineCycle + 2 * DOOR_TIME;
        const wait = Math.max(0, minWindow - result.duration);
        phase.idleWait = wait;
        start = end + wait;
      } else {
        phase.idleWait = 0;
        start = end + ([0, 3, 4, 5].includes(index) ? GRIP_DWELL : 0);
      }
      return phase;
    });
    const sync = moves[2];
    const closeStart = sync.start;
    const machineStart = closeStart + DOOR_TIME;
    const machineEnd = machineStart + machineCycle;
    const windowEnd = Math.max(sync.end, machineEnd + DOOR_TIME);
    const openStart = windowEnd - DOOR_TIME;
    return {
      moves, mass, machineCycle, duration: start, paced,
      closeStart, machineStart, machineEnd, openStart, openEnd: windowEnd,
      delay: Math.max(0, openStart - machineEnd),
      idleWait: sync.idleWait ?? 0,
    };
  }

  function planCycle(settings = {}) {
    const { mass, machineCycle } = { ...DEFAULT_SETTINGS, ...settings };
    if (!Number.isFinite(mass) || mass < MASS_RANGE[0] || mass > MASS_RANGE[1] ||
        !Number.isFinite(machineCycle) || machineCycle < CYCLE_RANGE[0] || machineCycle > CYCLE_RANGE[1]) {
      throw new Error('Mass or CNC cycle time is outside the demo range');
    }
    geometry ??= buildGeometry();
    const raw = geometry.map((move) => {
      setBlank(model, move.loaded ? mass : 0);
      return timeMove(move, move.shutter ? machineCycle + 2 * DOOR_TIME : 0);
    });
    return assembleCycle(raw, mass, machineCycle, true);
  }

  function planModes(settings = {}) {
    const { mass, machineCycle } = { ...DEFAULT_SETTINGS, ...settings };
    if (!Number.isFinite(mass) || mass < MASS_RANGE[0] || mass > MASS_RANGE[1] ||
        !Number.isFinite(machineCycle) || machineCycle < CYCLE_RANGE[0] || machineCycle > CYCLE_RANGE[1]) {
      throw new Error('Mass or CNC cycle time is outside the demo range');
    }
    geometry ??= buildGeometry();
    const pacedRaw = [], rushRaw = [];
    for (const move of geometry) {
      setBlank(model, move.loaded ? mass : 0);
      if (move.shutter) {
        const { primary, fastest } = timeMove(move, machineCycle + 2 * DOOR_TIME, true);
        pacedRaw.push(primary);
        rushRaw.push(fastest);
      } else {
        const res = timeMove(move, 0);
        pacedRaw.push(res);
        rushRaw.push(res);
      }
    }
    return {
      paced: assembleCycle(pacedRaw, mass, machineCycle, true),
      rush: assembleCycle(rushRaw, mass, machineCycle, false),
    };
  }
  return { planCycle, planModes, geometry: () => (geometry ??= buildGeometry()) };
}
