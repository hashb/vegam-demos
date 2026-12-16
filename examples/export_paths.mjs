// Writes the joint paths of the browser demos to examples/data/*.json for the
// C++ and Python examples. Run from the repository root:
//
//   node examples/export_paths.mjs
//
// Each file holds what a demo builds before it calls vegam: the joint
// waypoints (from the demo's own IK and collision checks), their path
// positions, which parts of the path are which (seams, strokes, linear
// moves...), and the robot as a chain in the format of
// vegam.RobotModel.fromChain. The limits and settings are in the examples.
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

import createVegam from '../wasm/vegam/vegam.js';
import createVamp from '../wasm/vamp/ur5_wasm.js';

const OUT = join(dirname(fileURLToPath(import.meta.url)), 'data');
const vegam = await createVegam();
const vamp = await createVamp();

// Record the joints added to each SerialChain, so a chain built by a demo can
// be written out in the RobotModel.fromChain format.
for (const [method, type] of [['addRevolute', 'revolute'], ['addPrismatic', 'prismatic'], ['addFixed', 'fixed']]) {
  const original = vegam.SerialChain.prototype[method];
  vegam.SerialChain.prototype[method] = function (xyz, rpy, axis) {
    (this.joints ??= []).push(type === 'fixed' ? { type, xyz, rpy } : { type, xyz, rpy, axis });
    return original.call(this, xyz, rpy, axis);
  };
}
const chainOf = (serialChain) => serialChain.joints.map((j) => ({ ...j }));

// ---------------------------------------------------------------------------
// JSON with one waypoint per line, numbers rounded to 10 significant digits.

const round = (x) => (Number.isInteger(x) ? x : Number(x.toPrecision(10)));
const isFlat = (v) => Array.isArray(v) && v.every((x) => typeof x !== 'object' || x === null);
function format(value, indent = '') {
  if (typeof value === 'number') return JSON.stringify(round(value));
  if (ArrayBuffer.isView(value)) value = Array.from(value);
  if (Array.isArray(value)) {
    if (isFlat(value)) return `[${value.map((x) => format(x)).join(', ')}]`;
    const inner = indent + '  ';
    return `[\n${value.map((x) => inner + format(x, inner)).join(',\n')}\n${indent}]`;
  }
  if (value && typeof value === 'object') {
    const inner = indent + '  ';
    const entries = Object.entries(value).filter(([, v]) => v !== undefined);
    if (entries.every(([, v]) => typeof v !== 'object' || isFlat(v)) && entries.length <= 6) {
      const line = `{ ${entries.map(([k, v]) => `${JSON.stringify(k)}: ${format(v)}`).join(', ')} }`;
      if (line.length < 110) return line;
    }
    return `{\n${entries.map(([k, v]) => `${inner}${JSON.stringify(k)}: ${format(v, inner)}`).join(',\n')}\n${indent}}`;
  }
  return JSON.stringify(value);
}

mkdirSync(OUT, { recursive: true });
function write(name, data) {
  const file = join(OUT, `${name}.json`);
  writeFileSync(file, format(data) + '\n');
  const n = (data.waypoints ?? data.waypoints_a)?.length ?? Object.values(data.moves ?? {}).reduce((k, m) => k + m.waypoints.length, 0);
  console.log(`${file}: ${n} waypoints`);
}

const pathPositions = (flat, dof, tolerance) => {
  const path = vegam.Path.blendedWaypoints(flat, dof, tolerance);
  try { return Array.from(path.waypointPositions()); } finally { path.delete(); }
};
const rows = (flat, dof) => Array.from({ length: flat.length / dof }, (_, i) => Array.from(flat.slice(i * dof, (i + 1) * dof)));

// ---------------------------------------------------------------------------
// Adhesive dispensing: the windshield bead with the KUKA KR 210.
{
  const { pattern } = await import('../adhesive-dispensing/planner.js');
  const { buildChain, inverse } = await import('../adhesive-dispensing/kuka.js');
  const points = pattern('glass', 'perimeter');
  const positions = [0];
  for (let i = 1; i < points.length; ++i)
    positions.push(positions[i - 1] + Math.hypot(...points[i].xyz.map((x, j) => x - points[i - 1].xyz[j])));
  const chain = buildChain(vegam);
  write('adhesive_dispensing', {
    description: 'Windshield bead (perimeter pattern). Waypoints follow the bead; positions are its arc length [m].',
    robot: chainOf(chain),
    nozzle_gap: points[0].gap,
    positions,
    waypoints: points.map((p) => Array.from(inverse(p))),
  });
  chain.delete();
}

// ---------------------------------------------------------------------------
// Bin picking: one cycle as in tests/planner-smoke.mjs.
{
  const { createPlanner } = await import('../bin-picking/planner-core.js');
  const { buildVegamChain } = await import('../bin-picking/kinematics.js');
  const { DEFAULT_LIMITS, TOTES, HOME } = await import('../bin-picking/cell.js');
  const planner = createPlanner({ vegam, vamp, limits: DEFAULT_LIMITS });
  const src = TOTES.source, dst = TOTES.target;
  const qStart = planner.solveIk([src.center[0] + 0.05, src.center[1] - 0.04, src.top + 0.08], [0, 0, -1], HOME,
    { requireValid: false });
  const geom = planner.buildCycle({
    qStart,
    carry: { height: 0.1 },
    drop: [dst.center[0], dst.center[1], dst.top + 0.35],
    next: { point: [src.center[0] - 0.1, src.center[1] + 0.06, src.top + 0.05], normal: [0.2, 0, 0.98] },
  }, {});
  const chain = buildVegamChain(vegam);
  write('bin_picking', {
    description: 'One pick-and-place cycle: depart, transfer, release on the fly, return, approach. ' +
      'segments[i] describes the move from waypoint i to i + 1.',
    robot: chainOf(chain),
    release: geom.release,
    segments: geom.labels.map((l) => ({ carry: l.carry, linear: l.linear })),
    waypoints: geom.waypoints.map((q) => Array.from(q)),
  });
  chain.delete();
}

// ---------------------------------------------------------------------------
// Palletizing: the carry and return moves to the first case on the pallet.
{
  const { createPlanner, DEFAULT_SETTINGS } = await import('../palletizing/planner-core.js');
  const { placements, robotChain, GRIPPER } = await import('../palletizing/cell.js');
  const planner = createPlanner({ vegam });
  const s = DEFAULT_SETTINGS;
  const placement = placements(s.pattern, s.layers)[0];
  const geom = planner.geometry(placement, s);
  const move = (m) => ({
    segments: m.labels.map((l) => ({ linear: l.linear })),
    waypoints: m.waypoints.map((q) => Array.from(q)),
  });
  write('palletizing', {
    description: 'Carry a case to its place on the empty pallet, then return empty. ' +
      'The robot chain ends at the cup faces and includes the gripper. segments[i]: waypoint i to i + 1.',
    robot: robotChain(),
    cups: GRIPPER.cups,
    case_size: [0.24, 0.16, 0.14],
    moves: { carry: move(geom.carry), return: move(geom.ret) },
  });
}

// ---------------------------------------------------------------------------
// Arc welding: the first seam of the demo's program, from the ready pose.
{
  const { createPlanner, seamFrame } = await import('../arc-welding/planner-core.js');
  const { robotChain } = await import('../arc-welding/robot.js');
  const { SEAMS } = await import('../arc-welding/cell.js');
  const planner = createPlanner({ vegam });
  const prog = planner.buildProgram({});
  const seamZones = prog.zones.filter((z) => z.seam === 0);
  const end = seamZones.at(-1).s1;
  const n = prog.S.findIndex((s) => s >= end - 1e-12) + 1;
  write('arc_welding', {
    description: 'The first fillet seam: air move from the ready pose, lead-in, weave along the seam, lead-out. ' +
      'positions are the demo\'s path positions (metres of torch travel, plus 0.1 m per rad of joint motion ' +
      'in the air). robot ends at the TCP; torch_frame adds fixed rotations so that x runs along the seam.',
    robot: robotChain(),
    torch_frame: robotChain(seamFrame(SEAMS[0]).frameRpy),
    zones: seamZones.map((z) => ({ kind: z.kind, s0: z.s0, s1: z.s1 })),
    positions: prog.S.slice(0, n),
    waypoints: prog.Q.slice(0, n),
  });
}

// ---------------------------------------------------------------------------
// Fly-by inspection: the camera tour over the circuit board.
{
  const { createPlanner } = await import('../inspection/planner-core.js');
  const { robotChain } = await import('../inspection/robot.js');
  const { INTRINSICS } = await import('../inspection/cell.js');
  const planner = createPlanner({ vegam });
  const tour = planner.buildTour();
  write('inspection', {
    description: 'Camera tour over a circuit board with eleven captures. robot ends at the camera frame ' +
      '(z along the optical axis, x right, y down). Each capture has its path position s, its standoff [m] and ' +
      'the board points in the image (world frame) whose blur is limited.',
    robot: robotChain(),
    intrinsics: INTRINSICS,
    captures: tour.captures.map((c) => ({ s: c.s, standoff: c.standoff, points: c.points })),
    positions: tour.S,
    waypoints: tour.Q,
  });
}

// ---------------------------------------------------------------------------
// Machine tending: the six moves of a CNC load and unload cycle.
{
  const { createPlanner } = await import('../machine-tending/planner-core.js');
  const { robotChain } = await import('../machine-tending/cell.js');
  const planner = createPlanner({ vegam, vamp });
  const moves = planner.geometry();
  write('machine_tending', {
    description: 'Six moves of a CNC tending cycle. robot ends at the gripper TCP and includes the gripper. ' +
      'loaded: the gripper holds a blank. slow_spans: path position ranges inside the machine doorway. ' +
      'paced: the move runs while the CNC machines (the shutter is closed).',
    robot: robotChain(),
    blend: 0.045,
    moves: moves.map((m) => ({
      name: m.name, loaded: !!m.loaded, paced: !!m.shutter, slow_spans: m.spans, waypoints: rows(m.flat, 6),
    })),
  });
}

// ---------------------------------------------------------------------------
// Lab transport: pipette transfer and tube rack.
{
  const { waypoints } = await import('../lab-transport/pipette-planner.js');
  const { buildVegamChain, TCP_OFFSET } = await import('../bin-picking/kinematics.js');
  const { TIP_OFFSET } = await import('../lab-transport/pipette-cell.js');
  const tip = buildVegamChain(vegam);
  tip.addFixed([0, 0, TIP_OFFSET - TCP_OFFSET], [0, 0, 0]);
  write('lab_pipette', {
    description: 'Carry a filled pipette from one beaker to another. robot ends at the glass nozzle tip.',
    robot: chainOf(tip),
    waypoints: waypoints(),
  });
  tip.delete();

  const { geometry, TRAY_CHAIN } = await import('../lab-transport/planner-core.js');
  const tray = buildVegamChain(vegam);
  const paths = geometry();
  write('lab_tube_rack', {
    description: 'Carry a rack of open tubes to an analyzer (carry), then return empty (return). ' +
      'tray ends at the tray centre with z up through the tray; robot ends at the TCP.',
    robot: chainOf(tray),
    tray: TRAY_CHAIN,
    moves: { carry: { waypoints: paths.carry }, return: { waypoints: paths.empty } },
  });
  tray.delete();
}

// ---------------------------------------------------------------------------
// Robot milling: six passes across a panel.
{
  const { rasterWaypoints } = await import('../robot-milling/planner-core.js');
  const { SPINDLE_CHAIN } = await import('../robot-milling/cell.js');
  const { flat, spans } = rasterWaypoints();
  write('robot_milling', {
    description: 'Six milling passes. robot ends at the cutter with x along the feed. Each pass lists the ' +
      'waypoint indices [ramp start, cut start, cut end, ramp end] of the cutter entering and leaving the stock.',
    robot: SPINDLE_CHAIN,
    blend: 0.047,
    passes: spans,
    waypoints: rows(flat, 6),
  });
}

// ---------------------------------------------------------------------------
// Spray painting: the raster over the car door.
{
  const { raster } = await import('../spray-painting/planner-core.js');
  const { DEFAULT_SETTINGS } = await import('../spray-painting/cell.js');
  const { UR5_CHAIN, TCP_OFFSET } = await import('../bin-picking/kinematics.js');
  const { UR5_CHAIN: DYNAMIC_CHAIN } = await import('../ext/robots/ur5.js');
  const program = raster(vegam, DEFAULT_SETTINGS.spacing / 1000, DEFAULT_SETTINGS.tolerance / 1000);
  write('spray_painting', {
    description: `Spray raster over a car door (pass spacing ${DEFAULT_SETTINGS.spacing} mm). robot ends at the ` +
      'spray nozzle with z towards the door and x along the passes. positions are metres of nozzle travel. ' +
      'Each pass lists the first and last waypoint index across the door.',
    robot: [{ type: 'fixed', xyz: UR5_CHAIN[0].xyz, rpy: UR5_CHAIN[0].rpy }, ...DYNAMIC_CHAIN, { type: 'fixed', xyz: [0, 0, TCP_OFFSET], rpy: [0, 0, 0] }],
    passes: program.passes.map((p) => [p.first, p.last]),
    positions: program.S,
    waypoints: program.Q,
  });
}

// ---------------------------------------------------------------------------
// Motion-control filming: the camera move past the splash.
{
  const { shotPath } = await import('../motion-control-filming/planner-core.js');
  const { robotChain } = await import('../inspection/robot.js');
  const { MILK, SENSOR, FOCAL_LENGTH } = await import('../motion-control-filming/cell.js');
  const { path, samples } = shotPath(vegam);
  const waypoints = rows(path.eval(Float64Array.from(samples), 0), 6);
  path.delete();
  write('motion_control_filming', {
    description: 'A camera move around a cup of milk. robot ends at the camera frame (z along the optical ' +
      'axis). The strawberry splashes at path position hero. points: world points to keep sharp.',
    robot: robotChain(),
    intrinsics: { fx: FOCAL_LENGTH, fy: FOCAL_LENGTH, cx: SENSOR.width / 2, cy: SENSOR.height / 2 },
    hero: 0.66,
    points: [MILK, ...[-0.06, 0.06].flatMap((dx) => [-0.05, 0.05].map((dy) => [MILK[0] + dx, MILK[1] + dy, MILK[2] + 0.08]))],
    positions: samples,
    waypoints,
  });
}

// ---------------------------------------------------------------------------
// Robot drawing: the origami cat preset.
{
  const { buildJointWaypoints } = await import('../robot-drawing/planner-core.js');
  const { PRESETS, normalizeStrokes } = await import('../robot-drawing/strokes.js');
  const { buildVegamChain } = await import('../bin-picking/kinematics.js');
  const strokes = normalizeStrokes(PRESETS.cat.build(), { eps: 0.02, maxStrokes: 65, minLen: 0.025 });
  const { flat, strokeSpans, rrSegments } = buildJointWaypoints(strokes);
  const chain = buildVegamChain(vegam);
  write('robot_drawing', {
    description: 'The origami cat drawing. Each stroke lists the waypoint indices where the pen touches ' +
      'the paper and where it lifts; the waypoints between strokes lift the pen and move it over the paper. ' +
      'rest_to_rest: the same drawing as a stop-and-go program, one move per entry (lift, travel, lower, ' +
      'or a stroke with the pen down).',
    robot: chainOf(chain),
    strokes: strokeSpans.map((s) => [s.downIdx, s.upIdx]),
    waypoints: rows(flat, 6),
    rest_to_rest: rrSegments.map((m) => ({ pen_down: m.penDown, waypoints: m.waypoints.map((q) => Array.from(q)) })),
  });
  chain.delete();
}

// ---------------------------------------------------------------------------
// Hole drilling: 24 holes in a curved fuselage skin.
{
  const { buildHoleWaypoints } = await import('../hole-drilling/planner-core.js');
  const { DRILL_CHAIN, generateHoles } = await import('../hole-drilling/cell.js');
  const { flat, holeSpans } = buildHoleWaypoints(generateHoles('24'));
  write('hole_drilling', {
    description: 'Drill 24 holes. robot ends at the drill tip with z into the panel. Each hole lists the ' +
      'waypoint indices [hover, entry, bottom, retract]: the plunge runs from entry to bottom.',
    robot: DRILL_CHAIN,
    holes: holeSpans.map((h) => [h.hoverInIdx, h.entryIdx, h.bottomIdx, h.retractIdx]),
    waypoints: rows(flat, 6),
  });
}

// ---------------------------------------------------------------------------
// Two-robot sync: two UR5s carrying one panel.
{
  const { buildGeometry } = await import('../two-robot-sync/planner-core.js');
  const { ARM_A_BASE, ARM_B_BASE, PANEL } = await import('../two-robot-sync/cell.js');
  const { buildVegamChain } = await import('../bin-picking/kinematics.js');
  const g = buildGeometry();
  const chain = buildVegamChain(vegam);
  const arm = (base) => [{ type: 'fixed', xyz: base, rpy: [0, 0, 0] }, ...chainOf(chain)];
  write('two_robot_sync', {
    description: 'Two UR5s carry a rigid panel through six poses. waypoints_a and waypoints_b are the joint ' +
      'paths of the two arms, waypoint for waypoint; sync lists the waypoint index of each panel pose.',
    robot_a: arm(ARM_A_BASE),
    robot_b: arm(ARM_B_BASE),
    grip_span: PANEL.gripSpan,
    sync: g.syncIndices,
    waypoints_a: rows(g.flatA, 6),
    waypoints_b: rows(g.flatB, 6),
  });
  chain.delete();
}
