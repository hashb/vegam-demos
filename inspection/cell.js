// Layout of the inspection cell, shared by the renderer and the planner.
// World frame: z up, metres. The UR5 stands on its pedestal at the origin
// (robot.js), with an inspection table in front of it (+x) and a circuit
// board held in a fixture on the table.

export const TABLE = { center: [0.45, 0], size: [0.5, 0.6], top: 0.74, thickness: 0.03 };

// The board: centre, size (x, y) and thickness, on rails RAIL above the table.
const RAIL = 0.035;
export const BOARD = {
  center: [0.42, 0, TABLE.top + RAIL],
  size: [0.3, 0.2],
  thickness: 0.0016,
};
export const BOARD_TOP = BOARD.center[2] + BOARD.thickness;

// Board coordinates (metres from the board centre, x along the long side,
// toward the far end of the table) to world coordinates on the top face.
export const onBoard = (x, y, z = 0) => [BOARD.center[0] + x, BOARD.center[1] + y, BOARD_TOP + z];

// Parts on the board: boxes and cylinders in board coordinates with their
// height above the board. The renderer draws them; the captures look at them.
export const PARTS = [
  { name: 'U1', kind: 'bga', at: [-0.01, 0.0], size: [0.042, 0.042], h: 0.0035 },
  { name: 'U2', kind: 'qfp', at: [0.06, 0.055], size: [0.024, 0.024], h: 0.0016 },
  { name: 'U3', kind: 'soic', at: [0.06, -0.02], size: [0.006, 0.0105], h: 0.0017 },
  { name: 'U4', kind: 'soic', at: [0.075, -0.02], size: [0.006, 0.0105], h: 0.0017 },
  { name: 'J1', kind: 'header', at: [0.135, 0.0], size: [0.0052, 0.1], h: 0.0085 },
  { name: 'J2', kind: 'rj45', at: [0.11, -0.082], size: [0.016, 0.021], h: 0.0135 },
  { name: 'J3', kind: 'usb', at: [0.06, -0.088], size: [0.0145, 0.014], h: 0.007 },
  { name: 'J4', kind: 'terminal', at: [-0.03, -0.085], size: [0.04, 0.0075], h: 0.011 },
  { name: 'C1', kind: 'cap', at: [-0.1, 0.075], r: 0.004, h: 0.011 },
  { name: 'C2', kind: 'cap', at: [-0.085, 0.075], r: 0.004, h: 0.011 },
  { name: 'C3', kind: 'cap', at: [0.025, -0.05], r: 0.003, h: 0.0075 },
  { name: 'L1', kind: 'inductor', at: [-0.105, -0.06], size: [0.012, 0.012], h: 0.006 },
  { name: 'Y1', kind: 'crystal', at: [-0.02, 0.07], size: [0.011, 0.0045], h: 0.0035 },
];

// Camera: a 5 MP machine-vision sensor (2448 x 2048 px of 3.45 um) behind a
// 16 mm lens, so f = 16 / 0.00345 = 4638 px. The pinhole intrinsics of the
// extension's vegam.Camera.
export const SENSOR = { width: 2448, height: 2048, pixel: 3.45e-6 };
export const INTRINSICS = { fx: 4638, fy: 4638, cx: SENSOR.width / 2, cy: SENSOR.height / 2 };

// Capture poses in inspection order. Each looks at `at` (board coordinates)
// from `standoff` metres away, tilted `tilt` from straight down, from the
// direction `azimuth` (the camera looks toward +azimuth: 0 looks along +x).
// Or from the point `from` (board coordinates and height above the board):
// the three views of the header J1 are taken from almost the same place, the
// camera panning along the header between them. The image's down direction
// is the world's -x (toward the robot) as seen by the camera, so the image
// turns little between captures.
const DEG = Math.PI / 180;
export const CAPTURES = [
  { name: 'Capacitors C1, C2', at: [-0.092, 0.075], tilt: 35 * DEG, azimuth: -90 * DEG, standoff: 0.22 },
  { name: 'Crystal Y1', at: [-0.02, 0.07], tilt: 30 * DEG, azimuth: -90 * DEG, standoff: 0.22 },
  { name: 'QFP U2', at: [0.06, 0.055], tilt: 25 * DEG, azimuth: -90 * DEG, standoff: 0.22 },
  { name: 'Header J1, top', at: [0.135, 0.035], from: [0.26, 0.01, 0.16] },
  { name: 'Header J1, middle', at: [0.135, 0], from: [0.26, 0, 0.16] },
  { name: 'Header J1, bottom', at: [0.135, -0.035], from: [0.26, -0.01, 0.16] },
  { name: 'RJ45 J2', at: [0.11, -0.082], tilt: 40 * DEG, azimuth: 110 * DEG, standoff: 0.22 },
  { name: 'USB J3', at: [0.06, -0.088], tilt: 40 * DEG, azimuth: 90 * DEG, standoff: 0.22 },
  { name: 'Terminal J4', at: [-0.03, -0.085], tilt: 40 * DEG, azimuth: 90 * DEG, standoff: 0.22 },
  { name: 'Inductor L1', at: [-0.105, -0.06], tilt: 25 * DEG, azimuth: 90 * DEG, standoff: 0.22 },
  { name: 'BGA U1', at: [-0.01, 0.0], tilt: 0, azimuth: 0, standoff: 0.24 },
];

// Ready pose: the camera high above the middle of the board, looking down.
export const HOME_VIEW = { at: [0, 0], tilt: 0, azimuth: 0, standoff: 0.34 };

// UR5 joint limits: datasheet speeds; accelerations and jerks of a tuned
// cell with a light tool (as the palletizing demo).
export const LIMITS = {
  velocity: [3.15, 3.15, 3.15, 3.2, 3.2, 3.2],
  acceleration: [12, 12, 14, 20, 20, 20],
  jerk: [120, 120, 140, 200, 200, 200],
};

// Seed for the inverse kinematics of the first pose: elbow up, the camera
// pointing down over the table.
export const SEED = [0, -1.2, 1.6, -1.95, -Math.PI / 2, 0];

// Camera pose of a view: { p, R: [x, y, z axes] } with z the optical axis,
// x to the right and y down in the image.
export function viewPose(v) {
  const target = onBoard(v.at[0], v.at[1]);
  const r = [-1, 0, 0];
  if (v.from) {
    const p = onBoard(...v.from);
    const z = target.map((t, k) => t - p[k]);
    return { p, target, standoff: Math.hypot(...z), ...frameFrom(z, r) };
  }
  const st = Math.sin(v.tilt), ct = Math.cos(v.tilt);
  const ca = Math.cos(v.azimuth), sa = Math.sin(v.azimuth);
  const z = [st * ca, st * sa, -ct];
  return { p: target.map((t, k) => t - v.standoff * z[k]), target, standoff: v.standoff, ...frameFrom(z, r) };
}

// Orthonormal camera axes from the optical axis z and a down reference r.
export function frameFrom(z, r) {
  const n = Math.hypot(...z);
  const zz = z.map((v) => v / n);
  const d = r[0] * zz[0] + r[1] * zz[1] + r[2] * zz[2];
  let y = r.map((v, k) => v - d * zz[k]);
  const m = Math.hypot(...y);
  y = y.map((v) => v / m);
  const x = [y[1] * zz[2] - y[2] * zz[1], y[2] * zz[0] - y[0] * zz[2], y[0] * zz[1] - y[1] * zz[0]];
  return { R: [x, y, zz] };
}
