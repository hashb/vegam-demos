// Drafting easel geometry and default planning parameters for the robot
// drawing demo. Coordinates are in the UR5 world frame (pedestal base at z = 0,
// robot base_link at z = 0.9144 m).

export const BOARD = {
  // Centre of the paper sheet on the tilted drafting board.
  center: [0.54, 0.0, 0.96],
  // Tilt angle from horizontal (tilted toward the robot / viewer at -x).
  tilt: (22 * Math.PI) / 180,
  // Usable square paper dimensions [m].
  width: 0.34,
  height: 0.34,
  // Backing board frame dimensions [m].
  frameW: 0.42,
  frameH: 0.42,
  thickness: 0.018,
  // Pen lift height normal to the board for air hops [m].
  lift: 0.036,
};

// Unit basis vectors of the board in world coordinates:
//   U points right along the easel (+y),
//   V points up along the tilted board (+x, +z),
//   N points out of the board toward the robot (-x, +z).
const CT = Math.cos(BOARD.tilt);
const ST = Math.sin(BOARD.tilt);
export const BOARD_U = [0, 1, 0];
export const BOARD_V = [CT, 0, ST];
export const BOARD_N = [-ST, 0, CT];
// Approach direction of the pen (tool +Z points into the paper = -N).
export const PEN_APPROACH = [ST, 0, -CT];

// Map normalized board coordinates (u, v in [-1, 1]) and normal lift [m] to
// a 3D world point [x, y, z].
export function boardToWorld(u, v, lift = 0) {
  const du = u * (BOARD.width * 0.5);
  const dv = v * (BOARD.height * 0.5);
  return [
    BOARD.center[0] + BOARD_U[0] * du + BOARD_V[0] * dv + BOARD_N[0] * lift,
    BOARD.center[1] + BOARD_U[1] * du + BOARD_V[1] * dv + BOARD_N[1] * lift,
    BOARD.center[2] + BOARD_U[2] * du + BOARD_V[2] * dv + BOARD_N[2] * lift,
  ];
}

// Project a 3D world point back into normalized board coordinates { u, v, lift }.
export function worldToBoard(p) {
  const dx = p[0] - BOARD.center[0];
  const dy = p[1] - BOARD.center[1];
  const dz = p[2] - BOARD.center[2];
  const du = dx * BOARD_U[0] + dy * BOARD_U[1] + dz * BOARD_U[2];
  const dv = dx * BOARD_V[0] + dy * BOARD_V[1] + dz * BOARD_V[2];
  const lift = dx * BOARD_N[0] + dy * BOARD_N[1] + dz * BOARD_N[2];
  return { u: du / (BOARD.width * 0.5), v: dv / (BOARD.height * 0.5), lift };
}

export const AIR_SPEED = 0.75; // m/s while pen is lifted
export const TOOL_ACCEL = 4.5; // m/s^2

export const DEFAULT_SETTINGS = {
  preset: 'portrait',
  drawSpeed: 180, // mm/s on paper
  toolJerk: 55,   // m/s^3 anti-chatter cap
  blend: 0.04,    // rad corner blend tolerance
};

export const RANGES = {
  drawSpeed: [80, 260],
  toolJerk: [20, 100],
  blend: [0.015, 0.06],
};
