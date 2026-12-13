// Layout of the welding cell, shared by the renderer and the planner.
// World frame: z up, metres. The FANUC M-20iA stands at the origin facing +x
// (robot.js), with a welding table in front of it.
//
// The workpiece is a bracket: a base plate, an upright web along y and two
// triangular gussets. Five fillet seams run along three directions: the long
// web-to-base seam (+y), two gusset-to-base seams (-x) and two vertical
// gusset-to-web seams (+z, welded uphill).

export const TABLE = { center: [1.22, 0], size: [0.9, 1.3], top: 0.78, thickness: 0.04 };

const X0 = 1.2;                        // workpiece origin x
const PLATE_T = 0.012;
export const Z0 = TABLE.top + PLATE_T;  // top of the base plate

// Parts as boxes [min, max] (gussets are triangles: `triangle` gives the
// legs along x (toward the robot) and z).
export const PARTS = {
  plate: { min: [X0 - 0.25, -0.35, TABLE.top], max: [X0 + 0.25, 0.35, Z0] },
  web: { min: [X0 + 0.1, -0.32, Z0], max: [X0 + 0.115, 0.32, Z0 + 0.22] },
  gussetR: { min: [X0 - 0.07, 0.234, Z0], max: [X0 + 0.1, 0.246, Z0 + 0.18], triangle: true },
  gussetL: { min: [X0 - 0.07, -0.246, Z0], max: [X0 + 0.1, -0.234, Z0 + 0.18], triangle: true },
};

// Seams in welding order: start, end, the normals of the two plates
// (pointing out of the metal, into the space the torch works in), the roll
// of the torch about its axis (0 or 180 degrees: which side its bend and the
// arm come from) and how far the lead-in and lead-out run along the seam
// (short where the seam ends at a wall). The uprights are welded downhill.
const R180 = Math.PI;
export const SEAMS = [
  { name: 'Web', from: [X0 + 0.1, -0.15, Z0], to: [X0 + 0.1, 0.15, Z0], normals: [[0, 0, 1], [-1, 0, 0]],
    roll: 0, lead: [0.03, 0.03] },
  { name: 'Right upright', from: [X0 + 0.1, 0.234, Z0 + 0.15], to: [X0 + 0.1, 0.234, Z0 + 0.03], normals: [[-1, 0, 0], [0, -1, 0]],
    roll: 0, lead: [0.03, 0.015] },
  { name: 'Right foot', from: [X0 - 0.05, 0.234, Z0], to: [X0 + 0.05, 0.234, Z0], normals: [[0, 0, 1], [0, -1, 0]],
    roll: R180, lead: [0.03, 0.015] },
  { name: 'Left foot', from: [X0 - 0.05, -0.234, Z0], to: [X0 + 0.05, -0.234, Z0], normals: [[0, 0, 1], [0, 1, 0]],
    roll: 0, lead: [0.03, 0.015] },
  { name: 'Left upright', from: [X0 + 0.1, -0.234, Z0 + 0.15], to: [X0 + 0.1, -0.234, Z0 + 0.03], normals: [[-1, 0, 0], [0, 1, 0]],
    roll: R180, lead: [0.03, 0.015] },
];

export const PUSH_ANGLE = 10 * Math.PI / 180;

// Joint limits. Speeds from the URDF; accelerations and jerks illustrative.
export const LIMITS = {
  velocity: [3.4, 3.05, 3.14, 6.28, 6.28, 9.6],
  acceleration: [7, 7, 8, 18, 18, 25],
  jerk: [50, 50, 60, 150, 150, 220],
};

// Ready pose: the torch above the workpiece.
export const HOME = [0, -0.2, -0.4, 0, -0.9, Math.PI / 2];
