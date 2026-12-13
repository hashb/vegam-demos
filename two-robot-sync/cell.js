// Dual-UR5 cell layout, shared composite panel geometry, and asymmetric
// multi-waypoint transfer path for the two-robot synchronized motion demo.

export const BASE_Y = 0.50; // Arm A at y = -BASE_Y, Arm B at y = +BASE_Y
export const ARM_A_BASE = [0, -BASE_Y, 0];
export const ARM_B_BASE = [0, BASE_Y, 0];

export const PANEL = {
  length: 0.96,    // overall composite panel length [m]
  width: 0.22,     // chord width [m]
  thickness: 0.018,
  gripSpan: 0.80,  // nominal distance between Arm A and Arm B TCPs [m]
  toleranceMm: 5,  // rigid-fixture separation tolerance [mm]
};

// Rigid panel sync waypoints: center [x, y, z] and orientation [roll, pitch, yaw]
// in radians (roll about X tilts left/right end, pitch about Y tilts front/back,
// yaw about Z twists the panel horizontally).
// Deliberately asymmetric so Arm A and Arm B alternate as the kinematic bottleneck!
export const SYNC_POSES = [
  { name: 'Pick rack',     p: [0.46, -0.14, 0.88], rpy: [0.00,  0.00,  0.00] },
  { name: 'Lift & bank',   p: [0.48, -0.10, 1.16], rpy: [0.24,  0.06,  0.14] },
  { name: 'Clear fixture', p: [0.54,  0.02, 1.24], rpy: [-0.22, 0.14, -0.16] },
  { name: 'Right sweep',   p: [0.46,  0.14, 1.14], rpy: [0.16, -0.10, -0.08] },
  { name: 'Pre-place',     p: [0.46,  0.14, 0.98], rpy: [0.00,  0.00,  0.00] },
  { name: 'Assembly jig',  p: [0.46,  0.14, 0.88], rpy: [0.00,  0.00,  0.00] },
];

export const CONTROLLER_TICK = 0.004;
export const SAMPLE_DT = 0.008;

export const DEFAULT_SETTINGS = {
  armBSpeed: 80, // % of Arm A joint speed & accel cap (creates clear timing asymmetry)
  blend: 0.05,   // rad corner blend tolerance
};

export const RANGES = {
  armBSpeed: [60, 100],
  blend: [0.02, 0.08],
};

// Rotation matrix Rz(yaw) * Ry(pitch) * Rx(roll) as 3x3 array of columns [ux, uy, uz].
export function panelBasis([roll, pitch, yaw]) {
  const cr = Math.cos(roll), sr = Math.sin(roll);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  const ex = [cy * cp, sy * cp, -sp];
  const ey = [cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr];
  const ez = [cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr];
  return { ex, ey, ez };
}

// World gripper positions & approach vectors (-ez, gripping top face of panel)
// for Arm A (-ey end) and Arm B (+ey end).
export function gripperTargets(pose) {
  const { ey, ez } = panelBasis(pose.rpy);
  const half = PANEL.gripSpan * 0.5;
  const approach = [-ez[0], -ez[1], -ez[2]];
  const pA = [pose.p[0] - ey[0] * half, pose.p[1] - ey[1] * half, pose.p[2] - ey[2] * half];
  const pB = [pose.p[0] + ey[0] * half, pose.p[1] + ey[1] * half, pose.p[2] + ey[2] * half];
  return { pA, pB, approach };
}
