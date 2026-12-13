// Curved aircraft fuselage skin panel geometry, drill spindle chain, and
// default parameters for the hole drilling demo.
import { TCP_OFFSET } from '../bin-picking/kinematics.js';
import { UR5_CHAIN as UR5_DYN_CHAIN } from '../ext/robots/ur5.js';

export const PANEL = {
  // Upright curved fuselage barrel section (cylinder axis parallel to world Y).
  // The UR5 stands inside the concave side and drills radially outward along
  // the local normal into the curved aluminum skin.
  xc: 0.12,
  zc: 1.08,
  radius: 0.54,
  // Elevation arc around +X (tilts drill axis from -20° down to +20° up).
  alphaMin: (-20 * Math.PI) / 180,
  alphaMax: (20 * Math.PI) / 180,
  // Span along fuselage length (world Y) [m].
  yMin: -0.24,
  yMax: 0.24,
  thickness: 0.012,
  holeRadius: 0.0048,
};

export const CLEARANCE = 0.036;    // retract distance inward from skin [m]
export const PLUNGE_DEPTH = 0.014; // plunge depth through skin [m]
export const AIR_SPEED = 0.85;     // m/s between holes
export const RETRACT_SPEED = 0.18; // m/s drill retraction speed
export const CONTROLLER_TICK = 0.004; // 4 ms controller ticks
// Seed pose facing +X (VAMP UR5 base is rotated +90 deg about Z).
export const DRILL_SEED = [-1.57, -1.3, 1.6, -0.3, 1.57, 0];

// Point on the inner (robot-facing) curved skin surface at (alpha, y), with
// normalOffset measured along the outward drilling direction (+into skin, -inward clearance).
export function panelPoint(alpha, y, depthOffset = 0) {
  const r = PANEL.radius + depthOffset;
  return [
    PANEL.xc + r * Math.cos(alpha),
    y,
    PANEL.zc + r * Math.sin(alpha),
  ];
}

// Drill approach direction (tool +Z points radially outward into the curved skin).
export function drillApproach(alpha) {
  return [Math.cos(alpha), 0, Math.sin(alpha)];
}

// Generate serpentine grid of rivet holes on the curved fuselage panel.
export function generateHoles(pattern = '24') {
  const dims = { '16': [4, 4], '24': [4, 6], '32': [4, 8] }[pattern] || [4, 6];
  const [rows, cols] = dims;
  const aPad = 0.14 * (PANEL.alphaMax - PANEL.alphaMin);
  const yPad = 0.14 * (PANEL.yMax - PANEL.yMin);
  const holes = [];
  for (let r = 0; r < rows; ++r) {
    const af = rows > 1 ? r / (rows - 1) : 0.5;
    const alpha = PANEL.alphaMin + aPad + af * (PANEL.alphaMax - PANEL.alphaMin - 2 * aPad);
    for (let c = 0; c < cols; ++c) {
      const col = r % 2 === 0 ? c : cols - 1 - c;
      const yf = cols > 1 ? col / (cols - 1) : 0.5;
      const y = PANEL.yMin + yPad + yf * (PANEL.yMax - PANEL.yMin - 2 * yPad);
      holes.push({
        index: holes.length,
        row: r,
        col,
        alpha,
        y,
        surface: panelPoint(alpha, y, 0),
        approach: drillApproach(alpha),
      });
    }
  }
  return holes;
}

// UR5 dynamics chain on the 0.9144 m pedestal plus a 1.8 kg pneumatic aerospace
// drill unit ending at TCP_OFFSET.
export const DRILL_CHAIN = [
  { name: 'pedestal_mount', type: 'fixed', xyz: [0, 0, 0.9144], rpy: [0, 0, 1.57] },
  ...UR5_DYN_CHAIN,
  {
    name: 'drill_spindle',
    type: 'fixed',
    xyz: [0, 0, TCP_OFFSET],
    rpy: [0, 0, 0],
    inertial: { mass: 3.4, xyz: [0, 0, -0.06], inertia: [0.018, 0, 0, 0.018, 0, 0.006] },
  },
];

// Diagonal joint stiffnesses for optional compliance check [N m / rad].
export const JOINT_STIFFNESS = [16000, 14000, 11000, 3200, 2800, 2200];

export const DEFAULT_SETTINGS = {
  pattern: '24',
  thrustForce: 185,  // N along drill +Z during plunge (aerospace aluminum skin drilling)
  plungeFeed: 36,    // mm/s along drill +Z
  deflectionCap: false,
};

export const RANGES = {
  thrustForce: [0, 200],
  plungeFeed: [15, 65],
};
