// Layout of the work cell, shared by the renderer, the physics and the
// planner. World frame: z up, metres. The robot base is at (0, 0, 0.9144).

export const TOTE = {
  inner: [0.36, 0.28, 0.15],  // x, y, depth
  wall: 0.012,
  floor: 0.012,
};

// Each tote sits on a stand; `top` is the height of the tote floor.
export const TOTES = {
  source: { center: [0.40, 0.36], top: 0.62, color: 0x3f4650 },
  target: { center: [0.40, -0.36], top: 0.62, color: 0x7d8a99 },
};

export function toteRim(t) {
  return t.top + TOTE.inner[2];
}

// Static obstacles (boxes): center, half extents. Used both for rendering
// and as VAMP collision geometry.
export function obstacles() {
  const boxes = [];
  const add = (name, c, h, render = true) => boxes.push({ name, c, h, render });
  // Pedestal under the robot (rendered as a cylinder up to the base; the box
  // stops below the base's collision sphere).
  add('pedestal', [0, 0, 0.41], [0.11, 0.11, 0.41], false);
  // Tote stands and tote walls.
  for (const [key, t] of Object.entries(TOTES)) {
    const [cx, cy] = t.center;
    const [ix, iy, d] = TOTE.inner;
    const w = TOTE.wall;
    const z0 = t.top - TOTE.floor;
    add(`${key}-stand`, [cx, cy, z0 / 2], [ix / 2 + w + 0.02, iy / 2 + w + 0.02, z0 / 2], false);
    add(`${key}-floor`, [cx, cy, z0 + TOTE.floor / 2], [ix / 2 + w, iy / 2 + w, TOTE.floor / 2], false);
    add(`${key}-wall-x+`, [cx + ix / 2 + w / 2, cy, t.top + d / 2], [w / 2, iy / 2 + w, d / 2], false);
    add(`${key}-wall-x-`, [cx - ix / 2 - w / 2, cy, t.top + d / 2], [w / 2, iy / 2 + w, d / 2], false);
    add(`${key}-wall-y+`, [cx, cy + iy / 2 + w / 2, t.top + d / 2], [ix / 2, w / 2, d / 2], false);
    add(`${key}-wall-y-`, [cx, cy - iy / 2 - w / 2, t.top + d / 2], [ix / 2, w / 2, d / 2], false);
  }
  // A camera over the source tote, on a mast behind it.
  add('mast', [0.86, 0.36, 0.91], [0.03, 0.03, 0.91]);
  add('camera-arm', [0.64, 0.36, 1.80], [0.22, 0.025, 0.025]);
  add('camera', [0.40, 0.36, 1.74], [0.05, 0.08, 0.035]);
  // Divider between the totes, taller than the totes: carrying an item over
  // it takes a detour.
  add('divider', [0.40, 0, 0.83], [0.22, 0.01, 0.21]);
  return boxes;
}

// Joint limits of the motion (UR5 datasheet speeds; accelerations and jerks
// typical of a tuned cell).
export const DEFAULT_LIMITS = {
  velocity: [3.15, 3.15, 3.15, 3.2, 3.2, 3.2],
  acceleration: [8, 8, 10, 15, 15, 15],
  jerk: [80, 80, 100, 150, 150, 150],
};

// Ready pose above the source tote.
export const HOME = [-1.041428, -1.473815, 1.548486, -1.645467, -Math.PI / 2, 0];
