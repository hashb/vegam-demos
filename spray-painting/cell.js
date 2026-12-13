export const DOOR = { z: 1.06, width: 0.60, height: 0.42 };
export const STANDOFF = 0.18;
export const DEFAULT_SETTINGS = { spacing: 70, speed: 240, tolerance: 4 };
export const RANGES = { spacing: [50, 100], speed: [140, 320], tolerance: [1, 8] };
export const JERK_LIMIT = 32;
export const SAMPLE_DT = 0.004;

// Car mesh axes (length, height, width) map to world (Y, Z, X).
export const SEDAN = { x: 1.82, y: 0.55, lift: 0.40 };

// Depth along the spray axis, fitted to the near front door of sedan.glb.
// Across the raster and turnarounds this differs from the mesh by <0.3 mm.
export function doorDepth(y, z) {
  const u = y / 0.43, v = (z - DOOR.z) / 0.21;
  return 0.91239521 + v * (-0.00777488 + v * (0.00596054 +
    v * (0.00159208 + v * (0.00749273 + v * 0.00261314)))) +
    u * (0.00538283 + u * (-0.00266359 - u * 0.00063362)) +
    v * (0.000013 * u + 0.00004411 * u * u);
}
