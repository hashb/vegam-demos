// First slosh mode of an open sample tube. It follows the equilibrium
// surface normal with a damped lag. Water that crosses the rim is removed.
// Inner dimensions in metres for the 16 × 150 mm tubes in the GLB rack.
export const CUP = { radius: 0.00735, height: 0.149, fillDepth: 0.1455 };
const DAMPING = 0.32;

export function simulateLiquid(time, force, cup = CUP) {
  // First lateral mode of a circular cylinder (NASA SP-8009, section 4.2).
  const waveNumber = 1.841 / cup.radius;
  const omegaSquared = 9.81 * waveNumber * Math.tanh(waveNumber * cup.fillDepth);
  const damping = 2 * DAMPING * Math.sqrt(omegaSquared);
  const tilt = new Float64Array(2 * time.length);
  const depth = new Float64Array(time.length);
  depth[0] = cup.fillDepth;
  // Motion starts at rest, with the water level in world axes.
  const slope = [0, 1].map(j => -force[j] / Math.max(1, force[2]));
  const velocity = [0, 0];
  for (let i = 0; i < time.length; ++i) {
    const dt = i === 0 ? 0 : time[i] - time[i - 1];
    const normal = Math.max(1, force[i * 3 + 2]);
    for (let j = 0; j < 2; ++j) {
      const target = -force[i * 3 + j] / normal;
      velocity[j] += dt * (omegaSquared * (target - slope[j]) - damping * velocity[j]);
      slope[j] += dt * velocity[j];
      tilt[i * 2 + j] = slope[j];
    }
    // The plane reaches its highest point one radius from the cup centre.
    // This approximation treats excess above the rim as immediate overflow.
    const rimRise = cup.radius * Math.hypot(...slope);
    depth[i] = Math.max(0, Math.min(depth[Math.max(0, i - 1)], cup.height - rimRise));
  }
  return { tilt, depth, spilledMl: (cup.fillDepth - depth.at(-1)) * Math.PI * cup.radius ** 2 * 1e6 };
}
