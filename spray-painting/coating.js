import { PANEL } from './cell.js';

// Elliptical Gaussian at the panel. Fixed deposited volume per second,
// normalized for a nominal 60 µm interior film at 240 mm/s and 70 mm pitch.
export const COLS = 200, ROWS = 140;
export const TARGET = 60;
const STEP = PANEL.width / COLS;
const SIGMA_Y = 0.012, SIGMA_Z = 0.034;
const RATE = TARGET * 0.240 * 0.070 / (2 * Math.PI * SIGMA_Y * SIGMA_Z);

// Accumulate only the part of each sample interval when the valve is open.
// Columns run towards -Y as seen from the arm, rows downwards from the top.
export function createFilm(move) {
  const film = new Float32Array(COLS * ROWS);
  const horizontal = new Float64Array(COLS);
  let index = 0;
  function deposit(i, on, off) {
    const dt = off - on;
    if (dt <= 0) return;
    const u = ((on + off) / 2 - move.t[i]) / (move.t[i + 1] - move.t[i]);
    const at = k => move.xyz[3 * i + k] * (1 - u) + move.xyz[3 * i + 3 + k] * u;
    const x = (PANEL.width / 2 - at(1)) / STEP - 0.5;
    const y = (PANEL.z + PANEL.height / 2 - at(2)) / STEP - 0.5;
    const left = Math.max(0, Math.floor(x - 4 * SIGMA_Y / STEP));
    const right = Math.min(COLS, Math.ceil(x + 4 * SIGMA_Y / STEP));
    const top = Math.max(0, Math.floor(y - 4 * SIGMA_Z / STEP));
    const bottom = Math.min(ROWS, Math.ceil(y + 4 * SIGMA_Z / STEP));
    for (let c = left; c < right; ++c) horizontal[c] = Math.exp(-0.5 * ((c - x) * STEP / SIGMA_Y) ** 2);
    for (let r = top; r < bottom; ++r) {
      const scale = RATE * dt * Math.exp(-0.5 * ((r - y) * STEP / SIGMA_Z) ** 2);
      for (let c = left; c < right; ++c) film[r * COLS + c] += horizontal[c] * scale;
    }
  }
  return function through(sample) {
    if (index > sample) { film.fill(0); index = 0; }
    for (; index < sample; ++index) {
      for (const [on, off] of move.passes) {
        if (move.t[index + 1] <= on) break;
        if (move.t[index] < off) {
          deposit(index, Math.max(on, move.t[index]), Math.min(off, move.t[index + 1]));
          break;
        }
      }
    }
    return film;
  };
}

export function measureFilm(move) {
  const film = createFilm(move)(move.t.length - 1);
  const mean = film.reduce((sum, v) => sum + v, 0) / film.length;
  const variance = film.reduce((sum, v) => sum + (v - mean) ** 2, 0) / film.length;
  const variation = 100 * Math.sqrt(variance) / mean;
  const inBand = 100 * film.filter(v => Math.abs(v - TARGET) <= TARGET * 0.1).length / film.length;
  return { film, mean, variation, inBand };
}

// Same absolute scale for both plans, including when speed or pitch changes.
export const COLORS = ['#243e75', '#2d83cb', '#3bb998', '#f3bf54', '#ce503d'];
export function paintPixels(film, rgba, heatmap) {
  const stops = COLORS.map(hex => [1, 3, 5].map(i => parseInt(hex.slice(i, i + 2), 16)));
  const primer = [210, 215, 220], finish = [18, 104, 183];
  for (let i = 0; i < film.length; ++i) {
    const value = Math.max(0, Math.min(4, (film[i] - TARGET) / 15 + 2));
    const j = Math.min(3, Math.floor(value));
    const a = heatmap ? stops[j] : primer, b = heatmap ? stops[j + 1] : finish;
    const mix = heatmap ? value - j : 1 - Math.exp(-film[i] / 22);
    for (let k = 0; k < 3; ++k) rgba[4 * i + k] = a[k] + (b[k] - a[k]) * mix;
    rgba[4 * i + 3] = 255;
  }
}
