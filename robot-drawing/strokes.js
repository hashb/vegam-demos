// Vector stroke presets, polyline processing, and client-side Canny-style
// edge vectorization for uploaded images. Coordinates are normalized to
// u, v in [-0.92, 0.92] on the drafting board (+u right, +v up).

function arc(cx, cy, rx, ry, a0, a1, steps = 20) {
  const pts = [];
  for (let i = 0; i <= steps; ++i) {
    const a = a0 + (a1 - a0) * (i / steps);
    pts.push([cx + rx * Math.cos(a), cy + ry * Math.sin(a)]);
  }
  return pts;
}

function cubic(p0, p1, p2, p3, steps = 14) {
  const pts = [];
  for (let i = 0; i <= steps; ++i) {
    const t = i / steps, u = 1 - t;
    pts.push([
      u * u * u * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t * t * t * p3[0],
      u * u * u * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t * t * t * p3[1],
    ]);
  }
  return pts;
}

// Studio line-art portrait (~38 strokes: face oval, flowing hair strands,
// brows, expressive eyes, nose, lips, neck, collar & light hatching).
function buildPortrait() {
  const s = [];
  // Face jawline & cheeks
  s.push(cubic([-0.34, 0.14], [-0.35, -0.22], [-0.17, -0.44], [0.0, -0.47], 16));
  s.push(cubic([0.0, -0.47], [0.17, -0.44], [0.35, -0.22], [0.34, 0.14], 16));
  // Left & right ears
  s.push(cubic([-0.35, 0.08], [-0.44, 0.06], [-0.43, -0.10], [-0.33, -0.13], 10));
  s.push(cubic([0.35, 0.08], [0.44, 0.06], [0.43, -0.10], [0.33, -0.13], 10));
  // Hair crown & waves
  s.push(cubic([-0.36, 0.12], [-0.42, 0.48], [-0.14, 0.66], [0.16, 0.61], 18));
  s.push(cubic([0.16, 0.61], [0.42, 0.56], [0.44, 0.24], [0.35, 0.10], 14));
  // Swept bangs
  s.push(cubic([-0.34, 0.18], [-0.16, 0.44], [0.12, 0.45], [0.35, 0.22], 14));
  s.push(cubic([-0.26, 0.48], [-0.04, 0.54], [0.18, 0.46], [0.32, 0.30], 12));
  s.push(cubic([-0.36, 0.28], [-0.20, 0.36], [-0.02, 0.36], [0.14, 0.42], 10));
  // Outer flowing hair locks
  s.push(cubic([-0.40, 0.30], [-0.54, 0.06], [-0.52, -0.26], [-0.36, -0.50], 14));
  s.push(cubic([-0.46, 0.18], [-0.58, -0.08], [-0.54, -0.36], [-0.42, -0.58], 12));
  s.push(cubic([0.40, 0.30], [0.54, 0.06], [0.52, -0.26], [0.36, -0.50], 14));
  s.push(cubic([0.46, 0.18], [0.58, -0.08], [0.54, -0.36], [0.42, -0.58], 12));
  // Eyebrows
  s.push(cubic([-0.24, 0.15], [-0.16, 0.20], [-0.08, 0.19], [-0.04, 0.15], 8));
  s.push(cubic([0.04, 0.15], [0.08, 0.19], [0.16, 0.20], [0.24, 0.15], 8));
  // Left eye (upper lid, lower lid, iris)
  s.push(cubic([-0.23, 0.05], [-0.16, 0.11], [-0.09, 0.10], [-0.05, 0.04], 10));
  s.push(cubic([-0.22, 0.04], [-0.16, 0.00], [-0.09, 0.01], [-0.05, 0.04], 8));
  s.push(arc(-0.14, 0.055, 0.032, 0.032, 0, Math.PI * 2, 12));
  // Right eye (upper lid, lower lid, iris)
  s.push(cubic([0.05, 0.04], [0.09, 0.10], [0.16, 0.11], [0.23, 0.05], 10));
  s.push(cubic([0.05, 0.04], [0.09, 0.01], [0.16, 0.00], [0.22, 0.04], 8));
  s.push(arc(0.14, 0.055, 0.032, 0.032, 0, Math.PI * 2, 12));
  // Nose bridge & tip
  s.push(cubic([-0.02, 0.10], [-0.04, -0.02], [-0.05, -0.10], [-0.01, -0.15], 10));
  s.push(cubic([-0.05, -0.14], [-0.01, -0.18], [0.04, -0.17], [0.06, -0.13], 8));
  // Lips (upper cupid's bow, parting line, lower lip)
  s.push(cubic([-0.13, -0.27], [-0.05, -0.23], [0.05, -0.23], [0.13, -0.27], 10));
  s.push(cubic([-0.14, -0.27], [-0.04, -0.30], [0.04, -0.30], [0.14, -0.27], 10));
  s.push(cubic([-0.10, -0.31], [-0.03, -0.35], [0.03, -0.35], [0.10, -0.31], 8));
  // Chin accent
  s.push(cubic([-0.06, -0.41], [0.0, -0.43], [0.06, -0.41], [0.06, -0.41], 6));
  // Neck & collar
  s.push(cubic([-0.15, -0.43], [-0.16, -0.56], [-0.22, -0.64], [-0.32, -0.70], 10));
  s.push(cubic([0.15, -0.43], [0.16, -0.56], [0.22, -0.64], [0.32, -0.70], 10));
  s.push(cubic([-0.32, -0.70], [-0.14, -0.62], [0.0, -0.76], [0.0, -0.76], 8));
  s.push(cubic([0.32, -0.70], [0.14, -0.62], [0.0, -0.76], [0.0, -0.76], 8));
  // Shoulders
  s.push(cubic([-0.32, -0.70], [-0.48, -0.74], [-0.62, -0.80], [-0.72, -0.86], 10));
  s.push(cubic([0.32, -0.70], [0.48, -0.74], [0.62, -0.80], [0.72, -0.86], 10));
  // Subtle cheek shading hatches (short strokes that highlight blended pen-up savings!)
  for (let i = 0; i < 4; ++i) {
    const y = -0.14 - i * 0.055;
    s.push([[-0.28 + i * 0.015, y], [-0.20 + i * 0.015, y - 0.035]]);
    s.push([[0.20 - i * 0.015, y - 0.035], [0.28 - i * 0.015, y]]);
  }
  // Frame corners (studio sketch marks)
  s.push([[-0.82, 0.72], [-0.82, 0.82], [-0.72, 0.82]]);
  s.push([[0.72, 0.82], [0.82, 0.82], [0.82, 0.72]]);
  s.push([[-0.82, -0.72], [-0.82, -0.82], [-0.72, -0.82]]);
  s.push([[0.72, -0.82], [0.82, -0.82], [0.82, -0.72]]);
  return s;
}

// Origami / line-art cat (~30 strokes).
function buildCat() {
  const s = [];
  // Head outline
  s.push(cubic([-0.46, 0.16], [-0.52, -0.22], [-0.24, -0.46], [0.0, -0.46], 14));
  s.push(cubic([0.0, -0.46], [0.24, -0.46], [0.52, -0.22], [0.46, 0.16], 14));
  // Left & right pointed ears
  s.push([[-0.46, 0.16], [-0.56, 0.74], [-0.16, 0.44]]);
  s.push([[0.46, 0.16], [0.56, 0.74], [0.16, 0.44]]);
  // Inner ear triangles
  s.push([[-0.42, 0.24], [-0.48, 0.60], [-0.24, 0.41]]);
  s.push([[0.42, 0.24], [0.48, 0.60], [0.24, 0.41]]);
  // Forehead curve + tabby stripes
  s.push(cubic([-0.16, 0.44], [-0.06, 0.49], [0.06, 0.49], [0.16, 0.44], 8));
  s.push([[0.0, 0.44], [0.0, 0.28]]);
  s.push([[-0.08, 0.43], [-0.06, 0.30]]);
  s.push([[0.08, 0.43], [0.06, 0.30]]);
  // Eyes (almond + vertical slits)
  s.push(cubic([-0.32, 0.08], [-0.22, 0.18], [-0.11, 0.14], [-0.08, 0.05], 10));
  s.push(cubic([-0.32, 0.08], [-0.22, -0.02], [-0.11, -0.01], [-0.08, 0.05], 10));
  s.push([[-0.19, 0.12], [-0.19, 0.02]]);
  s.push(cubic([0.08, 0.05], [0.11, 0.14], [0.22, 0.18], [0.32, 0.08], 10));
  s.push(cubic([0.08, 0.05], [0.11, -0.01], [0.22, -0.02], [0.32, 0.08], 10));
  s.push([[0.19, 0.12], [0.19, 0.02]]);
  // Nose & mouth
  s.push([[-0.08, -0.10], [0.08, -0.10], [0.0, -0.18], [-0.08, -0.10]]);
  s.push([[0.0, -0.18], [0.0, -0.25]]);
  s.push(cubic([0.0, -0.25], [-0.04, -0.33], [-0.14, -0.33], [-0.18, -0.27], 8));
  s.push(cubic([0.0, -0.25], [0.04, -0.33], [0.14, -0.33], [0.18, -0.27], 8));
  // Whiskers (3 per side)
  for (const [y0, y1] of [[-0.10, -0.04], [-0.18, -0.19], [-0.26, -0.34]]) {
    s.push([[-0.26, y0], [-0.74, y1]]);
    s.push([[0.26, y0], [0.74, y1]]);
  }
  // Collar + bell
  s.push(cubic([-0.34, -0.50], [-0.12, -0.60], [0.12, -0.60], [0.34, -0.50], 12));
  s.push(arc(0.0, -0.66, 0.075, 0.075, 0, Math.PI * 2, 14));
  // Shoulders
  s.push(cubic([-0.34, -0.50], [-0.46, -0.64], [-0.52, -0.78], [-0.54, -0.84], 8));
  s.push(cubic([0.34, -0.50], [0.46, -0.64], [0.52, -0.78], [0.54, -0.84], 8));
  return s;
}

// Geometric rose / mandala (~36 distinct radial strokes & rings).
function buildMandala() {
  const s = [];
  // Outer and inner rings
  s.push(arc(0, 0, 0.80, 0.80, 0, Math.PI * 2, 40));
  s.push(arc(0, 0, 0.56, 0.56, 0, Math.PI * 2, 32));
  s.push(arc(0, 0, 0.22, 0.22, 0, Math.PI * 2, 20));
  // 8 large petals
  for (let k = 0; k < 8; ++k) {
    const a = (k * Math.PI) / 4;
    const da = Math.PI / 8;
    const p0 = [0.22 * Math.cos(a - da * 0.7), 0.22 * Math.sin(a - da * 0.7)];
    const p1 = [0.58 * Math.cos(a - da * 0.8), 0.58 * Math.sin(a - da * 0.8)];
    const tip = [0.78 * Math.cos(a), 0.78 * Math.sin(a)];
    const p2 = [0.58 * Math.cos(a + da * 0.8), 0.58 * Math.sin(a + da * 0.8)];
    const p3 = [0.22 * Math.cos(a + da * 0.7), 0.22 * Math.sin(a + da * 0.7)];
    s.push(cubic(p0, p1, tip, tip, 10));
    s.push(cubic(tip, tip, p2, p3, 10));
  }
  // 16 short radial ticks between inner and outer ring
  for (let k = 0; k < 16; ++k) {
    const a = (k * Math.PI) / 8 + Math.PI / 16;
    const r0 = k % 2 ? 0.58 : 0.28;
    const r1 = k % 2 ? 0.74 : 0.46;
    s.push([[r0 * Math.cos(a), r0 * Math.sin(a)], [r1 * Math.cos(a), r1 * Math.sin(a)]]);
  }
  // Central 8-point star
  const star = [];
  for (let k = 0; k <= 8; ++k) {
    const a = (k * 3 * Math.PI) / 4;
    star.push([0.19 * Math.cos(a), 0.19 * Math.sin(a)]);
  }
  s.push(star);
  return s;
}

export const PRESETS = {
  portrait: { label: 'Studio portrait', build: buildPortrait },
  cat: { label: 'Origami cat', build: buildCat },
  mandala: { label: 'Geometric rose', build: buildMandala },
};

// Ramer-Douglas-Peucker polyline simplification.
function rdp(pts, eps) {
  if (pts.length <= 2) return pts;
  const [x0, y0] = pts[0], [x1, y1] = pts.at(-1);
  const dx = x1 - x0, dy = y1 - y0;
  const len2 = dx * dx + dy * dy;
  let bestDist = -1, bestIdx = 0;
  for (let i = 1; i < pts.length - 1; ++i) {
    const [px, py] = pts[i];
    let dist;
    if (len2 < 1e-12) dist = Math.hypot(px - x0, py - y0);
    else {
      const t = Math.max(0, Math.min(1, ((px - x0) * dx + (py - y0) * dy) / len2));
      dist = Math.hypot(px - (x0 + t * dx), py - (y0 + t * dy));
    }
    if (dist > bestDist) { bestDist = dist; bestIdx = i; }
  }
  if (bestDist <= eps) return [pts[0], pts.at(-1)];
  return [...rdp(pts.slice(0, bestIdx + 1), eps).slice(0, -1), ...rdp(pts.slice(bestIdx), eps)];
}

// Clean, clamp, simplify, and greedily order strokes to minimize pen-up air travel.
export function normalizeStrokes(rawStrokes, { eps = 0.012, maxStrokes = 80, minLen = 0.025 } = {}) {
  const cleaned = [];
  for (const stroke of rawStrokes) {
    if (!stroke || stroke.length < 2) continue;
    const clamped = stroke.map(([u, v]) => [
      Math.max(-0.92, Math.min(0.92, u)),
      Math.max(-0.92, Math.min(0.92, v)),
    ]);
    const simp = rdp(clamped, eps);
    let len = 0;
    for (let i = 1; i < simp.length; ++i)
      len += Math.hypot(simp[i][0] - simp[i - 1][0], simp[i][1] - simp[i - 1][1]);
    if (len >= minLen) cleaned.push({ pts: simp, len });
  }
  if (!cleaned.length) return [];
  // Keep longest strokes if over cap.
  cleaned.sort((a, b) => b.len - a.len);
  const pool = cleaned.slice(0, maxStrokes).map((item) => item.pts);

  // Nearest-endpoint greedy ordering (allows reversing stroke direction).
  const ordered = [];
  const used = new Uint8Array(pool.length);
  let cur = [0, 0];
  for (let step = 0; step < pool.length; ++step) {
    let best = -1, bestDist = Infinity, flip = false;
    for (let i = 0; i < pool.length; ++i) {
      if (used[i]) continue;
      const a = pool[i][0], b = pool[i].at(-1);
      const da = Math.hypot(a[0] - cur[0], a[1] - cur[1]);
      const db = Math.hypot(b[0] - cur[0], b[1] - cur[1]);
      if (da < bestDist) { bestDist = da; best = i; flip = false; }
      if (db < bestDist) { bestDist = db; best = i; flip = true; }
    }
    used[best] = 1;
    const next = flip ? [...pool[best]].reverse() : pool[best];
    ordered.push(next);
    cur = next.at(-1);
  }
  return ordered;
}

export function presetStrokes(name) {
  const entry = PRESETS[name] || PRESETS.portrait;
  return normalizeStrokes(entry.build(), { eps: 0.008, maxStrokes: 80, minLen: 0.02 });
}

// Convert RGBA image pixels (e.g. from an uploaded photo drawn onto a canvas)
// into vector strokes via Gaussian smoothing, Sobel gradients, non-maximum
// suppression, adaptive thresholding, and 8-connected contour tracing.
export function imageToStrokes(rgba, width, height, { maxStrokes = 65 } = {}) {
  const n = width * height;
  const gray = new Float32Array(n);
  for (let i = 0; i < n; ++i) {
    const k = i * 4;
    const a = rgba[k + 3] / 255;
    const lum = (0.299 * rgba[k] + 0.587 * rgba[k + 1] + 0.114 * rgba[k + 2]) / 255;
    gray[i] = lum * a + (1 - a); // composite over white paper
  }
  // 3x3 Gaussian blur
  const blur = new Float32Array(n);
  for (let y = 1; y < height - 1; ++y) {
    for (let x = 1; x < width - 1; ++x) {
      const i = y * width + x;
      blur[i] = (
        gray[i - width - 1] + 2 * gray[i - width] + gray[i - width + 1] +
        2 * gray[i - 1] + 4 * gray[i] + 2 * gray[i + 1] +
        gray[i + width - 1] + 2 * gray[i + width] + gray[i + width + 1]
      ) / 16;
    }
  }
  // Sobel gradient magnitude + quantized direction
  const mag = new Float32Array(n);
  const dir = new Uint8Array(n);
  let maxMag = 0;
  for (let y = 1; y < height - 1; ++y) {
    for (let x = 1; x < width - 1; ++x) {
      const i = y * width + x;
      const gx = -blur[i - width - 1] + blur[i - width + 1] - 2 * blur[i - 1] + 2 * blur[i + 1]
                 - blur[i + width - 1] + blur[i + width + 1];
      const gy = -blur[i - width - 1] - 2 * blur[i - width] - blur[i - width + 1]
                 + blur[i + width - 1] + 2 * blur[i + width] + blur[i + width + 1];
      const m = Math.hypot(gx, gy);
      mag[i] = m;
      if (m > maxMag) maxMag = m;
      let a = (Math.atan2(gy, gx) * 180) / Math.PI;
      if (a < 0) a += 180;
      dir[i] = a < 22.5 || a >= 157.5 ? 0 : a < 67.5 ? 1 : a < 112.5 ? 2 : 3;
    }
  }
  if (maxMag < 1e-4) return [];

  // Non-maximum suppression
  const nms = new Float32Array(n);
  const nonZero = [];
  for (let y = 2; y < height - 2; ++y) {
    for (let x = 2; x < width - 2; ++x) {
      const i = y * width + x;
      const m = mag[i];
      if (m < 0.04 * maxMag) continue;
      let a = 0, b = 0;
      if (dir[i] === 0) { a = mag[i - 1]; b = mag[i + 1]; }
      else if (dir[i] === 1) { a = mag[i - width - 1]; b = mag[i + width + 1]; }
      else if (dir[i] === 2) { a = mag[i - width]; b = mag[i + width]; }
      else { a = mag[i - width + 1]; b = mag[i + width - 1]; }
      if (m >= a && m >= b) {
        nms[i] = m;
        nonZero.push(m);
      }
    }
  }
  if (!nonZero.length) return [];
  nonZero.sort((a, b) => a - b);
  const hi = nonZero[Math.floor(nonZero.length * 0.72)];
  const lo = hi * 0.42;

  // Hysteresis edge map
  const edge = new Uint8Array(n);
  const stack = [];
  for (let i = 0; i < n; ++i) {
    if (nms[i] >= hi) { edge[i] = 2; stack.push(i); }
    else if (nms[i] >= lo) edge[i] = 1;
  }
  const N8 = [-width - 1, -width, -width + 1, -1, 1, width - 1, width, width + 1];
  while (stack.length) {
    const idx = stack.pop();
    for (const d of N8) {
      const j = idx + d;
      if (j >= 0 && j < n && edge[j] === 1) { edge[j] = 2; stack.push(j); }
    }
  }

  // Trace connected edge chains (extending in both directions from each seed).
  const visited = new Uint8Array(n);
  const raw = [];
  const DX = [-1, 0, 1, -1, 1, -1, 0, 1];
  const DY = [-1, -1, -1, 0, 0, 1, 1, 1];
  const scale = 1.72 / Math.max(width, height);

  function walk(startX, startY) {
    const chain = [];
    let cx = startX, cy = startY, prevDx = 0, prevDy = 0;
    while (true) {
      let bestK = -1, bestScore = -Infinity;
      for (let k = 0; k < 8; ++k) {
        const nx = cx + DX[k], ny = cy + DY[k];
        if (nx < 1 || nx >= width - 1 || ny < 1 || ny >= height - 1) continue;
        const ni = ny * width + nx;
        if (edge[ni] !== 2 || visited[ni]) continue;
        const align = prevDx || prevDy ? (DX[k] * prevDx + DY[k] * prevDy) : 0;
        const score = align * 2 + nms[ni];
        if (score > bestScore) { bestScore = score; bestK = k; }
      }
      if (bestK < 0) break;
      prevDx = DX[bestK]; prevDy = DY[bestK];
      cx += prevDx; cy += prevDy;
      visited[cy * width + cx] = 1;
      chain.push([(cx - width * 0.5) * scale, (height * 0.5 - cy) * scale]);
    }
    return chain;
  }

  for (let y = 2; y < height - 2; ++y) {
    for (let x = 2; x < width - 2; ++x) {
      const i = y * width + x;
      if (edge[i] !== 2 || visited[i]) continue;
      visited[i] = 1;
      const seedPt = [(x - width * 0.5) * scale, (height * 0.5 - y) * scale];
      const fwd = walk(x, y);
      const bwd = walk(x, y);
      const full = [...bwd.reverse(), seedPt, ...fwd];
      if (full.length >= 4) raw.push(full);
    }
  }
  return normalizeStrokes(raw, { eps: 0.016, maxStrokes, minLen: 0.045 });
}
