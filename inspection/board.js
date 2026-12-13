// The circuit board's top face as a canvas texture: solder mask, copper
// traces and vias, pads, small passive parts, silkscreen and a data matrix
// code. Fine detail, so that motion blur shows in the camera images. Drawn
// from a fixed seed, the same board every time.
import * as THREE from 'three';
import { BOARD, PARTS } from './cell.js';

const PX_PER_M = 13650;   // 0.073 mm per texel

export function createBoardTexture() {
  const [bx, by] = BOARD.size;
  const W = Math.round(bx * PX_PER_M), H = Math.round(by * PX_PER_M);
  const c = document.createElement('canvas');
  c.width = W;
  c.height = H;
  const g = c.getContext('2d');
  let seed = 7;
  const rnd = () => ((seed = (seed * 16807) % 2147483647) - 1) / 2147483646;
  // Board coordinates (m, from the centre, y up) to canvas pixels.
  const X = (x) => (x + bx / 2) * PX_PER_M;
  const Y = (y) => (by / 2 - y) * PX_PER_M;
  const mm = (v) => v * PX_PER_M / 1000;

  // Keep-out areas: the parts and a margin around them.
  const keep = PARTS.map((p) => {
    const [sx, sy] = p.size ?? [2 * p.r, 2 * p.r];
    return [p.at[0] - sx / 2 - 0.003, p.at[1] - sy / 2 - 0.003, p.at[0] + sx / 2 + 0.003, p.at[1] + sy / 2 + 0.003];
  });
  const free = (x, y, r = 0) => Math.abs(x) < bx / 2 - 0.006 - r && Math.abs(y) < by / 2 - 0.006 - r &&
    !keep.some(([x0, y0, x1, y1]) => x > x0 - r && x < x1 + r && y > y0 - r && y < y1 + r);

  // Solder mask.
  g.fillStyle = '#08482a';
  g.fillRect(0, 0, W, H);

  // Copper under the mask: traces (45-degree routing) and vias.
  g.lineCap = 'round';
  g.lineJoin = 'round';
  for (let i = 0; i < 260; ++i) {
    let x = (rnd() - 0.5) * (bx - 0.012), y = (rnd() - 0.5) * (by - 0.012);
    g.strokeStyle = rnd() < 0.85 ? '#156638' : '#1d7643';
    g.lineWidth = mm(rnd() < 0.8 ? 0.2 : 0.5);
    g.beginPath();
    g.moveTo(X(x), Y(y));
    const segs = 2 + Math.floor(rnd() * 4);
    for (let k = 0; k < segs; ++k) {
      const len = 0.004 + rnd() * 0.03;
      const dir = Math.floor(rnd() * 8) * Math.PI / 4;
      x = Math.max(-bx / 2 + 0.006, Math.min(bx / 2 - 0.006, x + len * Math.cos(dir)));
      y = Math.max(-by / 2 + 0.006, Math.min(by / 2 - 0.006, y + len * Math.sin(dir)));
      g.lineTo(X(x), Y(y));
    }
    g.stroke();
    if (rnd() < 0.7) via(x, y);
  }
  // Parallel bus traces between the chips.
  for (let k = 0; k < 14; ++k) {
    g.strokeStyle = '#156638';
    g.lineWidth = mm(0.18);
    g.beginPath();
    const y0 = -0.02 + k * 0.0009;
    g.moveTo(X(0.012), Y(y0));
    g.lineTo(X(0.03), Y(y0));
    g.lineTo(X(0.04), Y(y0 + 0.03));
    g.lineTo(X(0.047), Y(y0 + 0.03));
    g.stroke();
  }
  function via(x, y) {
    g.fillStyle = '#c9a646';
    g.beginPath();
    g.arc(X(x), Y(y), mm(0.35), 0, 2 * Math.PI);
    g.fill();
    g.fillStyle = '#1a1a14';
    g.beginPath();
    g.arc(X(x), Y(y), mm(0.15), 0, 2 * Math.PI);
    g.fill();
  }

  // Pads and silkscreen outlines under the parts.
  const gold = '#d6b04a', silk = '#eef0ea';
  g.font = `600 ${mm(1.6)}px ui-monospace, monospace`;
  g.textBaseline = 'middle';
  for (const p of PARTS) {
    const [sx, sy] = p.size ?? [2 * p.r, 2 * p.r];
    const [x, y] = p.at;
    g.fillStyle = gold;
    if (p.kind === 'header') {
      for (let i = 0; i < 20; ++i)
        for (const r of [-0.5, 0.5]) {
          g.beginPath();
          g.arc(X(x + r * 0.00254), Y(y + (i - 9.5) * sy / 20), mm(0.85), 0, 2 * Math.PI);
          g.fill();
        }
    } else if (p.kind === 'qfp') {
      for (let i = 0; i < 25; ++i) {
        const u = (i - 12) * 0.0008;
        g.fillRect(X(x + sx / 2 + 0.0002), Y(y + u) - mm(0.2), mm(1.8), mm(0.4));
        g.fillRect(X(x - sx / 2 - 0.002), Y(y + u) - mm(0.2), mm(1.8), mm(0.4));
        g.fillRect(X(x + u) - mm(0.2), Y(y + sy / 2 + 0.002), mm(0.4), mm(1.8));
        g.fillRect(X(x + u) - mm(0.2), Y(y - sy / 2 - 0.0002), mm(0.4), mm(1.8));
      }
    } else if (p.kind === 'soic') {
      for (let i = 0; i < 8; ++i) {
        const u = (i - 3.5) * 0.00127;
        g.fillRect(X(x + sx / 2), Y(y + u) - mm(0.3), mm(1.6), mm(0.6));
        g.fillRect(X(x - sx / 2) - mm(1.6), Y(y + u) - mm(0.3), mm(1.6), mm(0.6));
      }
    } else if (p.kind === 'cap') {
      g.strokeStyle = silk;
      g.lineWidth = mm(0.15);
      g.beginPath();
      g.arc(X(x), Y(y), mm(1000 * p.r + 0.6), 0, 2 * Math.PI);
      g.stroke();
      g.fillText('+', X(x - p.r - 0.0016), Y(y + p.r));
    } else {
      g.fillRect(X(x - sx / 2) - mm(0.4), Y(y + sy / 2) - mm(0.4), mm(1000 * sx + 0.8), mm(1000 * sy + 0.8));
      g.fillStyle = '#08482a';
      g.fillRect(X(x - sx / 2) + mm(0.5), Y(y + sy / 2) + mm(0.5), mm(1000 * sx - 1), mm(1000 * sy - 1));
    }
    // Outline and designator.
    g.strokeStyle = silk;
    g.lineWidth = mm(0.15);
    if (p.kind !== 'cap') g.strokeRect(X(x - sx / 2) - mm(1.2), Y(y + sy / 2) - mm(1.2), mm(1000 * sx + 2.4), mm(1000 * sy + 2.4));
    g.fillStyle = silk;
    g.fillText(p.name, X(x - sx / 2) - mm(1.2), Y(y + sy / 2) - mm(2.4));
  }

  // Small passives (0603 and 0402 resistors and capacitors) with their pads,
  // values and designators.
  g.font = `600 ${mm(0.7)}px ui-monospace, monospace`;
  let r = 1, cc = 1;
  for (let i = 0; i < 900 && r + cc < 230; ++i) {
    const x = (rnd() - 0.5) * bx, y = (rnd() - 0.5) * by;
    if (!free(x, y, 0.0025)) continue;
    keep.push([x - 0.0022, y - 0.0016, x + 0.0022, y + 0.0016]);
    const big = rnd() < 0.6, res = rnd() < 0.55;
    const L = big ? 1.6 : 1.0, Wd = big ? 0.8 : 0.5;
    const vert = rnd() < 0.4;
    g.save();
    g.translate(X(x), Y(y));
    if (vert) g.rotate(Math.PI / 2);
    g.fillStyle = gold;
    g.fillRect(-mm(L / 2 + 0.35), -mm(Wd / 2 + 0.1), mm(0.55), mm(Wd + 0.2));
    g.fillRect(mm(L / 2 - 0.2), -mm(Wd / 2 + 0.1), mm(0.55), mm(Wd + 0.2));
    g.fillStyle = res ? '#151515' : '#b9a27a';
    g.fillRect(-mm(L / 2 - 0.2), -mm(Wd / 2), mm(L - 0.4), mm(Wd));
    g.fillStyle = '#d9dce0';
    g.fillRect(-mm(L / 2), -mm(Wd / 2), mm(0.22), mm(Wd));
    g.fillRect(mm(L / 2 - 0.22), -mm(Wd / 2), mm(0.22), mm(Wd));
    if (res && big) {
      g.fillStyle = '#e8e8e8';
      g.textAlign = 'center';
      g.fillText(['103', '472', '220', '1R0', '4K7', '330'][Math.floor(rnd() * 6)], 0, 0);
    }
    g.restore();
    g.fillStyle = silk;
    g.textAlign = 'left';
    g.fillText(res ? `R${r++}` : `C${3 + cc++}`, X(x) + mm(vert ? 0.9 : -0.9), Y(y) + mm(vert ? 0 : -1.4));
  }

  // Fiducials and mounting holes in the corners.
  for (const [sx, sy] of [[-1, 1], [1, -1], [-1, -1]]) {
    const x = sx * (bx / 2 - 0.01), y = sy * (by / 2 - 0.01);
    g.fillStyle = '#0b3f25';
    g.beginPath();
    g.arc(X(x), Y(y), mm(1.5), 0, 2 * Math.PI);
    g.fill();
    g.fillStyle = gold;
    g.beginPath();
    g.arc(X(x), Y(y), mm(0.5), 0, 2 * Math.PI);
    g.fill();
  }
  for (const [sx, sy] of [[-1, 1], [1, 1], [1, -1], [-1, -1]]) {
    const x = sx * (bx / 2 - 0.0045), y = sy * (by / 2 - 0.0045);
    g.fillStyle = gold;
    g.beginPath();
    g.arc(X(x), Y(y), mm(3), 0, 2 * Math.PI);
    g.fill();
    g.fillStyle = '#1b1b18';
    g.beginPath();
    g.arc(X(x), Y(y), mm(1.6), 0, 2 * Math.PI);
    g.fill();
  }

  // Silkscreen: title, revision, a millimetre scale and a data matrix code.
  g.fillStyle = silk;
  g.textAlign = 'left';
  g.font = `700 ${mm(3)}px system-ui, sans-serif`;
  g.fillText('vegam  fly-by inspection', X(-0.13), Y(-0.088));
  g.font = `600 ${mm(1.4)}px ui-monospace, monospace`;
  g.fillText('REV B   2026-48   SN 004182', X(-0.13), Y(-0.0935));
  g.lineWidth = mm(0.12);
  g.strokeStyle = silk;
  const sx0 = X(-0.095), sy0 = Y(0.093);
  g.beginPath();
  g.moveTo(sx0, sy0);
  g.lineTo(sx0 + mm(40), sy0);
  for (let i = 0; i <= 40; ++i) {
    g.moveTo(sx0 + mm(i), sy0);
    g.lineTo(sx0 + mm(i), sy0 + mm(i % 10 === 0 ? 1.6 : i % 5 === 0 ? 1.1 : 0.7));
  }
  g.stroke();
  g.font = `600 ${mm(1.1)}px ui-monospace, monospace`;
  for (let i = 0; i <= 40; i += 10) g.fillText(String(i), sx0 + mm(i) - mm(0.4), sy0 + mm(2.6));
  const dm = [0.03, 0.074], cells = 18, cell = mm(0.33);
  g.fillStyle = silk;
  for (let i = 0; i < cells; ++i)
    for (let j = 0; j < cells; ++j) {
      const edge = i === 0 || j === cells - 1 || (j === 0 && i % 2 === 0) || (i === cells - 1 && j % 2 === 1);
      if (edge || (i > 0 && j < cells - 1 && rnd() < 0.5)) g.fillRect(X(dm[0]) + i * cell, Y(dm[1]) + j * cell, cell, cell);
    }

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}
