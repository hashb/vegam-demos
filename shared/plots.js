// Shared uPlot chart helper and track scrubber for consistent, interactive
// telemetry plots across the demos.
import uPlot from 'uplot';

export function cssVar(name) {
  return getComputedStyle(document.body).getPropertyValue(name).trim();
}

function niceNumber(v) {
  if (v === 0) return '0';
  const abs = Math.abs(v);
  if (abs >= 100) return String(Math.round(v));
  if (abs >= 10) return String(+v.toFixed(1));
  if (abs >= 1) return String(+v.toFixed(2));
  return String(+v.toFixed(3));
}

export function createChart(el, {
  height = 152,
  series,
  yRange,
  yFormat = (v) => niceNumber(v),
  ySize = 44,
  ySpace = 26,
  xFormat = (v) => niceNumber(v) + 's',
  decorate = null,
  onSeek = null,
  tipFormat = null,
}) {
  el.classList.add('plot-wrap');
  let colors = {
    grid: cssVar('--grid'),
    axis: cssVar('--muted'),
    limit: cssVar('--limit'),
    error: cssVar('--error'),
  };

  let dataRef = null;
  let durationRef = 0;

  const axisBase = () => ({
    stroke: () => colors.axis,
    font: '11px system-ui',
    grid: { stroke: () => colors.grid, width: 1 },
    ticks: { show: false },
  });

  const u = new uPlot({
    width: Math.max(180, el.clientWidth || 320),
    height,
    padding: [8, 12, 0, 0],
    cursor: { show: false },
    legend: { show: false },
    select: { show: false },
    scales: {
      x: { time: false },
      y: { range: yRange || ((_, lo, hi) => [0, Math.max(1e-6, hi * 1.1)]) },
    },
    axes: [
      { ...axisBase(), size: 22, space: 48, values: (_, vals) => vals.map(xFormat) },
      { ...axisBase(), size: ySize, space: ySpace, values: (_, vals) => vals.map(yFormat) },
    ],
    series: [
      {},
      ...series.map((s) => ({
        label: s.label,
        stroke: typeof s.stroke === 'function' ? s.stroke : () => cssVar(s.stroke),
        width: s.width ?? 1.6,
        dash: s.dash,
        points: { show: false },
        spanGaps: s.spanGaps ?? false,
      })),
    ],
    hooks: {
      drawClear: [
        (inst) => {
          if (decorate) decorate(inst, colors);
        },
      ],
    },
  }, [[0, 1], ...series.map(() => [null, null])], el);

  const cursor = document.createElement('div');
  cursor.className = 'cursor';
  cursor.hidden = true;
  u.over.append(cursor);

  const tip = document.createElement('div');
  tip.className = 'plot-tip';
  tip.hidden = true;
  u.over.append(tip);

  function timeFromClientX(clientX) {
    const rect = u.over.getBoundingClientRect();
    const px = Math.max(0, Math.min(rect.width, clientX - rect.left));
    const val = u.posToVal(px, 'x');
    if (!Number.isFinite(val)) return 0;
    return Math.max(0, Math.min(durationRef || val, val));
  }

  let dragging = false;
  u.over.addEventListener('pointerdown', (e) => {
    if (!onSeek || !dataRef) return;
    dragging = true;
    u.over.setPointerCapture(e.pointerId);
    onSeek(timeFromClientX(e.clientX));
  });
  u.over.addEventListener('pointermove', (e) => {
    if (!dataRef) return;
    const t = timeFromClientX(e.clientX);
    if (dragging && onSeek) onSeek(t);
    if (tipFormat) {
      const html = tipFormat(t);
      if (html) {
        tip.innerHTML = html;
        tip.hidden = false;
        const rect = u.over.getBoundingClientRect();
        const x = e.clientX - rect.left;
        const flip = x > rect.width * 0.58;
        tip.style.left = flip ? 'auto' : Math.min(rect.width - 12, x + 10) + 'px';
        tip.style.right = flip ? Math.max(4, rect.width - x + 10) + 'px' : 'auto';
      } else {
        tip.hidden = true;
      }
    }
  });
  u.over.addEventListener('pointerup', (e) => {
    if (dragging) {
      dragging = false;
      u.over.releasePointerCapture(e.pointerId);
    }
  });
  u.over.addEventListener('pointerleave', () => {
    tip.hidden = true;
  });

  function resize() {
    const w = Math.floor(el.clientWidth);
    if (w > 40) u.setSize({ width: w, height });
  }
  const ro = new ResizeObserver(resize);
  ro.observe(el);

  const onTheme = () => {
    colors = {
      grid: cssVar('--grid'),
      axis: cssVar('--muted'),
      limit: cssVar('--limit'),
      error: cssVar('--error'),
    };
    u.redraw(false, true);
  };
  window.addEventListener('themechange', onTheme);

  return {
    u,
    setData(columns, duration) {
      dataRef = columns;
      durationRef = duration ?? (columns[0]?.length ? columns[0][columns[0].length - 1] : 0);
      u.setData(columns);
    },
    setTime(t) {
      if (!dataRef || t == null || !Number.isFinite(t)) {
        cursor.hidden = true;
        return;
      }
      cursor.hidden = false;
      const x = u.valToPos(t, 'x');
      cursor.style.left = Math.max(0, Math.min(u.over.clientWidth, x)) + 'px';
    },
    redraw() {
      u.redraw(false, true);
    },
    destroy() {
      ro.disconnect();
      window.removeEventListener('themechange', onTheme);
      u.destroy();
    },
  };
}

// Helper to draw shaded vertical bands, vertical lines, and a horizontal dashed
// limit line (optionally with faint red danger shading above it).
export function drawOverlays(u, { bands = [], vlines = [], limit = null, overShade = false, colors }) {
  const { ctx, bbox: { left, top, width, height } } = u;
  ctx.save();
  ctx.beginPath();
  ctx.rect(left, top, width, height);
  ctx.clip();

  for (const b of bands) {
    const x0 = u.valToPos(b.from, 'x', true);
    const x1 = u.valToPos(b.to, 'x', true);
    ctx.fillStyle = b.color;
    ctx.fillRect(x0, top, Math.max(1, x1 - x0), height);
  }

  if (limit != null && Number.isFinite(limit.value)) {
    const y = u.valToPos(limit.value, 'y', true);
    if (overShade && y > top) {
      ctx.fillStyle = (colors?.error || cssVar('--error')) + '14';
      ctx.fillRect(left, top, width, Math.min(height, y - top));
    }
    ctx.strokeStyle = limit.color || colors?.limit || cssVar('--limit');
    ctx.setLineDash(limit.dash || [5, 4]);
    ctx.lineWidth = (limit.width || 1.1) * devicePixelRatio;
    ctx.beginPath();
    ctx.moveTo(left, y);
    ctx.lineTo(left + width, y);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  for (const l of vlines) {
    if (l.at == null || !Number.isFinite(l.at)) continue;
    const x = u.valToPos(l.at, 'x', true);
    ctx.strokeStyle = l.color;
    ctx.lineWidth = (l.width || 1.5) * devicePixelRatio;
    if (l.dash) ctx.setLineDash(l.dash);
    ctx.beginPath();
    ctx.moveTo(x, top);
    ctx.lineTo(x, top + height);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  ctx.restore();
}

// Bind click + drag scrubbing on a .track element.
export function bindTrack(track, getDuration, onSeek) {
  let dragging = false;
  const seekAt = (clientX) => {
    const d = getDuration();
    if (!d) return;
    const r = track.getBoundingClientRect();
    const frac = Math.max(0, Math.min(1, (clientX - r.left) / r.width));
    onSeek(frac * d);
  };
  track.addEventListener('pointerdown', (e) => {
    dragging = true;
    track.setPointerCapture(e.pointerId);
    seekAt(e.clientX);
  });
  track.addEventListener('pointermove', (e) => {
    if (dragging) seekAt(e.clientX);
  });
  track.addEventListener('pointerup', (e) => {
    if (dragging) {
      dragging = false;
      track.releasePointerCapture(e.pointerId);
    }
  });
}

// Binary search nearest sample index for a monotonically increasing time array.
export function sampleIndexAt(times, t) {
  const n = times.length;
  if (n <= 1 || t <= times[0]) return 0;
  if (t >= times[n - 1]) return n - 1;
  let lo = 0, hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) lo = mid;
    else hi = mid;
  }
  return (t - times[lo] <= times[hi] - t) ? lo : hi;
}
