// Plots of the active plan: the speed along the seam against the target,
// and how close each limit is. uPlot paints on canvas, so theme colors are
// read from CSS variables when the theme changes.
import uPlot from 'uplot';

const $ = (id) => document.getElementById(id);
export const LIMIT_NAMES = {
  travel: 'Travel cap', torchJerk: 'Torch jerk', velocity: 'Joint speed', acceleration: 'Joint accel.', jerk: 'Joint jerk',
};

function palette() {
  const style = getComputedStyle(document.body);
  const get = (name) => style.getPropertyValue('--' + name).trim();
  return {
    series: get('series'), grid: get('grid'), axis: get('muted'), limit: get('limit'), arc: get('arc'),
    limits: { travel: get('series'), torchJerk: get('preview'), velocity: get('return'), acceleration: get('release'), jerk: get('limit') },
  };
}

export function createPlots(onSeek) {
  let colors = palette();
  let data = null;  // { x, travel, speed, ratio: {...}, arcs: [[on, off]], target }
  const axis = () => ({
    stroke: colors.axis, font: '11px system-ui', grid: { stroke: colors.grid, width: 1 }, ticks: { show: false },
  });

  // Arc-on bands and the target line.
  const decorate = (target) => (u) => {
    if (!data) return;
    const { ctx, bbox: { left, top, width, height } } = u;
    ctx.save();
    ctx.beginPath();
    ctx.rect(left, top, width, height);
    ctx.clip();
    ctx.fillStyle = colors.arc + '1f';
    for (const [a, b] of data.arcs) {
      const x0 = u.valToPos(a, 'x', true), x1 = u.valToPos(b, 'x', true);
      ctx.fillRect(x0, top, x1 - x0, height);
    }
    const y = u.valToPos(target(), 'y', true);
    ctx.strokeStyle = colors.limit;
    ctx.setLineDash([5, 4]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(left, y);
    ctx.lineTo(left + width, y);
    ctx.stroke();
    ctx.restore();
  };

  function chart(el, series, height, yRange, yValues, target) {
    const u = new uPlot({
      width: Math.max(200, el.clientWidth), height, padding: [10, 12, 0, 0],
      cursor: { show: false }, legend: { show: false }, select: { show: false },
      scales: { x: { time: false }, y: { range: yRange } },
      axes: [{ ...axis(), size: 24, space: 50, values: (_, v) => v.map((x) => x + 's') },
        { ...axis(), size: 42, space: 26, values: yValues }],
      series: [{}, ...series.map((s) => ({ ...s, points: { show: false }, spanGaps: false }))],
      hooks: { drawClear: [decorate(target)] },
    }, [[0, 1], ...series.map(() => [null, null])], el);
    const cursor = document.createElement('div');
    cursor.className = 'cursor';
    u.over.append(cursor);
    if (onSeek) {
      let down = false;
      const seekAt = (clientX) => {
        if (!data) return;
        const r = u.over.getBoundingClientRect();
        const val = u.posToVal(Math.max(0, Math.min(r.width, clientX - r.left)), 'x');
        if (Number.isFinite(val)) onSeek(Math.max(0, Math.min(data.x.at(-1), val)));
      };
      u.over.addEventListener('pointerdown', (e) => { down = true; u.over.setPointerCapture(e.pointerId); seekAt(e.clientX); });
      u.over.addEventListener('pointermove', (e) => { if (down) seekAt(e.clientX); });
      u.over.addEventListener('pointerup', (e) => { if (down) { down = false; u.over.releasePointerCapture(e.pointerId); } });
    }
    return { u, cursor, el };
  }

  const speed = chart($('plot-speed'), [
    { label: 'TCP speed', stroke: () => colors.axis + '70', width: 1 },
    { label: 'Along the seam', stroke: () => colors.series, width: 1.6 },
  ], 170, (_, lo, hi) => [0, data ? Math.max(data.target * 1.5, Math.min(hi, data.target * 3)) : 20],
  (_, v) => v.map((x) => x + ''), () => (data ? data.target : 0));
  const keys = Object.keys(LIMIT_NAMES);
  const limits = chart($('plot-limits'), keys.map((k) => ({
    label: LIMIT_NAMES[k], stroke: () => colors.limits[k], width: k === 'travel' ? 1.8 : 1.2,
  })), 170, () => [0, 1.15], (_, v) => v.map((x) => Math.round(x * 100) + '%'), () => 1);

  function legend() {
    const el = $('limit-legend');
    el.innerHTML = '';
    for (const k of keys) {
      const s = document.createElement('span');
      s.className = 'key' + (data?.binding === k ? ' binding' : '');
      s.style.setProperty('--key', colors.limits[k]);
      s.textContent = LIMIT_NAMES[k];
      el.append(s);
    }
  }

  function redraw() {
    if (data) {
      speed.u.setData([data.x, data.speed, data.travel]);
      limits.u.setData([data.x, ...keys.map((k) => data.ratio[k])]);
    }
    legend();
  }

  function resize() {
    for (const c of [speed, limits]) c.u.setSize({ width: Math.max(200, c.el.clientWidth), height: c.u.height });
  }
  new ResizeObserver(resize).observe($('plots'));
  window.addEventListener('themechange', () => {
    colors = palette();
    for (const p of [speed.u, limits.u]) {
      for (const a of p.axes) { a.stroke = () => colors.axis; a.grid.stroke = () => colors.grid; }
      p.redraw(false, true);
    }
    legend();
  });
  legend();

  return {
    set(d) {
      data = d;
      redraw();
    },
    setTime(t) {
      for (const c of [speed, limits]) {
        c.cursor.hidden = !data;
        if (data) c.cursor.style.left = c.u.valToPos(t, 'x') + 'px';
      }
    },
  };
}
