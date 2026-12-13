// Plots of the active plan: the motion blur the camera would see (the pixel
// speed of the nearest capture's targets times the exposure) against the
// allowed blur, and how close each limit is. uPlot paints on canvas, so
// theme colors are read from CSS variables when the theme changes.
import uPlot from 'uplot';

const $ = (id) => document.getElementById(id);
export const LIMIT_NAMES = {
  image: 'Pixel speed', cap: 'Speed cap', velocity: 'Joint speed', acceleration: 'Joint accel.', jerk: 'Joint jerk', camera: 'Camera accel.',
};

function palette() {
  const style = getComputedStyle(document.body);
  const get = (name) => style.getPropertyValue('--' + name).trim();
  return {
    series: get('series'), grid: get('grid'), axis: get('muted'), limit: get('limit'), window: get('window'),
    sharp: get('sharp'), blurred: get('blurred'),
    limits: { image: get('series-vegam'), cap: get('tool'), velocity: get('return'), acceleration: get('release'), jerk: get('limit'), camera: get('preview') },
  };
}

export function createPlots(onSeek) {
  let colors = palette();
  let data = null;  // { x, blurIn, blurOut, ratio: {...}, windows: [[t0, t1]], shots: [[t, blur]], allowed, binding }
  const axis = () => ({
    stroke: colors.axis, font: '11px system-ui', grid: { stroke: colors.grid, width: 1 }, ticks: { show: false },
  });

  // Capture windows, the limit line and, on the blur plot, the triggers.
  const decorate = (target, triggers) => (u) => {
    if (!data) return;
    const { ctx, bbox: { left, top, width, height } } = u;
    ctx.save();
    ctx.beginPath();
    ctx.rect(left, top, width, height);
    ctx.clip();
    ctx.fillStyle = colors.window + '24';
    for (const [a, b] of data.windows) {
      const x0 = u.valToPos(a, 'x', true), x1 = u.valToPos(b, 'x', true);
      ctx.fillRect(x0, top, Math.max(1, x1 - x0), height);
    }
    const y = u.valToPos(target(), 'y', true);
    ctx.strokeStyle = colors.limit;
    ctx.setLineDash([5, 4]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(left, y);
    ctx.lineTo(left + width, y);
    ctx.stroke();
    ctx.setLineDash([]);
    if (triggers) {
      const r = 3.5 * devicePixelRatio;
      for (const [t, v] of data.shots) {
        const x = u.valToPos(t, 'x', true), yv = u.valToPos(Math.min(v, u.scales.y.max), 'y', true);
        ctx.fillStyle = v > data.allowed * 1.005 ? colors.blurred : colors.sharp;
        ctx.beginPath();
        ctx.arc(x, yv, r, 0, 2 * Math.PI);
        ctx.fill();
      }
    }
    ctx.restore();
  };

  function chart(el, series, height, yRange, yValues, target, triggers = false) {
    const u = new uPlot({
      width: Math.max(200, el.clientWidth), height, padding: [10, 12, 0, 0],
      cursor: { show: false }, legend: { show: false }, select: { show: false },
      scales: { x: { time: false }, y: { range: yRange } },
      axes: [{ ...axis(), size: 24, space: 50, values: (_, v) => v.map((x) => x + 's') },
        { ...axis(), size: 42, space: 26, values: yValues }],
      series: [{}, ...series.map((s) => ({ ...s, points: { show: false }, spanGaps: false }))],
      hooks: { drawClear: [decorate(target, triggers)] },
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

  const blur = chart($('plot-blur'), [
    { label: 'Between captures', stroke: () => colors.axis + '80', width: 1 },
    { label: 'Capture windows', stroke: () => colors.series, width: 1.6 },
  ], 170, () => [0, data ? data.allowed * 3 : 3],
  (_, v) => v.map((x) => +x.toFixed(2) + ''), () => (data ? data.allowed : 1), true);
  const keys = Object.keys(LIMIT_NAMES);
  const limits = chart($('plot-limits'), keys.map((k) => ({
    label: LIMIT_NAMES[k], stroke: () => colors.limits[k], width: k === 'image' || k === 'cap' ? 1.7 : 1.1,
  })), 170, () => [0, 2], (_, v) => v.map((x) => Math.round(x * 100) + '%'), () => 1);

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
      blur.u.setData([data.x, data.blurOut, data.blurIn]);
      limits.u.setData([data.x, ...keys.map((k) => data.ratio[k])]);
    }
    legend();
  }

  function resize() {
    for (const c of [blur, limits]) c.u.setSize({ width: Math.max(200, c.el.clientWidth), height: c.u.height });
  }
  new ResizeObserver(resize).observe($('plots'));
  window.addEventListener('themechange', () => {
    colors = palette();
    for (const p of [blur.u, limits.u]) {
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
      for (const c of [blur, limits]) {
        c.cursor.hidden = !data;
        if (data) c.cursor.style.left = c.u.valToPos(t, 'x') + 'px';
      }
    },
  };
}
