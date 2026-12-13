// Plots: joint torque and grip load over the current cycle, and cases per
// minute against case mass. uPlot paints on canvas, so theme colors are read
// from CSS variables when the theme changes.
import uPlot from 'uplot';

const $ = (id) => document.getElementById(id);
const JOINTS = ['Base', 'Shoulder', 'Elbow', 'Wrist 1', 'Wrist 2', 'Wrist 3'];

function palette() {
  const style = getComputedStyle(document.body);
  const get = (name) => style.getPropertyValue('--' + name).trim();
  return {
    joints: get('joints').split(/\s+/), grid: get('grid'), axis: get('muted'), limit: get('limit'),
    error: get('error'), pull: get('series-vegam'), shear: get('return'),
    torque: get('series-vegam'), fixed: get('fixed'), max: get('series-toppra'), place: get('release'),
  };
}

export function createPlots() {
  let colors = palette();
  let cycle = null;  // { x, torque[6][], pull[], shear[], tPlace, tDrop, joint }
  const axis = () => ({
    stroke: colors.axis, font: '11px system-ui', grid: { stroke: colors.grid, width: 1 }, ticks: { show: false },
  });

  // Over-limit band and the place and drop markers.
  function decorate(u) {
    const { ctx, bbox: { left, top, width, height } } = u;
    const y1 = u.valToPos(1, 'y', true);
    ctx.save();
    ctx.beginPath();
    ctx.rect(left, top, width, height);
    ctx.clip();
    ctx.fillStyle = colors.error + '14';
    ctx.fillRect(left, top, width, y1 - top);
    ctx.strokeStyle = colors.limit;
    ctx.setLineDash([5, 4]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(left, y1);
    ctx.lineTo(left + width, y1);
    ctx.stroke();
    ctx.setLineDash([]);
    if (cycle) {
      const mark = (t, color) => {
        if (t == null) return;
        const x = u.valToPos(t, 'x', true);
        ctx.fillStyle = color;
        ctx.fillRect(x - 1, top, 2, height);
      };
      mark(cycle.tPlace, colors.place);
      mark(cycle.tDrop, colors.error);
    }
    ctx.restore();
  }

  function chart(el, series, height) {
    const u = new uPlot({
      width: Math.max(200, el.clientWidth), height, padding: [10, 12, 0, 0],
      cursor: { show: false }, legend: { show: false }, select: { show: false },
      scales: { x: { time: false }, y: { range: (_, lo, hi) => [0, Math.max(1.15, hi * 1.05)] } },
      axes: [{ ...axis(), size: 24, space: 50, values: (_, v) => v.map((x) => x + 's') },
        { ...axis(), size: 42, space: 28, values: (_, v) => v.map((x) => Math.round(x * 100) + '%') }],
      series: [{}, ...series.map((s) => ({ ...s, points: { show: false } }))],
      hooks: { drawClear: [decorate] },
    }, [[0, 1], ...series.map(() => [null, null])], el);
    const cursor = document.createElement('div');
    cursor.className = 'cursor';
    u.over.append(cursor);
    return { u, cursor, el };
  }

  const torque = chart($('plot-torque'), JOINTS.map((label, j) => ({ label, stroke: () => colors.joints[j], width: 1.3 })), 170);
  const grip = chart($('plot-grip'), [
    { label: 'Pull', stroke: () => colors.pull, width: 1.5 },
    { label: 'Shear', stroke: () => colors.shear, width: 1.5 },
  ], 140);

  // Cases per minute against mass.
  const massEl = $('mass-plot');
  let mass = { m: [], torque: [], fixed: null, current: null };
  const massPlot = new uPlot({
    width: Math.max(200, massEl.clientWidth), height: 120, padding: [8, 8, 0, 0],
    cursor: { show: false }, legend: { show: false }, select: { show: false },
    scales: { x: { time: false }, y: { range: (_, lo, hi) => [0, Math.max(5, Math.ceil(hi / 5) * 5 + 2)] } },
    axes: [{ ...axis(), size: 22, space: 40, values: (_, v) => v.map((x) => x + ' kg') },
      { ...axis(), size: 30, space: 18 }],
    series: [{},
      { label: 'Torque + grip', stroke: () => colors.torque, width: 2, points: { show: true, size: 4 } },
      { label: 'Fixed', stroke: () => colors.fixed, width: 1.5, dash: [5, 4], points: { show: false } }],
    hooks: {
      draw: [(u) => {
        if (mass.current == null) return;
        const { ctx, bbox: { top, height } } = u;
        const x = u.valToPos(mass.current, 'x', true);
        ctx.fillStyle = colors.axis + '55';
        ctx.fillRect(x - 0.5, top, 1, height);
      }],
    },
  }, [[1, 9], [null, null], [null, null]], massEl);

  function legend() {
    const el = $('legend');
    el.innerHTML = '';
    JOINTS.forEach((name, j) => {
      const s = document.createElement('span');
      s.className = 'key' + (cycle && cycle.joint === j ? ' binding' : '');
      s.style.setProperty('--key', colors.joints[j]);
      const peak = cycle ? Math.max(...cycle.torque[j]) : null;
      s.textContent = peak == null ? name : `${name} ${Math.round(peak * 100)}%`;
      if (cycle && cycle.joint === j) s.title = 'Binding joint: the highest torque of the cycle';
      el.append(s);
    });
  }

  function redraw() {
    if (cycle) {
      torque.u.series.forEach((s, i) => { if (i) s.width = cycle.joint === i - 1 ? 2.6 : 1.2; });
      torque.u.setData([cycle.x, ...cycle.torque]);
      grip.u.setData([cycle.x, cycle.pull, cycle.shear]);
    }
    legend();
  }

  function resize() {
    for (const c of [torque, grip]) c.u.setSize({ width: Math.max(200, c.el.clientWidth), height: c.u.height });
    massPlot.setSize({ width: Math.max(200, massEl.clientWidth), height: 120 });
  }
  new ResizeObserver(resize).observe($('plots'));
  new ResizeObserver(resize).observe($('panel'));
  window.addEventListener('themechange', () => {
    colors = palette();
    for (const p of [torque.u, grip.u, massPlot]) {
      for (const a of p.axes) { a.stroke = () => colors.axis; a.grid.stroke = () => colors.grid; }
      p.redraw(false, true);
    }
    legend();
  });

  return {
    // The cycle of the active mode.
    setCycle(c) {
      cycle = c;
      redraw();
    },
    // Playhead at cycle time t.
    setTime(t) {
      for (const c of [torque, grip]) {
        if (!cycle) { c.cursor.hidden = true; continue; }
        c.cursor.hidden = false;
        c.cursor.style.left = c.u.valToPos(t, 'x') + 'px';
      }
    },
    setMass(data) {
      mass = { ...mass, ...data };
      const xs = mass.m.length ? mass.m : [1, 9];
      massPlot.setData([xs, xs.map((_, i) => mass.torque[i] ?? null), xs.map(() => mass.fixed)]);
    },
  };
}
