// Kinematics plots (uPlot): tool centre point speed, acceleration and jerk
// against their limits, and the six joints' position to jerk.
import uPlot from 'uplot';

const JOINT_COLORS = ['#4e79a7', '#f28e2b', '#e15759', '#76b7b2', '#59a14f', '#edc948'];
const JOINT_LABELS = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'];

function cssVar(name) {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

// Plugin: shaded bands for carrying and linear moves, a line at the release.
function zonesPlugin(getZones) {
  return {
    hooks: {
      drawClear: [(u) => {
        const z = getZones();
        if (!z) return;
        const { ctx } = u;
        const { top, height } = u.bbox;
        ctx.save();
        for (const band of z.bands) {
          const x0 = u.valToPos(band.t0, 'x', true), x1 = u.valToPos(band.t1, 'x', true);
          ctx.fillStyle = band.kind === 'carry' ? cssVar('--carry') : cssVar('--linear');
          ctx.fillRect(x0, top, Math.max(1, x1 - x0), height);
        }
        if (z.tRelease != null) {
          const x = u.valToPos(z.tRelease, 'x', true);
          ctx.fillStyle = cssVar('--release');
          ctx.fillRect(x - 1, top, 2, height);
        }
        ctx.restore();
      }],
    },
  };
}

const axisStyle = {
  stroke: '#9aa3b2',
  grid: { stroke: 'rgba(255,255,255,0.06)' },
  ticks: { stroke: 'rgba(255,255,255,0.1)' },
};

export function createPlots(toolEl, jointEl) {
  let zones = null;
  const charts = [];
  const cursors = [];

  function make(el, title, unit, series, height = 150) {
    const wrap = document.createElement('div');
    wrap.className = 'plot';
    el.appendChild(wrap);
    const opts = {
      title: `${title} [${unit}]`,
      width: 300,
      height,
      legend: { show: false },
      cursor: { drag: { x: true, y: false }, points: { show: false } },
      scales: { x: { time: false } },
      axes: [{ ...axisStyle, size: 28 }, { ...axisStyle, size: 46 }],
      series: [{ label: 't' }, ...series],
      plugins: [zonesPlugin(() => zones)],
    };
    const u = new uPlot(opts, [[0], ...series.map(() => [null])], wrap);
    const cur = document.createElement('div');
    cur.className = 'cursor';
    wrap.appendChild(cur);
    charts.push({ u, el, wrap });
    cursors.push(cur);
    return u;
  }

  const limitStyle = { stroke: '#e5484d', width: 1, dash: [4, 4] };
  const ghostStyle = (color) => ({ stroke: color, width: 1, dash: [5, 4], alpha: 0.8 });

  // Tool: value, ghost value, limit.
  const toolSpecs = [
    ['TCP speed', 'm/s'],
    ['TCP acceleration', 'm/s²'],
    ['TCP jerk', 'm/s³'],
  ];
  const tool = toolSpecs.map(([title, unit]) => make(toolEl, title, unit, [
    { label: 'now', stroke: '#ffd166', width: 1.5 },
    { label: 'new settings', ...ghostStyle('#8ecae6') },
    { label: 'limit', ...limitStyle },
  ]));

  // Derivatives as a fraction of each joint's limit, so that one line at ±1
  // is every joint's limit.
  const jointSpecs = [
    ['Position', 'rad'], ['Velocity', '÷ limit'], ['Acceleration', '÷ limit'], ['Jerk', '÷ limit'],
  ];
  const joint = jointSpecs.map(([title, unit]) => make(jointEl, title, unit, [
    ...JOINT_LABELS.map((l, j) => ({ label: l, stroke: JOINT_COLORS[j], width: 1.25 })),
    ...JOINT_LABELS.map((l, j) => ({ label: `${l}*`, ...ghostStyle(JOINT_COLORS[j]) })),
    { label: '+lim', ...limitStyle },
    { label: '-lim', ...limitStyle },
  ], 150));

  function resize() {
    for (const { u, el, wrap } of charts) {
      if (el.classList.contains('hidden')) continue;
      const w = wrap.clientWidth;
      if (w > 0 && Math.abs(u.width - w) > 1) u.setSize({ width: w, height: u.height });
    }
  }
  new ResizeObserver(resize).observe(toolEl.parentElement);

  // Decimate to about 600 samples per series.
  function decimate(n) {
    return Math.max(1, Math.floor(n / 600));
  }

  function norms(toolStates, offset, stride, n) {
    const out = new Array(n);
    for (let i = 0; i < n; ++i) {
      const o = (i * stride) * 12 + offset;
      out[i] = Math.hypot(toolStates[o], toolStates[o + 1], toolStates[o + 2]);
    }
    return out;
  }

  // traj: planner output; ghost: same geometry re-timed (or null); limits per
  // sample for the tool (functions of the segment index).
  function update(traj, ghost, toolLimitAt, jointLimitAt) {
    zones = traj.zones;
    const k = decimate(traj.t.length);
    const n = Math.ceil(traj.t.length / k);
    const t = Array.from({ length: n }, (_, i) => traj.t[i * k]);
    const g = ghost && {
      k: decimate(ghost.t.length),
    };
    if (g) {
      g.n = Math.ceil(ghost.t.length / g.k);
      g.t = Array.from({ length: g.n }, (_, i) => ghost.t[i * g.k]);
    }
    // Merge time bases: uPlot needs one x array; the ghost is resampled onto t
    // when its duration is within range, extended with nulls otherwise.
    const tEnd = Math.max(traj.duration, ghost ? ghost.duration : 0);
    const xs = [...t];
    if (g) for (let i = 0; i < g.n; ++i) if (g.t[i] > traj.duration) xs.push(g.t[i]);
    xs.sort((a, b) => a - b);
    const interp = (srcT, srcV, x) => {
      if (x < srcT[0] || x > srcT[srcT.length - 1]) return null;
      let lo = 0, hi = srcT.length - 1;
      while (hi - lo > 1) { const m = (lo + hi) >> 1; if (srcT[m] <= x) lo = m; else hi = m; }
      const w = srcT[hi] > srcT[lo] ? (x - srcT[lo]) / (srcT[hi] - srcT[lo]) : 0;
      return srcV[lo] + w * (srcV[hi] - srcV[lo]);
    };
    const onX = (srcT, srcV) => xs.map((x) => interp(srcT, srcV, x));

    // Tool.
    for (let d = 0; d < 3; ++d) {
      const off = 3 * (d + 1);
      const v = norms(traj.tool, off, k, n);
      const gv = g ? norms(ghost.tool, off, g.k, g.n) : null;
      const lim = t.map((_, i) => toolLimitAt(d, traj, i * k));
      tool[d].setData([xs, onX(t, v), g ? onX(g.t, gv) : xs.map(() => null), onX(t, lim)]);
    }
    // Joints.
    const keys = ['q', 'qd', 'qdd', 'qddd'];
    for (let d = 0; d < 4; ++d) {
      const data = [xs];
      const val = (tr, i, j) => tr[keys[d]][i * 6 + j] / (d === 0 ? 1 : jointLimitAt(d, tr, i, j));
      for (let j = 0; j < 6; ++j) data.push(onX(t, t.map((_, i) => val(traj, i * k, j))));
      for (let j = 0; j < 6; ++j) {
        data.push(g ? onX(g.t, g.t.map((_, i) => val(ghost, i * g.k, j))) : xs.map(() => null));
      }
      data.push(xs.map(() => (d === 0 ? null : 1)), xs.map(() => (d === 0 ? null : -1)));
      joint[d].setData(data);
    }
    for (const { u } of charts) u.setScale('x', { min: 0, max: tEnd });
  }

  function setTime(t) {
    charts.forEach(({ u, el }, i) => {
      if (el.classList.contains('hidden')) return;
      const x = u.valToPos(t, 'x');
      const c = cursors[i];
      c.style.left = `${u.over.offsetLeft + x}px`;
      c.style.top = `${u.over.offsetTop}px`;
      c.style.height = `${u.over.clientHeight}px`;
      c.style.display = x >= 0 && x <= u.over.clientWidth ? 'block' : 'none';
    });
  }

  return { update, setTime, resize };
}
