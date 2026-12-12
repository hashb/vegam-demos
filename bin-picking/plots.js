// Full-resolution traces. Both solver clocks start at zero, with bands and
// limit lines for the active solver. The detail view has independent zoom.
import uPlot from 'uplot';
import { sampleIndex } from './motion.js';

const $ = (id) => document.getElementById(id);
const names = { vegam: 'vegam', toppra: 'TOPPRA', preview: 'Preview' };
// uPlot paints on canvas, so resolve theme variables when the palette changes.
function palette() {
  const style = getComputedStyle(document.body);
  const get = name => style.getPropertyValue('--' + name).trim();
  return {
    vegam: get('series-vegam'), toppra: get('series-toppra'), preview: get('preview'),
    joints: get('joints').split(/\s+/), grid: get('grid'), axis: get('muted'), limit: get('limit'),
  };
}
let colors = palette();
const limit = { stroke: () => colors.limit, width: 1.1, dash: [5, 4] };
const axis = {
  stroke: () => colors.axis, font: '11px system-ui',
  grid: { stroke: () => colors.grid, width: 1 }, ticks: { show: false },
};

function drawZones(u, traj, carryOnly) {
  if (!traj) return;
  const { ctx, bbox: { left, top, width, height } } = u;
  const pos = t => u.valToPos(t, 'x', true);
  const style = getComputedStyle(document.body);
  ctx.save();
  ctx.beginPath();
  ctx.rect(left, top, width, height);
  ctx.clip();
  for (const { kind, t0, t1 } of traj.zones.bands) {
    if (carryOnly && t0 > traj.tRelease) continue;
    ctx.fillStyle = style.getPropertyValue('--' + kind);
    ctx.fillRect(pos(t0), top, pos(t1) - pos(t0), height);
  }
  if (traj.tRelease != null) {
    ctx.fillStyle = style.getPropertyValue('--release');
    ctx.fillRect(pos(traj.tRelease) - 1, top, 2, height);
  }
  ctx.restore();
}

// Include the actual sample times of both solvers, even on short final
// intervals. Do not interpolate across a disabled limit or past either end.
function align(t, values, xs) {
  if (xs === t) return values;
  let i = 0;
  return xs.map(x => {
    while (i + 1 < t.length && t[i + 1] <= x) ++i;
    if (x === t[i]) return values[i];
    if (values[i] == null || values[i + 1] == null) return null;
    return values[i] + (values[i + 1] - values[i]) * (x - t[i]) / (t[i + 1] - t[i]);
  });
}

function toolValues(tr, d) {
  if (d === 2) return tr.toolJerk;
  return tr.t.map((_, i) => {
    const j = i * 12 + (d + 1) * 3;
    return Math.hypot(tr.tool[j], tr.tool[j + 1], tr.tool[j + 2]);
  });
}

function toolLimit(tr, d, i) {
  const s = tr.settings, l = tr.geom.labels[tr.seg[i]];
  if (d === 0) {
    let v = Infinity;
    if (l.carry && s.carryTcpSpeed.on) v = s.carryTcpSpeed.limit;
    if (l.linear && s.linearSpeed.on) v = Math.min(v, s.linearSpeed.limit);
    if (tr.releaseRange && tr.t[i] >= tr.releaseRange[0] && tr.t[i] <= tr.releaseRange[1])
      v = Math.min(v, s.releaseSpeed.limit);
    return Number.isFinite(v) ? v : null;
  }
  if (d === 2 && tr.mode === 'toppra') return null;
  const c = d === 1 ? s.carryTcpAcceleration : s.carryTcpJerk;
  return l.carry && c.on ? c.limit : null;
}

function jointValues(tr, d, j) {
  const a = [tr.q, tr.qd, tr.qdd, tr.jointJerk][d];
  const denom = [1, tr.limits.velocity[j], tr.limits.acceleration[j], tr.limits.jerk[j]][d];
  return tr.t.map((_, i) => {
    const k = d === 3 && tr.geom.labels[tr.seg[i]].carry ? tr.settings.carryJerkScale : 1;
    return a[i * 6 + j] / (denom * k);
  });
}

function buildData({ joint, d }, tr, other, preview, overlay, carryOnly) {
  const second = preview || (!joint && overlay ? other : null);
  const times = p => carryOnly ? p.t.subarray(0, sampleIndex(p.t, p.tRelease)[0] + 1) : p.t;
  const primaryT = times(tr), secondT = second && times(second);
  const xs = second ? [...new Set([...primaryT, ...secondT])].sort((a, b) => a - b) : primaryT;
  const data = [xs];
  function add(profile, values) {
    if (!profile) { data.push(Array(xs.length).fill(null)); return; }
    const t = profile === tr ? primaryT : secondT;
    data.push(align(t, carryOnly ? values.slice(0, t.length) : values, xs));
  }
  if (!joint) {
    add(tr, toolValues(tr, d));
    add(second, second && toolValues(second, d));
    add(tr, Array.from(tr.t, (_, i) => toolLimit(tr, d, i)));
  } else {
    for (const profile of [tr, second]) {
      for (let j = 0; j < 6; ++j) add(profile, profile && jointValues(profile, d, j));
    }
    const enabled = [false, tr.settings.jointVelocity, tr.settings.jointAcceleration,
      tr.mode === 'vegam' && tr.settings.jointJerk][d];
    for (const sign of [1, -1]) data.push(Array(xs.length).fill(enabled ? sign : null));
  }
  return data;
}

export function createPlots() {
  const dialog = $('inspector');
  let tr, other, preview, detail = null, hover = null;
  let overlay = true, tab = 'tool', now = 0, range = null;
  const secondary = (compare = false) => preview && !compare ? 'preview' : other?.mode;
  const carrying = () => tr?.tRelease != null && $('carry-only').checked;
  const charts = [];

  function legend(el, joint, compare = false) {
    el.replaceChildren();
    if (!tr) return;
    const key = (color, label) => {
      const k = document.createElement('span');
      k.className = 'key';
      k.style.setProperty('--key', color);
      k.textContent = label;
      el.append(k);
    };
    if (joint) {
      colors.joints.forEach((c, j) => key(c, 'J' + (j + 1)));
      if (preview) el.append('Dashed preview');
      return;
    }
    key(colors[tr.mode], names[tr.mode]);
    if (preview && !compare) key(colors.preview, 'New settings');
    else {
      const label = document.createElement('label');
      const check = document.createElement('input');
      check.type = 'checkbox';
      check.checked = overlay;
      check.onchange = () => {
        overlay = check.checked;
        refresh();
      };
      label.style.color = 'var(--' + other.mode + ')';
      check.style.accentColor = colors[other.mode];
      label.append(check, 'Overlay ' + names[other.mode]);
      el.append(label);
    }
  }

  function updateCursor(c, time) {
    const x = c.u.valToPos(time, 'x');
    c.cursor.style.left = x + 'px';
    c.cursor.hidden = !(x >= 0 && x <= c.u.over.clientWidth);
  }

  function read(c, t) {
    const { u, joint } = c;
    const [idx, w] = sampleIndex(u.data[0], t);
    const i = w > .5 ? idx + 1 : idx;
    const time = u.data[0][i];
    const output = c === detail ? $('readout') : c.tip;
    output.replaceChildren();
    const part = (label, color) => {
      const tag = document.createElement('span');
      tag.style.display = 'block';
      if (color) tag.style.color = color;
      tag.textContent = label;
      output.append(tag);
    };
    part(time.toFixed(3) + ' s');
    const count = joint ? 6 : 2;
    for (let j = 0; j < count; ++j) {
      const val = u.data[j + 1][i];
      if (val == null) continue;
      const mode = j ? secondary(c.compare) : tr.mode;
      const label = joint ? 'J' + (j + 1) : names[mode];
      part(label + '  ' + val.toFixed(2), joint ? colors.joints[j] : 'var(--' + mode + ')');
    }
    if (c === detail) {
      updateCursor(c, time);
      c.focus = time;
    } else {
      for (const chart of visible()) updateCursor(chart, time);
      const x = u.valToPos(time, 'x');
      output.hidden = false;
      output.style.left = (x > u.over.clientWidth / 2 ? x - output.offsetWidth - 7 : x + 7) + 'px';
      output.style.top = '0';
    }
  }

  function scale(c) {
    if (!tr) return;
    const end = c.u.data[0].at(-1);
    if (c === detail && c.range?.[0] >= end) c.range = null;
    if (c !== detail && range?.[0] >= end) range = null;
    const [min, max] = (c === detail ? c.range : range) ?? [0, end];
    c.u.setScale('x', { min, max });
    updateCursor(c, c === detail ? c.focus : now);
  }

  function zoom(c, span) {
    if (span && span[1] - span[0] < .012) return;
    if (c === detail) {
      c.range = span;
      scale(c);
      read(c, span ? (span[0] + span[1]) / 2 : now);
    } else {
      range = span;
      $('zoom-reset').hidden = !range;
      visible().forEach(scale);
    }
  }

  function inspect(c, peak = false) {
    if (!tr || detail) return;
    hover = null;
    c.tip.hidden = true;
    $('detail-title').textContent = c.title + ' · ' + c.unit;
    $('peak-zoom').hidden = c.joint || c.d !== 2;
    dialog.showModal();
    detail = make(c, $('detail-plot'));
    detail.range = range;
    detail.focus = now;
    refresh();
    if (peak) peakZoom();
    else read(detail, range ? (range[0] + range[1]) / 2 : now);
  }

  function peakZoom() {
    // Peak comparison is always between the two original profiles.
    overlay = true;
    detail.compare = true;
    refresh();
    const peak = tr.peak >= other.peak ? tr : other;
    const t = peak.peakTime;
    zoom(detail, [Math.max(0, t - .15), Math.min(detail.u.data[0].at(-1), t + .15)]);
    read(detail, t);
  }

  function pointerEvents(c) {
    const { u, tip } = c;
    let start = null;
    const xPos = e => Math.max(0, Math.min(u.over.clientWidth, e.clientX - u.over.getBoundingClientRect().left));
    const leave = () => {
      if (start != null || c === detail) return;
      if (hover === c) hover = null;
      tip.hidden = true;
      setTime(now);
    };
    u.over.onpointermove = e => {
      if (!tr) return;
      if (c !== detail) hover = c;
      const x = xPos(e);
      if (start != null) u.setSelect({ left: Math.min(start, x), top: 0, width: Math.abs(x - start), height: u.over.clientHeight });
      read(c, u.posToVal(x, 'x'));
    };
    u.over.onpointerleave = leave;
    u.over.onpointerdown = e => {
      if (!tr || e.button !== 0) return;
      if (c !== detail) hover = c;
      u.over.setPointerCapture(e.pointerId);
      start = xPos(e);
      read(c, u.posToVal(start, 'x'));
    };
    u.over.onpointerup = e => {
      if (start == null) return;
      const x = xPos(e), a = start;
      start = null;
      u.setSelect({ width: 0, height: 0, top: 0, left: 0 });
      if (Math.abs(x - a) > 5) {
        zoom(c, [u.posToVal(Math.min(x, a), 'x'), u.posToVal(Math.max(x, a), 'x')]);
        leave();
      } else if (c !== detail) inspect(c);
    };
    u.over.onpointercancel = () => {
      start = null;
      u.setSelect({ width: 0, height: 0, top: 0, left: 0 });
      leave();
    };
    u.over.ondblclick = () => zoom(c, null);
  }

  function make({ title, unit, d, joint }, container) {
    const large = container === $('detail-plot');
    const wrap = large ? container : document.createElement('div');
    if (!large) {
      wrap.className = 'plot';
      wrap.innerHTML = '<h3>' + title + ' <small>' + unit + '</small><button class="quiet" aria-label="Expand ' +
        title + '"><svg><use href="#i-expand"/></svg></button></h3>';
      container.append(wrap);
    }
    const series = joint ? [
      ...colors.joints.map((_, j) => ({ stroke: () => colors.joints[j], width: 1.4 })),
      ...colors.joints.map((_, j) => ({ stroke: () => colors.joints[j], width: 1, dash: [5, 4] })), limit, limit,
    ] : [
      { stroke: () => colors[tr?.mode] || colors.vegam, width: large ? 2 : 1.7 },
      { stroke: () => colors[large && detail?.compare ? other.mode : secondary()] || colors.toppra,
        width: large ? 1.7 : 1.45, dash: [5, 3] },
      limit,
    ];
    const u = new uPlot({
      width: Math.max(160, wrap.clientWidth), height: 150, padding: [13, 16, 0, 0],
      cursor: { show: false }, legend: { show: false }, select: { show: true },
      scales: { x: { time: false } },
      axes: [{ ...axis, size: 24, space: 48, values: (_, vals) => vals.map(v => v + 's') },
        { ...axis, size: large ? 67 : 45, space: 32 }],
      series: [{}, ...series.map(s => ({ ...s, points: { show: false } }))],
      hooks: { drawClear: [u => drawZones(u, tr, carrying())] },
    }, [[0, 1], ...series.map(() => [null, null])], wrap);
    const cursor = document.createElement('div'), tip = document.createElement('div');
    cursor.className = 'cursor';
    tip.className = 'tip';
    tip.hidden = cursor.hidden = true;
    u.over.append(cursor, tip);
    const c = { joint, title, unit, d, wrap, u, cursor, tip };
    if (!large) wrap.querySelector('button').onclick = () => inspect(c);
    pointerEvents(c);
    return c;
  }

  for (const [d, [title, unit]] of [['Speed', 'm/s'], ['Acceleration', 'm/s²'], ['Jerk', 'm/s³']].entries())
    charts.push(make({ title, unit, d, joint: false }, $('plot-tool')));
  for (const [d, title] of ['Position', 'Velocity', 'Acceleration', 'Jerk'].entries())
    charts.push(make({ title, unit: d ? '÷ limit' : 'rad', d, joint: true }, $('plot-joint')));

  function visible() { return charts.filter(c => c.joint === (tab === 'joint')); }

  function resize() {
    const h = Math.max(127, Math.min(190, Math.round(window.innerHeight * .17)));
    for (const c of [...visible(), ...(detail ? [detail] : [])]) {
      const width = c.wrap.clientWidth, height = c === detail ? c.wrap.clientHeight : h;
      if (width && (width !== c.u.width || height !== c.u.height)) c.u.setSize({ width, height });
      if (tr) updateCursor(c, c === detail ? c.focus : now);
    }
  }

  function refresh() {
    if (!tr) return;
    legend($('legend'), tab === 'joint');
    if (detail) legend($('detail-legend'), detail.joint, detail.compare);
    resize();
    for (const c of [...visible(), ...(detail ? [detail] : [])]) {
      const data = buildData(c, tr, other, c.compare ? null : preview, overlay, carrying());
      c.u.setData(data);
      scale(c);
    }
    $('zoom-reset').hidden = !range;
    if (detail) read(detail, detail.focus);
  }

  function setTime(t) {
    now = t;
    if (!hover && tr) for (const c of visible()) updateCursor(c, t);
  }

  const ro = new ResizeObserver(resize);
  window.addEventListener('themechange', () => {
    colors = palette();
    for (const c of charts) c.u.redraw();
    refresh();
  });
  ro.observe($('plots'));
  ro.observe($('detail-plot'));
  for (const button of document.querySelectorAll('.tabs button')) {
    button.onclick = () => {
      tab = button.dataset.tab;
      for (const b of document.querySelectorAll('.tabs button')) b.setAttribute('aria-pressed', b === button);
      $('plot-joint').hidden = tab !== 'joint';
      $('plot-tool').hidden = tab !== 'tool';
      refresh();
    };
  }
  $('carry-only').onchange = () => {
    range = null;
    refresh();
  };
  $('inspect-peak').onclick = () => {
    if (tab !== 'tool') document.querySelector('[data-tab=tool]').click();
    inspect(charts[2], true);
  };
  $('peak-zoom').onclick = peakZoom;
  $('zoom-reset').onclick = () => zoom(charts[0], null);
  $('zoom-fit').onclick = () => zoom(detail, null);
  for (const [id, factor] of [['zoom-out', 2], ['zoom-in', .5]]) {
    $(id).onclick = () => {
      const { min, max } = detail.u.scales.x;
      const half = (max - min) * factor / 2;
      const end = detail.u.data[0].at(-1);
      const mid = Math.max(half, Math.min(detail.focus, end - half));
      zoom(detail, half * 2 >= end ? null : [mid - half, mid + half]);
    };
  }
  dialog.addEventListener('close', () => {
    detail.u.destroy();
    detail = null;
    hover = null;
    setTime(now);
  });
  window.addEventListener('keydown', e => {
    if (e.key === 'Escape' && !detail && range) zoom(charts[0], null);
  });

  return {
    clear() {
      tr = other = preview = hover = range = null;
      $('carry-filter').hidden = true;
      $('inspect-peak').disabled = $('zoom-reset').hidden = true;
      $('legend').replaceChildren();
      for (const c of charts) {
        c.u.setData([[0, 1], ...c.u.series.slice(1).map(() => [null, null])]);
        c.cursor.hidden = c.tip.hidden = true;
      }
    },
    update(active, baseline, ghost = null) {
      if (active !== tr) {
        range = null;
        now = 0;
        hover = null;
        charts.forEach(c => { c.tip.hidden = true; });
      }
      tr = active;
      other = baseline;
      preview = ghost;
      $('carry-filter').hidden = tr.tRelease == null;
      $('inspect-peak').disabled = !tr;
      refresh();
    },
    inspecting: () => Boolean(hover || range || detail),
    setTime,
  };
}
