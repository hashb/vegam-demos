export function plot(canvas, move, yMax, series, theme) {
  const backing = document.createElement('canvas');
  const { clientWidth, clientHeight } = canvas;
  const dpr = Math.min(devicePixelRatio, 2);
  canvas.width = backing.width = Math.round(clientWidth * dpr);
  canvas.height = backing.height = Math.round(clientHeight * dpr);
  const ctx = backing.getContext('2d');
  ctx.scale(dpr, dpr);
  const left = 28, right = clientWidth - 9, top = 8, bottom = clientHeight - 17;
  const x = t => left + (right - left) * t / move.duration;
  const y = v => bottom - (bottom - top) * v / yMax;
  ctx.font = '11px system-ui';
  ctx.fillStyle = theme('--muted');
  ctx.strokeStyle = theme('--line');
  for (let i = 0; i <= 3; ++i) {
    const value = i * yMax / 3;
    ctx.fillText(value.toFixed(value === 0 ? 0 : yMax < 1 ? 2 : 1), 0, y(value) + 4);
    ctx.beginPath();
    ctx.moveTo(left, y(value));
    ctx.lineTo(right, y(value));
    ctx.stroke();
  }
  ctx.fillText('0 s', left, clientHeight - 2);
  ctx.textAlign = 'right';
  ctx.fillText(`${move.duration.toFixed(2)} s`, right, clientHeight - 2);
  for (const { color, values, dashed } of series) {
    ctx.strokeStyle = theme(color);
    ctx.lineWidth = 1.5;
    ctx.setLineDash(dashed ? [4, 3] : []);
    ctx.beginPath();
    for (let i = 0; i < move.t.length; ++i) ctx.lineTo(x(move.t[i]), y(values[i]));
    ctx.stroke();
  }
  const output = canvas.getContext('2d');
  return time => {
    output.clearRect(0, 0, canvas.width, canvas.height);
    output.drawImage(backing, 0, 0);
    output.strokeStyle = theme('--muted');
    output.beginPath();
    output.moveTo(dpr * x(time), dpr * top);
    output.lineTo(dpr * x(time), dpr * bottom);
    output.stroke();
  };
}
