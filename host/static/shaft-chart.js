'use strict';
const ShaftChart = (() => {
  const motor = '#08796a', output = '#ae4a1e';
  const scales = new WeakMap();

  function range(values, key, previous) {
    const lo = Math.min(...values), hi = Math.max(...values);
    const live = key && previous?.key === key;
    if (live && lo >= previous.min && hi <= previous.max) return previous;
    const middle = (lo + hi) / 2, radius = Math.max(0.5, (hi - lo) * 0.62);
    return {
      key,
      min: Math.min(middle - radius, live ? previous.min : Infinity),
      max: Math.max(middle + radius, live ? previous.max : -Infinity)
    };
  }

  function draw(canvas, points, selected, key) {
    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (!width || !height) return;
    const ratio = window.devicePixelRatio || 1;
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
    const c = canvas.getContext('2d');
    c.scale(ratio, ratio);
    c.font = '11px Consolas, monospace';
    if (!points.length) {
      c.fillStyle = '#516661';
      c.textAlign = 'center';
      c.fillText('No timed samples', width / 2, height / 2);
      return;
    }
    const old = scales.get(canvas);
    const left = range(points.map(p => p[1]), key, old?.left);
    const right = range(points.map(p => p[3]), key, old?.right);
    const axisWidth = bounds => {
      const labels = [bounds.min, bounds.max].map(v => label(v, bounds));
      return Math.max(...labels.map(value => c.measureText(value).width)) + 10;
    };
    const xLeft = axisWidth(left), xRight = width - axisWidth(right);
    const top = 10, bottom = height - 23;
    const times = points.flatMap(p => [p[0], p[2]]);
    const start = Math.min(...times), end = Math.max(...times);
    scales.set(canvas, {left, right, start, end, xLeft, xRight});
    const x = value => xLeft + (value - start) / (end - start || 1) * (xRight - xLeft);
    const y = (value, bounds) => bottom - (value - bounds.min) / (bounds.max - bounds.min) * (bottom - top);
    function label(value, bounds) {
      return value.toFixed(bounds.max - bounds.min > 100 ? 0 : bounds.max - bounds.min > 5 ? 1 : 2);
    }
    c.lineWidth = 1;
    function grid(x1, y1, x2, y2) {
      c.strokeStyle = '#e0e6e3';
      c.beginPath(); c.moveTo(x1, y1); c.lineTo(x2, y2); c.stroke();
    }
    for (let i = 0; i <= 4; i++) {
      const part = i / 4, row = bottom - part * (bottom - top);
      grid(xLeft, row, xRight, row);
      c.textAlign = 'right'; c.fillStyle = motor;
      c.fillText(label(left.min + part * (left.max-left.min), left), xLeft - 5, row + 3);
      c.textAlign = 'left'; c.fillStyle = output;
      c.fillText(label(right.min + part * (right.max-right.min), right), xRight + 5, row + 3);
    }
    const divisions = width < 500 ? 3 : 6;
    for (let i = 0; i <= divisions; i++) {
      const time = start + (end - start) * i / divisions, col = x(time);
      grid(col, top, col, bottom);
      c.fillStyle = '#516661';
      c.textAlign = i === 0 ? 'left' : i === divisions ? 'right' : 'center';
      c.fillText((Math.abs(time) < 0.005 ? 0 : time).toFixed(2), col, height - 5);
    }
    const cursor = points[selected];
    if (cursor) {
      c.strokeStyle = '#738079'; c.setLineDash([3, 3]); c.beginPath();
      c.moveTo(x(cursor[0]), top); c.lineTo(x(cursor[0]), bottom); c.stroke();
    }
    for (const [time, bounds, color, dash] of [[2,right,output,[]],[0,left,motor,[4,4]]]) {
      c.lineWidth = 1.8; c.strokeStyle = color; c.setLineDash(dash); c.beginPath();
      let prior;
      for (const point of points) {
        const xx = x(point[time]), yy = y(point[time+1], bounds);
        const wrap = time === 2 && prior && Math.abs(point[3] - prior[3]) > 180;
        if (!prior || prior[4] !== point[4] || wrap) c.moveTo(xx, yy);
        else c.lineTo(xx, yy);
        prior = point;
      }
      c.stroke();
      if (cursor || points.length === 1) {
        const point = cursor || points[0];
        c.fillStyle = color; c.beginPath();
        c.arc(x(point[time]), y(point[time+1], bounds), 3, 0, Math.PI * 2); c.fill();
      }
    }
  }

  function nearest(canvas, points, offset) {
    const axes = scales.get(canvas);
    if (!axes || !points.length) return null;
    const fraction = Math.max(0, Math.min(1, (offset - axes.xLeft) / (axes.xRight - axes.xLeft)));
    const time = axes.start + fraction * (axes.end - axes.start);
    let best = 0;
    const distance = p => Math.abs((p[0] + p[2]) / 2 - time);
    for (let i = 1; i < points.length; i++) if (distance(points[i]) < distance(points[best])) best = i;
    return best;
  }
  return {draw, nearest, fit: canvas => scales.delete(canvas)};
})();
