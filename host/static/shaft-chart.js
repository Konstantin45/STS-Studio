'use strict';
const ShaftChart = (() => {
  const palette = getComputedStyle(document.documentElement);
  const motor = palette.getPropertyValue('--motor').trim(), output = palette.getPropertyValue('--output').trim();
  const scales = new WeakMap();
  const fullScale = {min: 0, max: 360};
  const singleTurn = degrees => ((degrees % 360) + 360) % 360;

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

  function draw(canvas, points, selected, key, fullTurn = false) {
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
    const left = fullTurn ? fullScale : range(points.map(p => p[1]), key, old?.left);
    const right = fullTurn ? fullScale : range(points.map(p => p[3]), key, old?.right);
    const axisWidth = bounds => {
      const labels = [bounds.min, bounds.max].map(v => label(v, bounds));
      return Math.max(...labels.map(value => c.measureText(value).width)) + 10;
    };
    const xLeft = axisWidth(left), xRight = width - (fullTurn ? 10 : axisWidth(right));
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
      c.textAlign = 'right'; c.fillStyle = fullTurn ? '#516661' : motor;
      c.fillText(label(left.min + part * (left.max-left.min), left), xLeft - 5, row + 3);
      if (!fullTurn) {
        c.textAlign = 'left'; c.fillStyle = output;
        c.fillText(label(right.min + part * (right.max-right.min), right), xRight + 5, row + 3);
      }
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
      c.strokeStyle = '#738079'; c.beginPath();
      c.moveTo(x(cursor[0]), top); c.lineTo(x(cursor[0]), bottom); c.stroke();
    }
    for (const [time, bounds, color] of [[2,right,output],[0,left,motor]]) {
      c.lineWidth = 2; c.strokeStyle = color; c.beginPath();
      let prior;
      const isolated = [];
      let joined = false;
      for (const point of points) {
        const raw = point[time + 1];
        const xx = x(point[time]), yy = y(fullTurn ? singleTurn(raw) : raw, bounds);
        const wrap = prior && (time === 2 ? Math.abs(raw - prior[3]) > 180 :
          fullTurn && Math.floor(raw / 360) !== Math.floor(prior[1] / 360));
        if (!prior || prior[4] !== point[4] || wrap) {
          if (prior && !joined) isolated.push(prior);
          c.moveTo(xx, yy);
          joined = false;
        } else {
          c.lineTo(xx, yy);
          joined = true;
        }
        prior = point;
      }
      c.stroke();
      if (!joined && prior) isolated.push(prior);
      if (cursor) isolated.push(cursor);
      c.fillStyle = color;
      for (const point of isolated) {
        const raw = point[time + 1], yy = y(fullTurn ? singleTurn(raw) : raw, bounds);
        c.beginPath();
        c.arc(x(point[time]), yy, point === cursor ? 3 : 1.6, 0, Math.PI * 2); c.fill();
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
  return {draw, nearest, singleTurn, fit: canvas => scales.delete(canvas)};
})();
