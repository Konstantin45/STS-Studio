'use strict';
const ShaftChart = (() => {
  const palette = getComputedStyle(document.documentElement);
  const motor = palette.getPropertyValue('--motor').trim(), output = palette.getPropertyValue('--output').trim();
  const scales = new WeakMap();
  const fullScale = {min: 0, max: 360, step: 90};
  const singleTurn = degrees => ((degrees % 360) + 360) % 360;
  const motorPeriod = 360 * (2 ** 32 / 16384);
  const signedStep = (step, period) => step - Math.floor(step / period + .5) * period;
  let motionCache;

  // A local quadratic fit at the mean acquisition time. Centering and scaling
  // time keeps the fit well conditioned even late in a long recording.
  function estimate(samples, first, resolution) {
    const last = samples.length - 1;
    const end = samples[last][0], span = end - samples[first][0];
    if (last-first < 2 || span < .12) return [end, null, null];
    const n = Math.min(24, last-first+1);
    const selected = Array.from({length:n}, (_,i) => samples[first+Math.round(i*(last-first)/(n-1))]);
    const center = selected.reduce((sum,p) => sum+p[0]-end, 0)/n+end;
    const origin = samples[last][1];
    let xx=0, xxx=0, xy=0, low=Infinity, high=-Infinity;
    for (const [time, angle] of selected) {
      const x=(time-center)/span;
      xx+=x*x; xxx+=x*x*x; xy+=x*(angle-origin);
      low=Math.min(low,angle); high=Math.max(high,angle);
    }
    const quadratic = n>=5 && span>=.28;
    if (high-low <= resolution) return [center, 0, quadratic ? 0 : null];
    if (!quadratic) return [center,xy/xx/span,null];
    let zz=0, zy=0;
    for (const [time,angle] of selected) {
      const x=(time-center)/span, z=x*x-xx/n-x*xxx/xx;
      zz+=z*z; zy+=z*(angle-origin);
    }
    const curve=zy/zz;
    return [center,(xy/xx-curve*xxx/xx)/span,2*curve/(span*span)];
  }

  function motion(trace, live) {
    const points=trace.points, p=points.at(-1);
    if (!p) return {turns:trace.turns,latest:{motor:[null,null,null],output:[null,null,null]}};
    const key=[trace.capture_id,trace.count,points.length,p[0],p[2]].join('/');
    if (motionCache?.key!==key && p[5]) {
      // Servo timestamp, turns, rpm, degrees/s, degrees/s² and encoder epoch.
      const rates=axis=>axis ? [axis[3],axis[4],axis[2]] : [null,null,null];
      motionCache={key,updated:performance.now(),source:'servo',turns:trace.turns,
        latest:{motor:rates(p[5][0]),output:rates(p[5][1])}};
    } else if (motionCache?.key!==key) {
      const turns={origin:trace.count>points.length?'window':'capture'};
      const latest={};
      for (const [shaft,col,period,resolution] of [
        ['motor',0,motorPeriod,360/16384],['output',2,360,360/4096]
      ]) {
        let samples=[], first=0, displacement=0, previous=null;
        for (const point of points) {
          const time=point[col], angle=point[col+1];
          const dt=previous ? time-previous[col] : 0;
          const step=previous ? signedStep(angle-previous[col+1],period) : 0;
          if (!previous || point[4]!==previous[4] || dt<0 || dt>.250001 ||
              (!dt && step!==0) || Math.abs(step)===period/2) {
            if (previous) turns.origin='gap';
            samples=[]; first=0; displacement=0;
          } else displacement+=step;
          if (!samples.length || dt!==0) {
            samples.push([time,displacement]);
            while (first<samples.length-1 && time-samples[first][0]>.600001) first++;
          }
          previous=point;
        }
        const fit=estimate(samples,first,resolution);
        turns[shaft]=displacement/360;
        latest[shaft]=trace.seconds-p[col]>.25 ? [null,null,null] :
          [fit[1],fit[2],Number.isFinite(fit[1])?fit[1]/6:null];
      }
      motionCache={key,updated:performance.now(),latest,source:'host',
        turns:trace.turns ?? (trace.retained===points.length ? turns : null)};
    }
    if (live && performance.now()-motionCache.updated>2500)
      return {...motionCache,stale:true,latest:{motor:[null,null,null],output:[null,null,null]}};
    return motionCache;
  }

  // Keep the signed travel as well as the phase so a complete revolution survives sampling.
  function shaftSeries(points, col, travel) {
    const samples = [], axis = col / 2;
    let min = Infinity, max = -Infinity, previous, previousEpoch, displacement = 0;
    for (const point of points) {
      const phase = singleTurn(point[col + 1]), epoch = point[5]?.[axis]?.[5];
      const join = previous && point[4] === previous[4] &&
        (previousEpoch == null || epoch == null || previousEpoch === epoch);
      let step = 0;
      if (join) {
        if (col === 0) step = point[1] - previous[1];
        else if (Number.isFinite(point[7]) && Number.isFinite(previous[7])) step = point[7] - previous[7];
        else step = signedStep(point[3] - previous[3], 360);
        displacement += step;
      } else {
        displacement = 0;
        previousEpoch = null;
      }
      const value = travel ? displacement : phase;
      min = Math.min(min, value);
      max = Math.max(max, value);
      if (!travel && join && (phase - step < 0 || phase - step >= 360)) {
        min = 0;
        max = 360;
      }
      samples.push({time: point[col], value, step, join: Boolean(join)});
      previous = point;
      if (epoch != null) previousEpoch = epoch;
    }
    return {samples, min, max};
  }

  function angleScale(series, mode) {
    if (mode === 'full') return fullScale;
    const bounded = mode === 'fit', pad = Math.max(.35, (series.max - series.min) * .035);
    const lo = Math.max(bounded ? 0 : -Infinity, series.min - pad);
    const hi = Math.min(bounded ? 360 : Infinity, series.max + pad);
    const power = 10 ** Math.floor(Math.log10((hi - lo) / 4));
    const steps = bounded ? [.25,.5,1,2,5,10,15,30,45,60,90] : [1,2,2.5,5,10,20].map(n => n * power);
    for (const step of steps) {
      const low = Math.floor(lo / step), high = Math.ceil(hi / step);
      if (high - low > 4) continue;
      let base = Math.max(high - 4, Math.min(low, Math.round((hi + lo) / (2 * step)) - 2));
      if (bounded) base = Math.max(0, Math.min(360 / step - 4, base));
      return {min: base * step, max: (base + 4) * step, step};
    }
    return fullScale;
  }

  function draw(canvas, points, selected, mode = 'travel') {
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
      scales.delete(canvas);
      return;
    }
    const travel = mode === 'travel';
    const rotor = shaftSeries(points, 0, travel), shaft = shaftSeries(points, 2, travel);
    const left = angleScale(rotor, mode), right = angleScale(shaft, mode);
    const label = (axis, i) => Number((axis.min + i * axis.step).toFixed(2)).toLocaleString('en-US') + '°';
    const rows = [0, 1, 2, 3, 4];
    const margin = axis => Math.max(...rows.map(i => c.measureText(label(axis, i)).width)) + 8;
    const xLeft = margin(left), xRight = width - margin(right), top = 10, bottom = height - 23;
    const times = points.flatMap(p => [p[0], p[2]]);
    const start = Math.min(...times), end = Math.max(...times);
    scales.set(canvas, {start, end, xLeft, xRight});
    const x = stamp => xLeft + (stamp - start) / (end - start || 1) * (xRight - xLeft);
    function grid(x1, y1, x2, y2) {
      c.strokeStyle = '#e0e6e3'; c.beginPath(); c.moveTo(x1, y1); c.lineTo(x2, y2); c.stroke();
    }
    c.lineWidth = 1;
    for (const i of rows) {
      const row = bottom - i * (bottom - top) / 4;
      grid(xLeft, row, xRight, row);
      c.textAlign = 'right'; c.fillStyle = motor;
      c.fillText(label(left, i), xLeft - 5, row + 3);
      c.textAlign = 'left'; c.fillStyle = output;
      c.fillText(label(right, i), xRight + 5, row + 3);
    }
    const interval = (end - start) / Math.max(2, Math.floor((xRight - xLeft) / 70));
    const power = 10 ** Math.floor(Math.log10(interval || 1));
    const tick = power * [1, 2, 5, 10].find(n => n * power >= interval);
    for (let i = Math.ceil(start / tick); i <= Math.floor(end / tick); i++) {
      const time = i * tick, col = x(time);
      grid(col, top, col, bottom);
      c.fillStyle = '#516661'; c.textAlign = 'center';
      const text = Number(time.toPrecision(9)) + ' s', half = c.measureText(text).width / 2;
      c.fillText(text, Math.max(half, Math.min(width - half, col)), height - 5);
    }
    const cursor = points[selected];
    if (cursor) {
      c.strokeStyle = '#738079'; c.beginPath();
      c.moveTo(x(cursor[0]), top); c.lineTo(x(cursor[0]), bottom); c.stroke();
    }
    for (const [series, axis, color] of [[rotor, left, motor], [shaft, right, output]]) {
      const y = value => bottom - (value - axis.min) / (axis.max - axis.min) * (bottom - top);
      c.lineWidth = 2; c.strokeStyle = color; c.beginPath();
      let previous;
      for (const sample of series.samples) {
        const xx = x(sample.time);
        if (!sample.join) c.moveTo(xx, y(sample.value));
        else {
          if (!travel && sample.step !== 0) {
            const distance = Math.abs(sample.step), forward = sample.step > 0;
            const firstEdge = forward ? 360 - previous.value : previous.value;
            const startX = x(previous.time), pixels = Math.max(1, Math.ceil(xx - startX));
            if (distance > 360 * (pixels + 2)) {
              // Each full pixel spans a complete turn. Bound drawing work for sparse imports.
              for (let k = 0; k <= pixels; k++) {
                const column = startX + k * (xx - startX) / pixels;
                c.moveTo(column, y(0)); c.lineTo(column, y(360));
              }
              c.moveTo(xx, y(sample.value));
            } else {
              for (let offset = firstEdge; forward ? offset <= distance : offset < distance; offset += 360) {
                const edgeX = startX + (xx - startX) * offset / distance;
                c.lineTo(edgeX, y(forward ? 360 : 0));
                c.moveTo(edgeX, y(forward ? 0 : 360));
              }
            }
          }
          c.lineTo(xx, y(sample.value));
        }
        previous = sample;
      }
      c.stroke();
      const marker = series.samples[selected] || (points.length === 1 && series.samples[0]);
      if (marker) {
        c.fillStyle = color; c.beginPath();
        c.arc(x(marker.time), y(marker.value), 3, 0, Math.PI * 2); c.fill();
      }
    }
    return {
      latest: [rotor.samples.at(-1).value, shaft.samples.at(-1).value],
      cursor: cursor && [rotor.samples[selected].value, shaft.samples[selected].value]
    };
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
  return {draw, nearest, singleTurn, motion};
})();
