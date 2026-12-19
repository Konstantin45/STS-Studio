'use strict';
const ShaftChart = (() => {
  const palette = getComputedStyle(document.documentElement);
  const motor = palette.getPropertyValue('--motor').trim(), output = palette.getPropertyValue('--output').trim();
  const scales = new WeakMap();
  const fullScale = {min: 0, max: 360, step: 90};
  const windowSeconds = 30;
  const recentPoints = (points, end) => points.filter(p => Math.max(p[0], p[2]) >= end - windowSeconds);
  const singleTurn = degrees => ((degrees % 360) + 360) % 360;
  const signedStep = (step, period) => step - Math.floor(step / period + .5) * period;
  function referenced(trace, reference) {
    if (!reference) return trace;
    const outputOrigin=trace.output_frame==='servo'?reference.counts*360/4096:reference.sensor_degrees;
    const assigned=reference.angle_degrees || 0;
    const points=trace.points.map(point=>{
      const copy=[...point];
      if (Number.isFinite(copy[3]) && Number.isFinite(outputOrigin)) copy[3]+=assigned-outputOrigin;
      return copy;
    });
    return {...trace,points};
  }
  // Keep the signed travel as well as the phase so a complete revolution survives sampling.
  function shaftSeries(points, col, start) {
    const samples = [], axis = col / 2;
    let min = Infinity, max = -Infinity, previous, previousEpoch;
    for (const [index, point] of points.entries()) {
      if (!Number.isFinite(point[col]) || !Number.isFinite(point[col+1]) || point[col] < start) {
        previous = previousEpoch = null;
        continue;
      }
      const phase = singleTurn(point[col + 1]), epoch = point[5]?.[axis]?.[5];
      const join = previous && point[4] === previous[4] &&
        (previousEpoch == null || epoch == null || previousEpoch === epoch);
      let step = 0;
      if (join) {
        if (col === 0) step = point[1] - previous[1];
        else if (Number.isFinite(point[7]) && Number.isFinite(previous[7])) step = point[7] - previous[7];
        else step = signedStep(point[3] - previous[3], 360);
      } else {
        previousEpoch = null;
      }
      min = Math.min(min, phase);
      max = Math.max(max, phase);
      if (join && (phase - step < 0 || phase - step >= 360)) {
        min = 0;
        max = 360;
      }
      samples.push({index, time: point[col], value: phase, step, join: Boolean(join)});
      previous = point;
      if (epoch != null) previousEpoch = epoch;
    }
    return {samples, min, max};
  }

  function angleScale(series, mode, countsPerTurn=360) {
    if (mode === 'full' || !series.samples.length) return fullScale;
    const factor=countsPerTurn/360, counts=countsPerTurn!==360;
    const pad = Math.max(counts?1:.35, (series.max - series.min) * factor * .035);
    const lo = Math.max(0, series.min*factor - pad);
    const hi = Math.min(countsPerTurn, series.max*factor + pad);
    const steps = counts?[1,2,5,10,20,50,100,200,500,1000,2000,4096]:[.25,.5,1,2,5,10,15,30,45,60,90];
    for (const step of steps) {
      const low = Math.floor(lo / step), high = Math.ceil(hi / step);
      if (high - low > 4) continue;
      let base = Math.max(high - 4, Math.min(low, Math.round((hi + lo) / (2 * step)) - 2));
      base = Math.max(0, Math.min(countsPerTurn / step - 4, base));
      return {min: base * step/factor, max: (base + 4) * step/factor, step:step/factor};
    }
    return fullScale;
  }

  function draw(canvas, points, selected, mode = 'fit', end = Math.max(points.at(-1)?.[0], points.at(-1)?.[2]), counts=false,
                {duration=windowSeconds,targets=[],showMotor=true,focus=false}={}) {
    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (!width || !height) return;
    const ratio = window.devicePixelRatio || 1;
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
    const c = canvas.getContext('2d');
    c.scale(ratio, ratio);
    c.font = focus?'14px Consolas, monospace':'11px Consolas, monospace';
    if (!points.length) {
      c.fillStyle = '#516661';
      c.textAlign = 'center';
      c.fillText('No timed samples', width / 2, height / 2);
      scales.delete(canvas);
      return;
    }
    const start = end - duration;
    const rotor = shaftSeries(showMotor?points:[], 0, start), shaft = shaftSeries(points, 2, start);
    // Target is a step on the output clock. Never interpolate a ramp between commands.
    const goals=shaft.samples.map(s=>({...s,value:targets[s.index]}));
    for (const s of goals) if (Number.isFinite(s.value)) {
      shaft.min=Math.min(shaft.min,s.value);
      shaft.max=Math.max(shaft.max,s.value);
    }
    const left = angleScale(rotor, mode, counts?16384:360), right = angleScale(shaft, mode, counts?4096:360);
    const label = (axis, i) => {
      const value=(axis.min + i * axis.step)*(counts?(axis===left?16384:4096)/360:1);
      return counts?String(Math.round(value)||0):Number(value.toFixed(2)).toLocaleString('en-US')+'°';
    };
    const rows = [0, 1, 2, 3, 4];
    const margin = axis => Math.max(...rows.map(i => c.measureText(label(axis, i)).width)) + 8;
    const outputOnly=!rotor.samples.length && shaft.samples.length>0;
    const xLeft = outputOnly?8:margin(left), xRight = width - margin(right), top = 10, bottom = height - 23;
    scales.set(canvas, {start, end, xLeft, xRight});
    const x = stamp => xLeft + (stamp - start) / duration * (xRight - xLeft);
    function grid(x1, y1, x2, y2) {
      c.strokeStyle = '#e0e6e3'; c.beginPath(); c.moveTo(x1, y1); c.lineTo(x2, y2); c.stroke();
    }
    c.lineWidth = 1;
    for (const i of rows) {
      const row = bottom - i * (bottom - top) / 4;
      grid(xLeft, row, xRight, row);
      if (!outputOnly) {
        c.textAlign = 'right'; c.fillStyle = motor;
        c.fillText(label(left, i), xLeft - 5, row + 3);
      }
      c.textAlign = 'left'; c.fillStyle = output;
      c.fillText(label(right, i), xRight + 5, row + 3);
    }
    const tick = [1,2,5,10,15,20,30,60].find(d=>duration%d===0 && duration/d<=Math.max(2,Math.min(10,Math.floor((xRight-xLeft)/62))));
    for (let age = -duration; age <= 0; age += tick) {
      const col = x(end + age);
      grid(col, top, col, bottom);
      c.fillStyle = '#516661'; c.textAlign = 'center';
      const text = age + ' s', half = c.measureText(text).width / 2;
      c.fillText(text, Math.max(half, Math.min(width - half, col)), height - 5);
    }
    const selectedSamples = [rotor, shaft].map(series =>
      selected != null && series.samples.find(s => s.index === selected));
    const cursor = selectedSamples.find(Boolean);
    if (cursor) {
      c.strokeStyle = '#738079'; c.beginPath();
      c.moveTo(x(cursor.time), top); c.lineTo(x(cursor.time), bottom); c.stroke();
    }
    for (const [series, axis, color] of [[rotor, left, motor], [shaft, right, output]]) {
      if (!series.samples.length) continue;
      const y = value => bottom - (value - axis.min) / (axis.max - axis.min) * (bottom - top);
      c.lineWidth = 2; c.strokeStyle = color; c.beginPath();
      let previous;
      for (const sample of series.samples) {
        const xx = x(sample.time);
        if (!sample.join) c.moveTo(xx, y(sample.value));
        else {
          if (sample.step !== 0) {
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
      const marker = selectedSamples[series === rotor ? 0 : 1] || (series.samples.length === 1 && series.samples[0]);
      if (marker) {
        c.fillStyle = color; c.beginPath();
        c.arc(x(marker.time), y(marker.value), 3, 0, Math.PI * 2); c.fill();
      }
    }
    if (goals.some(s=>Number.isFinite(s.value))) {
      const y=v=>bottom-(v-right.min)/(right.max-right.min)*(bottom-top);
      c.save();
      c.lineWidth=focus?3:2.4; c.strokeStyle='#e7a100'; c.setLineDash([8,4]); c.beginPath();
      let prev;
      for (const sample of goals) {
        if (!Number.isFinite(sample.value)) {prev=null;continue;}
        const xx=x(sample.time);
        if (prev && sample.join) {
          c.lineTo(xx,y(prev.value));
          if (Math.abs(prev.value-sample.value)>180) c.moveTo(xx,y(sample.value));
          else c.lineTo(xx,y(sample.value));
        } else c.moveTo(xx,y(sample.value));
        prev=sample;
      }
      c.stroke();c.restore();
    }
    return {
      target:goals.at(-1)?.value,
      cursorTarget:cursor && targets[cursor.index],
      latest: [rotor.samples.at(-1)?.value, shaft.samples.at(-1)?.value],
      cursor: cursor && selectedSamples.map((sample, i) => {
        if (!sample) return null;
        const countsPerTurn = i === 0 ? 16384 : 4096;
        return {age:sample.time-end, angle:sample.value, count:Math.round(sample.value*countsPerTurn/360) % countsPerTurn};
      })
    };
  }

  function nearest(canvas, points, offset) {
    const axes = scales.get(canvas);
    if (!axes || !points.length) return null;
    const fraction = Math.max(0, Math.min(1, (offset - axes.xLeft) / (axes.xRight - axes.xLeft)));
    const time = axes.start + fraction * (axes.end - axes.start);
    let best = null, closest = Infinity;
    for (const [index, p] of points.entries()) {
      const distance = Math.min(Number.isFinite(p[0]) && p[0] >= axes.start ? Math.abs(p[0] - time) : Infinity,
                                Number.isFinite(p[2]) && p[2] >= axes.start ? Math.abs(p[2] - time) : Infinity);
      if (distance < closest) { best = index; closest = distance; }
    }
    return best;
  }
  function calibrationFeed() {
    let scope='', epoch='', previous, elapsed=0, segment=0, points=[];
    return function observe(cal) {
      const live=cal?.live_shafts;
      const next=live ? JSON.stringify([cal.uid,cal.id,cal.run_id,cal.current_stage||cal.phase,live.epoch?.[0]]) : '';
      if (scope!==next) {scope=next; previous=null; elapsed=segment=0; points=[];}
      const currentEpoch=JSON.stringify(live?.epoch);
      if (epoch!==currentEpoch) {epoch=currentEpoch; segment++;}
      const p=live?.point;
      if (p && p[0]!==previous?.[0]) {
        const dt=previous ? (p[0]-previous[0])>>>0 : 0;
        if (dt>=2**31) {points=[]; elapsed=segment=0;}
        else {elapsed+=dt/6e6; if (dt>6e6) segment++;}
        const stamp=tick=>elapsed-((p[0]-tick)>>>0)/6e6;
        const last=points.at(-1);
        const motor=last && last[4]===segment ? last[1]+((p[2]-previous[2])|0)*360/16384 : p[2]*360/16384;
        points.push([stamp(p[1]),motor,stamp(p[3]),p[4]*360/4096,segment]);
        while (points.length && (points.length>128 || Math.max(points[0][0],points[0][2])<elapsed-windowSeconds)) points.shift();
        previous=p;
      }
      return {points,scope,end:elapsed,tick:previous?.[0]};
    };
  }
  return {draw, nearest, recentPoints, calibrationFeed, referenced};
})();
