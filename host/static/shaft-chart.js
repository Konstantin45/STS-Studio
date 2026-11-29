'use strict';
const ShaftChart = (() => {
  const palette = getComputedStyle(document.documentElement);
  const motor = palette.getPropertyValue('--motor').trim(), output = palette.getPropertyValue('--output').trim();
  const scales = new WeakMap();
  const fullScale = {min: 0, max: 360};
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
    if (!p) return {turns:trace.turns,latest:{motor:[null,null,null],output:[null,null,null]},points:[]};
    const key=[trace.capture_id,trace.count,points.length,p[0],p[2]].join('/');
    if (motionCache?.key!==key && p[5]) {
      // Servo timestamp, turns, rpm, degrees/s, degrees/s² and encoder epoch.
      const history=points.map(p=>{
        const m=p[5]?.[0], o=p[5]?.[1];
        return [m?.[0]??p[0],m?.[3]??null,m?.[4]??null,o?.[0]??p[2],o?.[3]??null,o?.[4]??null,
          p[4],p[6]?.[0]??m?.[5],p[6]?.[1]??o?.[5]];
      });
      const rates=axis=>axis ? [axis[3],axis[4],axis[2]] : [null,null,null];
      motionCache={key,updated:performance.now(),points:history,source:'servo',turns:trace.turns,
        latest:{motor:rates(p[5][0]),output:rates(p[5][1])}};
    } else if (motionCache?.key!==key) {
      const estimates=points.map(p=>[p[0],null,null,p[2],null,null,p[4]]);
      const turns={origin:trace.count>points.length?'window':'capture'};
      const latest={};
      for (const [shaft,col,offset,period,resolution] of [
        ['motor',0,0,motorPeriod,360/16384],['output',2,3,360,360/4096]
      ]) {
        let samples=[], first=0, displacement=0, previous=null, fit=null;
        for (const [i,point] of points.entries()) {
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
            fit=estimate(samples,first,resolution);
          }
          for (let k=0;k<3;k++) estimates[i][offset+k]=fit[k];
          previous=point;
        }
        turns[shaft]=displacement/360;
        latest[shaft]=trace.seconds-p[col]>.25 ? [null,null,null] :
          [fit[1],fit[2],Number.isFinite(fit[1])?fit[1]/6:null];
      }
      motionCache={key,updated:performance.now(),points:estimates,latest,source:'host',
        turns:trace.turns ?? (trace.retained===points.length ? turns : null)};
    }
    if (live && performance.now()-motionCache.updated>2500)
      return {...motionCache,stale:true,latest:{motor:[null,null,null],output:[null,null,null]}};
    return motionCache;
  }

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
    const margin = canvas.closest('.graphs')?.querySelector('.motion-plot:not([hidden])') ? 45 : 0;
    const xLeft = Math.max(margin,axisWidth(left)), xRight = width - Math.max(margin,fullTurn ? 10 : axisWidth(right));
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
  function drawRate(canvas, reference, points, field) {
    const axes=scales.get(reference), width=canvas.clientWidth, height=canvas.clientHeight;
    if (!width || !height) return;
    const ratio=window.devicePixelRatio||1;
    canvas.width=width*ratio; canvas.height=height*ratio;
    const c=canvas.getContext('2d');
    c.scale(ratio,ratio); c.font='10px Consolas, monospace';
    if (!axes || !points.some(p=>Number.isFinite(p[field]) || Number.isFinite(p[field+3]))) {
      c.fillStyle='#516661'; c.textAlign='center'; c.fillText('Insufficient timed samples',width/2,height/2);
      return;
    }
    const {xLeft,xRight,start,end}=axes, top=7, bottom=height-8;
    const x=t=>xLeft+(t-start)/(end-start||1)*(xRight-xLeft);
    c.lineWidth=1; c.strokeStyle='#e0e6e3'; c.beginPath();
    for (const y of [top,(top+bottom)/2,bottom]) {c.moveTo(xLeft,y); c.lineTo(xRight,y);}
    c.stroke();
    for (const [time,color] of [[3,output],[0,motor]]) {
      const col=time+field, values=points.map(p=>p[col]).filter(Number.isFinite);
      if (!values.length) continue;
      const max=Math.max(1,...values.map(Math.abs)), y=v=>(top+bottom)/2-v/max*(bottom-top)/2;
      c.fillStyle=color; c.textAlign=time?'left':'right';
      for (const value of [-max,0,max]) {
        const label=Math.abs(value)>=1000 ? (value/1000).toFixed(1)+'k' : String(Number(value.toPrecision(2)));
        c.fillText(label,time?xRight+4:xLeft-4,y(value)+3);
      }
      c.strokeStyle=color; c.lineWidth=2; c.beginPath();
      let prior=null;
      for (const p of points) {
        if (!Number.isFinite(p[col])) {prior=null; continue;}
        const epoch=time?8:7;
        if (prior && p[6]===prior[6] && p[epoch]===prior[epoch]) c.lineTo(x(p[time]),y(p[col]));
        else c.moveTo(x(p[time]),y(p[col]));
        prior=p;
      }
      c.stroke();
    }
  }
  return {draw, nearest, singleTurn, motion, drawRate, fit: canvas => scales.delete(canvas)};
})();
