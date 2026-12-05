const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const path = require('node:path');
const {test} = require('node:test');
const vm = require('node:vm');

const source = readFileSync(path.join(__dirname, '../static/shaft-chart.js'), 'utf8');
const chart = vm.runInNewContext(source + '\nShaftChart', {
  document: {documentElement: {}}, window: {devicePixelRatio: 1},
  getComputedStyle: () => ({getPropertyValue: name => name})
});

function plot(points, mode, selected = null, end, counts=false) {
  const labels = [], fills = [], dots = [], paths = {};
  let current = [];
  const ctx = {
    scale() {}, save() {}, restore() {}, rect() {}, clip() {}, clearRect() {},
    measureText: text => ({width: String(text).length * 6}),
    fillText(text, x, y) { labels.push({text: String(text), color: this.fillStyle, x, y}); },
    fillRect: (...rect) => fills.push(rect),
    beginPath() { current = []; },
    moveTo(x,y) { current.push({type: 'move', x, y}); },
    lineTo(x,y) { current.push({type: 'line', x, y}); },
    stroke() { (paths[this.strokeStyle] ??= []).push(...current); },
    arc(x,y) { dots.push({x,y}); }, fill() {}
  };
  const canvas = {clientWidth: 750, clientHeight: 250, closest: () => null, getContext: () => ctx};
  const readout = chart.draw(canvas, points, selected, mode, end, counts);
  return {labels, fills, dots, motor: paths['--motor'], output: paths['--output'], readout};
}

const point = (index, motor, output, segment = 0) => [index / 10, motor, index / 10, output, segment];
const types = path => path.map(vertex => vertex.type);
function axis(labels, shaft) {
  return labels.filter(label => label.color === '--' + shaft && label.text.endsWith('°'))
    .map(({text, x, y}) => ({value: parseFloat(text.replaceAll(',', '').replace('−','-')), x, y}));
}
function near(actual, expected, tolerance = 1e-7) {
  assert.ok(Math.abs(actual - expected) <= tolerance, 'expected ' + actual + ' to equal ' + expected);
}

test('working zero shifts only the output without changing motor samples or travel',()=>{
  const raw={output_frame:'servo',points:[point(0,900,90),point(1,1265,95)]};
  const before=JSON.stringify(raw);
  const changed=chart.referenced(raw,{counts:1024,motor_degrees:180});
  assert.equal(JSON.stringify(raw),before);
  const drawn=plot(changed.points,'fit',1);
  near(drawn.readout.latest[0],185);near(drawn.readout.latest[1],5);
  assert.equal(changed.points[0][1],raw.points[0][1]);
  assert.equal(changed.points[1][1]-changed.points[0][1],365);
  assert.equal(changed.points[1][0],raw.points[1][0]);
  const factory=chart.referenced({output_frame:'servo',points:[[null,null,1,90,0]]},{counts:1024,motor_degrees:null});
  assert.equal(factory.points[0][1],null);
  assert.equal(plot(factory.points,'fit').readout.latest[1],0);
  const sensor=chart.referenced({output_frame:'sensor',points:[point(0,0,128)]},{counts:1024,sensor_degrees:128});
  assert.equal(sensor.points[0][3],0);
});

test('counts axes use 16384 motor and 4096 output counts without changing data coordinates',()=>{
  const p=[point(0,90,90),point(1,91,91)];
  const counts=plot(p,'full',1,undefined,true), degrees=plot(p,'full',1);
  assert.ok(counts.labels.some(l=>l.color==='--motor' && l.text==='16384'));
  assert.ok(counts.labels.some(l=>l.color==='--output' && l.text==='4096'));
  assert.equal(counts.labels.some(l=>l.text.includes('°')),false);
  assert.deepEqual(counts.readout.latest,degrees.readout.latest);
  const fitted=plot(p,'fit',1,undefined,true);
  assert.ok(fitted.labels.filter(l=>l.color==='--output').every(l=>/^\d+$/.test(l.text)));
});

test('assigned angle aligns only the output and a factory servo while preserving measured travel',()=>{
  const raw={output_frame:'servo',points:[point(0,120,200),point(1,480,210)]};
  const before=JSON.stringify(raw);
  const shifted=chart.referenced(raw,{counts:200*4096/360,motor_degrees:120,angle_degrees:90});
  assert.deepEqual(Array.from(shifted.points[0]).slice(0,4),[0,120,0,90]);
  assert.equal(shifted.points[1][1]-shifted.points[0][1],360);
  assert.equal(shifted.points[1][3]-shifted.points[0][3],10);
  assert.equal(JSON.stringify(raw),before);
  const factory=chart.referenced({output_frame:'servo',points:[[null,null,1,200,0]]},
    {counts:200*4096/360,motor_degrees:null,angle_degrees:90});
  assert.equal(factory.points[0][1],null);assert.equal(factory.points[0][3],90);
});

test('stock position preview draws only the measured output including its axis and cursor',()=>{
  const p=[[null,null,0,90,0],[null,null,.11,91,0]];
  const view=plot(p,'fit',1);
  assert.equal(view.motor,undefined);
  assert.deepEqual(types(view.output),['move','line']);
  assert.equal(axis(view.labels,'motor').length,0);
  assert.equal(axis(view.labels,'output').length,5);
  assert.ok(axis(view.labels,'output').every(tick=>tick.x>600));
  assert.equal(view.readout.latest[0],undefined);
  assert.equal(view.readout.cursor[0],null);
  assert.equal(view.readout.cursor[1].angle,91);
});

test('live calibration retains re-arm history with a gap and resets only for a new attempt stage or run',()=>{
  const feed=chart.calibrationFeed();
  const cal={uid:'u',id:1,run_id:'r1',current_stage:'returns',live_shafts:{epoch:[1,1]}};
  const sample=(tick,motor=16384,output=2048)=>{
    cal.live_shafts.point=[tick,(tick-6)>>>0,motor,(tick-12)>>>0,output];
    return feed(cal);
  };
  sample(0xfffffff0);
  let live=sample(1499984,32768,1024);
  assert.equal(live.points.length,2);
  near(live.points[1][0],.25-1e-6); near(live.points[1][2],.25-2e-6);
  assert.equal(live.points[1][1],720); assert.equal(live.points[1][3],90);
  assert.equal(feed(cal).points.length,2);
  cal.live_shafts.epoch=[1,2];cal.live_shafts.point=null;
  assert.equal(feed(cal).points.length,2);
  live=sample(2999984);assert.equal(live.points.length,3);
  assert.notEqual(live.points[2][4],live.points[1][4]);near(live.points[2][0],.5-1e-6);
  for(const change of [()=>cal.live_shafts.epoch=[2,1],
      ()=>cal.current_stage='range',()=>cal.run_id='r2']){
    change();cal.live_shafts.point=null;
    assert.equal(feed(cal).points.length,0);
    assert.equal(sample(1499984).points.length,1);
  }
  for(let i=1;i<200;i++) live=sample(1499984+i*300000);
  assert.equal(live.points.length,128);
  live=sample(250000000);
  assert.equal(live.points.length,1); assert.ok(live.points[0][4]>0);
  assert.equal(feed(null).points.length,0);
});

test('a new capture occupies only the right-hand part of the fixed 30-second axis', () => {
  for (const mode of ['fit','full']) {
    const {labels, motor, readout} = plot([point(0,10,30),point(10,12,31)], mode, 0);
    const timeLabels = labels.filter(t => t.text.endsWith(' s'));
    assert.deepEqual(timeLabels.map(t => t.text), ['-30 s','-25 s','-20 s','-15 s','-10 s','-5 s','0 s']);
    const left = timeLabels[0].x, right = timeLabels.at(-1).x;
    near(motor[0].x, right - (right - left)/30);
    near(motor.at(-1).x, right);
    assert.equal(readout.cursor[0].age, -1);
  }
});

test('old samples do not affect fitted ranges, cursor values or paths at a window boundary', () => {
  const points = [[2,-10000,2,300,0],[70,30,69.9,300,0],[100,31,99.9,130,0]];
  const visible = chart.recentPoints(points, 100);
  assert.deepEqual(Array.from(visible), points.slice(1));
  const {labels, motor, output, readout} = plot(visible, 'fit', 0, 100);
  assert.equal(motor.length, 2);
  assert.equal(output.length, 1);
  assert.ok(axis(labels, 'motor').every(t => t.value >= 25 && t.value <= 35));
  assert.ok(axis(labels, 'output').every(t => t.value >= 125 && t.value <= 135));
  assert.equal(readout.cursor[0].age, -30);
  assert.ok(!readout.cursor[1]);
  near(plot(visible, 'full', 1, 100).readout.cursor[1].age, -.1);
});

test('the cursor reports each shaft in its own single-turn encoder counts', () => {
  const rows = [point(0, -360/16384, 1000*360/4096), point(1,0,1001*360/4096)];
  for (const mode of ['fit','full']) {
    const first = plot(rows,mode,0).readout.cursor, last = plot(rows,mode,1).readout.cursor;
    assert.equal(first[0].count,16383);
    assert.equal(last[0].count,0);
    assert.equal(last[1].count-first[1].count,1);
    assert.equal(last[1].count,1001);
  }
});

test('fit shows absolute phase and independently fits each shaft within a turn', () => {
  const points = [point(0,-240,305),point(1,-239,335)];
  const {motor, output, labels} = plot(points, 'fit');
  assert.deepEqual(plot(points), plot(points, 'fit'));
  const motorTicks = axis(labels, 'motor'), outputTicks = axis(labels, 'output');
  assert.ok(motorTicks.length >= 2 && outputTicks.length >= 2);
  assert.ok(motorTicks.every(tick=>tick.x<100));
  assert.ok(outputTicks.every(tick=>tick.x>600));
  for (const ticks of [motorTicks, outputTicks]) {
    assert.ok(ticks.every(tick => tick.value >= 0 && tick.value <= 360));
  }
  assert.ok(Math.max(...motorTicks.map(t => t.value)) < Math.min(...outputTicks.map(t => t.value)));
  for (const [ticks, path, phase] of [[motorTicks,motor,120],[outputTicks,output,305]]) {
    const [a,b] = ticks;
    const pixelY = a.y + (phase-a.value)*(b.y-a.y)/(b.value-a.value);
    assert.ok(Math.abs(path[0].y-pixelY) <= 6, 'wrapped sample must agree with its axis');
  }
});

test('full phase splits forward and reverse zero crossings at the same interpolated timestamp', () => {
  const {motor, output, fills, dots, labels} = plot(
    [point(0,358,358),point(1,362,2),point(2,358,358)], 'full');
  assert.deepEqual(motor, output);
  assert.deepEqual(types(motor), ['move','line','move','line','line','move','line']);
  near(motor[1].x, (motor[0].x+motor[3].x)/2);
  near(motor[1].x, motor[2].x);
  near(motor[4].x, motor[5].x);
  near(motor[1].y, motor[5].y);
  assert.ok(motor[1].y < motor[2].y);
  const degrees = labels.filter(t => t.text.endsWith('°')).map(t => parseFloat(t.text));
  assert.equal(Math.min(...degrees), 0);
  assert.equal(Math.max(...degrees), 360);
  assert.equal(fills.length, 0);
  assert.equal(dots.length, 0);
});

test('multi-turn phase uses measured travel for all forward and reverse seam crossings', () => {
  const points = [point(0,30,100),point(1,810,105),point(2,30,100)];
  for (const mode of ['fit','full']) {
    const {motor, fills, dots} = plot(points, mode);
    const seams = [];
    for (let i=1; i<motor.length; i++) {
      if (motor[i].type !== 'move') continue;
      near(motor[i-1].x, motor[i].x);
      seams.push([motor[i].x, Math.sign(motor[i].y-motor[i-1].y)]);
    }
    assert.deepEqual(seams.map(([,direction]) => direction), [1,1,-1,-1]);
    const halfWidth = (motor.at(-1).x-motor[0].x)/2;
    const expected = [(360-30)/780,(720-30)/780,1+(810-720)/780,1+(810-360)/780];
    for (let i=0; i<expected.length; i++) near((seams[i][0]-motor[0].x)/halfWidth,expected[i]);
    assert.equal(fills.length, 0);
    assert.equal(dots.length, 0);
  }
});

test('captures break the line and only the cursor or a singleton carries point marks', () => {
  const points = [point(0,10,90),point(1,20,92),point(2,80,95,1),point(3,70,94,1)];
  for (const mode of ['fit','full']) {
    const {motor,output,dots} = plot(points, mode);
    assert.deepEqual(types(motor), ['move','line','move','line']);
    assert.deepEqual(types(output), types(motor));
    assert.equal(dots.length, 0);
    assert.equal(plot(points,mode,1).dots.length, 2);
    assert.equal(plot(points.slice(0,1),mode).dots.length, 2);
  }
});
