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

function plot(points, mode, selected = null, end) {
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
  const readout = chart.draw(canvas, points, selected, mode, end);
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
