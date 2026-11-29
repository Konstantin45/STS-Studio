const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const source = readFileSync(path.join(__dirname, '../static/overview.js'), 'utf8');

function consoleFixture() {
  const elements = new Map();
  function el(id) {
    if (!elements.has(id)) elements.set(id, {
      value: '', dataset: {}, style: {setProperty() {}}, parentElement: {},
      classList: {toggle() {}}, setAttribute() {}, addEventListener() {},
      validity: {valid: true}, reportValidity: () => true,
      get valueAsNumber() { return Number(this.value); }
    });
    return elements.get(id);
  }
  el('ov-setting').value = '48';
  const device = {id: 1, uid: 'test', model: '9.3', caps: 128, relative_turns: true};
  const feedback = {id: 1, updated: Date.now()/1000, mode: 0, mode_options: [0,1,2,3,4],
    torque: 0, lock: 1, alarm: 0, pending: 0, loop: 0, current: 1, limit: 685, acceleration: 35,
    resolution: 1, config: 4, min_position: 0, max_position: 4095, position: 300,
    goal_position: 300, goal_speed: 72, voltage: 12};
  const state = {source: 'live', view: 'monitor', port: 'test', overview: feedback,
    routed_moves: true, relative_turn_moves: true};
  const calls = [];
  let unblock, render;
  const api = (name, args) => {
    calls.push({name, args});
    return new Promise(resolve => { unblock = resolve; });
  };
  const window = {render: () => render(), addEventListener() {}};
  const overview = vm.runInNewContext(source + '\nOverview', {document: {getElementById: el, addEventListener() {}},
    window, state, api, refresh: () => render(), notice() {}, performance, crypto: {randomUUID: () => 'test'}});
  render = () => overview.render(state, device, false, false);
  render();
  return {el, feedback, calls, render, complete: async () => { unblock(); await new Promise(setImmediate); }};
}

test('Stop supersedes queued turns and remains available while enabling or moving', async () => {
  const {el, feedback, calls, render, complete} = consoleFixture();
  const enable = el('ov-enable'), stop = el('ov-stop');
  assert.ok(!enable.disabled && stop.disabled);
  enable.onclick();
  assert.ok(enable.disabled && !stop.disabled);
  stop.onclick();
  feedback.torque = 1;
  await complete();
  assert.equal(calls.at(-1).name, 'release');
  feedback.torque = 0;
  await complete();
  assert.ok(!enable.disabled && stop.disabled);

  feedback.torque = 1;
  render();
  el('ov-turns').value = '30';
  const submit = () => el('ov-motion').onsubmit({preventDefault() {}});
  submit();
  submit();
  stop.onclick();
  await complete();
  assert.deepEqual(calls.map(c => c.name), ['hold', 'release', 'move_routed', 'release']);
  assert.equal(calls[2].args.turns, 30);
  await complete();
});

test('automatic settings use one write and preserve the observed register during an edit', async () => {
  const {el, feedback, calls, render, complete} = consoleFixture();
  const mode = el('ov-mode'), loop = el('ov-loop'), input = el('ov-setting-value');
  mode.onchange({target:mode});
  assert.equal(calls.length, 0);
  mode.value = '1';
  mode.onchange({target:mode});
  assert.equal(calls.at(-1).name, 'operating_mode_set');
  feedback.mode = 1;
  await complete();
  assert.equal(loop.disabled, true);
  feedback.mode = 0;
  render();
  loop.value = '1';
  loop.onchange({target:loop});
  assert.equal(calls.at(-1).name, 'control_loop_set');
  feedback.loop = 1;
  await complete();
  input.value = '63.4';
  input.oninput();
  feedback.limit = 640;
  render();
  assert.equal(input.value, '63.4');
  input.onchange();
  el('ov-setting-form').onsubmit({preventDefault() {}});
  assert.equal(calls.length, 3);
  assert.equal(calls[2].name, 'register_set');
  assert.equal(calls[2].args.expected, 685);
  assert.equal(calls[2].args.value, 634);
  await complete();
  el('ov-setting').value = '41';
  el('ov-setting').onchange();
  assert.equal(Number(input.value), 35);
  assert.equal(calls.length, 3);
});
