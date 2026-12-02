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
    goal_position: 300, goal_speed: 72, voltage: 12, speed_divisor:50, max_profile_speed:3250,
    current_limit:500, max_acceleration:50, default_acceleration:50};
  const state = {source: 'live', view: 'monitor', port: 'test', overview: feedback,telemetry_fresh:true,
    routed_moves: true, relative_turn_moves: true};
  const calls = [];
  let unblock, render;
  const api = (name, args) => {
    calls.push({name, args});
    return new Promise(resolve => { unblock = resolve; });
  };
  const window = {render: () => render(), addEventListener() {}};
  const overview = vm.runInNewContext(source + '\nOverview', {document: {getElementById: el, addEventListener() {}},
    window, state, api, fmt: (v,d=2)=>v.toFixed(d), refresh: () => render(), notice() {}, performance, crypto: {randomUUID: () => 'test'}});
  render = () => overview.render(state, device, state.calibration?.state==='running', state.maintenance?.state==='running');
  render();
  return {el, feedback, state, device, calls, render, complete: async () => { unblock(); await new Promise(setImmediate); }};
}

test('Actual turns displays calibrated signed position independently of the relative command', () => {
  const {el, state, render} = consoleFixture();
  el('ov-turns').value = '30';
  state.trace = {turns:{origin:'encoder',output:0}};
  for (const [turns, label] of [[.25,'+0.3'],[-.25,'-0.3'],[-1/4096,'0.0'],[1,'+1.0'],[null,'—']]) {
    state.actual_output_turns = turns;
    render();
    assert.equal(el('ov-actual-turns').textContent, label);
    assert.equal(el('ov-turns').value, '30');
  }
});

test('draft target stays editable while sent goal and torque follow fresh native feedback',()=>{
  const {el,state,feedback,render}=consoleFixture();
  el('ov-target').value='90';el('ov-target').oninput();
  feedback.goal_position=2048;feedback.position=1024;feedback.torque=1;render();
  assert.equal(el('ov-target').value,'90');assert.equal(el('ov-target-label').textContent,'Draft target (°)');
  assert.equal(el('ov-goal-feedback').textContent,'180.00°');assert.equal(el('ov-angle-actual').textContent,'Actual 90.00°');
  assert.equal(el('ov-enable').textContent,'Enabled');
  state.telemetry_fresh=false;render();
  assert.equal(el('ov-enable').textContent,'Enable (unknown)');assert.equal(el('ov-enable').disabled,true);
  assert.equal(el('ov-goal-feedback').textContent,'—');assert.equal(el('ov-angle-actual').textContent,'Actual —');
  assert.match(el('ov-status').textContent,/fresh servo feedback/);
  state.source='capture';state.port='';state.telemetry_fresh=true;render();
  assert.equal(el('ov-enable').dataset.held,'false');assert.equal(el('ov-goal-feedback').textContent,'—');
  assert.match(el('ov-status').textContent,/Disconnected/);
  state.source='live';state.port='test';feedback.torque=0;render();
  assert.equal(el('ov-enable').textContent,'Enable');assert.equal(el('ov-enable').disabled,false);
});

test('telemetry uses phase current, signed drive duty and measured output speed', () => {
  const {el, feedback, state, device, render} = consoleFixture();
  device.board=1;
  device.kinematics=true;
  Object.assign(feedback,{current:20,current_peak:2010,mode:4});
  state.details={applied_pwm:-321,kinematics:{output:{speed_deg_s:12.75}}};
  render();
  assert.equal(el('ov-current').textContent,'≈130 mA');
  assert.equal(el('ov-output').textContent,'-32.1%');
  assert.equal(el('ov-speed-feedback').textContent,'12.8 °/s');
  feedback.current=null;
  state.details.kinematics.output.speed_deg_s=null;
  render();
  assert.equal(el('ov-current').textContent,'—');
  assert.equal(el('ov-speed-feedback').textContent,'—');
  Object.assign(device,{board:undefined,kinematics:false});
  Object.assign(feedback,{current:-3,speed:100,load:95,mode:0});
  state.details={};
  render();
  assert.equal(el('ov-current').textContent,'-19.5 mA');
  assert.equal(el('ov-output').textContent,'9.5%');
  assert.equal(el('ov-speed-feedback').textContent,'8.8 °/s');
  assert.equal(el('ov-hint').hidden,true);
});

test('source firmware uses native hold and move without legacy routed packets or extra turns',async()=>{
  const {el,device,feedback,calls,render,complete}=consoleFixture();
  device.source_firmware={version:'0.5.19'};
  delete device.caps;delete device.relative_turns;feedback.mode_options=[];
  render();
  assert.equal(el('ov-turns').disabled,true);
  assert.equal(el('ov-route').disabled,true);
  assert.equal(el('ov-route-name').textContent,'Shortest');
  el('ov-enable').onclick();
  assert.equal(calls.at(-1).name,'hold');
  feedback.torque=1;await complete();
  el('ov-target').value='90';el('ov-turns').value='3';
  el('ov-motion').onsubmit({preventDefault(){}});
  assert.equal(calls.at(-1).name,'move');
  assert.equal(calls.at(-1).args.position,1024);
  assert.equal(calls.at(-1).args.route,undefined);
  assert.equal(calls.at(-1).args.turns,undefined);
  await complete();
});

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

test('header Stop cancels calibration through its owner even without overview feedback', async () => {
  const {el,state,calls,render,complete}=consoleFixture();
  state.view='calibration';
  state.calibration={state:'running'};
  state.overview={};
  render();
  assert.equal(el('ov-enable').disabled,true);
  assert.equal(el('ov-stop').disabled,false);
  el('ov-stop').onclick();
  assert.equal(calls.at(-1).name,'calibration_stop');
  assert.equal(calls.at(-1).args.id,1);
  assert.equal(el('ov-stop').textContent,'Stopping…');
  assert.equal(el('ov-stop').disabled,true);
  el('ov-stop').onclick();
  assert.equal(calls.length,1);
  await complete();
  assert.equal(el('ov-stop').disabled,true);
  state.calibration.state='stopped';
  state.maintenance={state:'running'};
  render();
  assert.equal(el('ov-stop').disabled,true);
  assert.equal(calls.some(c=>c.name==='release'),false);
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
  assert.equal(Number(input.value), 307.6);
  assert.equal(Number(input.max), 439.5);
  assert.match(input.title,/439.5 °\/s²/);
  assert.equal(calls.length, 3);
  input.value = '87.9';
  input.oninput();
  input.onchange();
  assert.equal(calls[3].args.value, 10);
  assert.equal(calls[3].args.expected, 35);
  await complete();
  input.value = '0';
  input.oninput();
  input.onchange();
  assert.equal(calls[4].args.value, 0);
  await complete();
});

test('speed, PWM, step and current entries reach the native API in the right units', async () => {
  const {el,feedback,calls,render,complete} = consoleFixture();
  feedback.torque=1;
  const target=el('ov-target'), submit=()=>el('ov-motion').onsubmit({preventDefault() {}});
  for (const [mode,input,expected,unit] of [
    [1,-90,-1000,'Speed (°/s)'], [2,-63.4,-634,'Drive command (%)'],
    [3,-45,-256,'Relative angle (°)'],[4,-10,-50,'Current command (%)']
  ]) {
    feedback.mode=mode;
    if (mode===3) feedback.resolution=2;
    render();
    assert.equal(el('ov-target-label').textContent,unit);
    target.value=String(input);
    submit();
    assert.equal(calls.at(-1).name,'drive_set');
    assert.equal(calls.at(-1).args.value,expected);
    await complete();
  }
  feedback.mode=1;
  feedback.config=0;
  render();
  target.value='-90';
  submit();
  assert.equal(calls.at(-1).args.value,-20);
  await complete();
  feedback.speed_divisor=1;
  render();
  assert.equal(el('ov-target-label').textContent,'Speed (register units)');
  target.value='-90';
  submit();
  assert.equal(calls.at(-1).args.value,-90);
  await complete();
});

test('position speed preserves its existing register until edited and honors configured limits', async () => {
  const {el,feedback,calls,render,complete}=consoleFixture();
  const speed=el('ov-speed');
  assert.equal(speed.value,'6');
  assert.equal(Number(speed.max),286);
  el('ov-enable').onclick();
  assert.equal(calls.at(-1).args.speed,72);
  await complete();
  feedback.torque=1; feedback.loop=1;
  render();
  speed.value='90'; speed.oninput();
  el('ov-motion').onsubmit({preventDefault() {}});
  assert.equal(calls.at(-1).args.speed,1024);
  await complete();
  feedback.config=0;
  render();
  speed.value='90'; speed.oninput();
  el('ov-motion').onsubmit({preventDefault() {}});
  assert.equal(calls.at(-1).args.speed,20);
  await complete();
});
