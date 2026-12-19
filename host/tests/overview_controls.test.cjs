const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const source = readFileSync(path.join(__dirname, '../static/angle-units.js'), 'utf8')+'\n'+
  readFileSync(path.join(__dirname, '../static/overview.js'), 'utf8');

function consoleFixture() {
  const elements = new Map();
  function el(id) {
    if (!elements.has(id)) elements.set(id, {
      value: '', dataset: {}, style: {setProperty() {}}, parentElement: {},children:[],
      append(...children){this.children.push(...children);},replaceChildren(){this.children=[];},
      prepend(...children){this.children.unshift(...children);},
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
  const overview = vm.runInNewContext(source + '\nOverview', {document: {getElementById: el, createElement:()=>el(Symbol()), addEventListener() {}},
    window, state, api, fmt: (v,d=2)=>v.toFixed(d), refresh: () => render(), notice() {}, performance, crypto: {randomUUID: () => 'test'}});
  render = () => overview.render(state, device, state.calibration?.state==='running', state.maintenance?.state==='running');
  el('ov-motion').requestSubmit=()=>el('ov-motion').onsubmit({preventDefault(){}});
  render();
  return {el, feedback, state, device, calls, render, complete: async () => { unblock(); await new Promise(setImmediate); }};
}

function groupedFixture() {
  const f=consoleFixture(),{state,device,feedback,el,render}=f;
  state.selected=1;state.devices=[{id:2,uid:'factory',model:'9.3'},device];
  state.monitor_nodes=[
    {id:1,overview:feedback,telemetry_fresh:true,control:{mode_options:[0],position_min_deg:0,position_max_deg:359.9,speed_min_deg_s:.088,speed_max_deg_s:285.64}},
    {id:2,overview:{...feedback,id:2,torque:1,position:2048},telemetry_fresh:true,
      control:{mode_options:[0],position_min_deg:10.3,position_max_deg:270.9,speed_min_deg_s:4.39,speed_max_deg_s:359.91}}];
  render();
  const checkbox=id=>el('ov-device-options').children[id-1].children[0];
  const pick=(id,checked)=>{const input=checkbox(id);input.checked=checked;input.onchange();};
  return {...f,pick,checkbox};
}
test('checkboxes target the checked IDs with common bounds and enable only released members',async()=>{
  const {el,state,feedback,pick,checkbox,calls,complete}=groupedFixture();
  assert.ok(checkbox(1).checked && !checkbox(2).checked);
  pick(2,true);
  assert.equal(el('ov-angle-actual').textContent,'2 selected');
  assert.equal(el('ov-enable').textContent,'Enable remaining');assert.equal(el('ov-go').disabled,true);
  assert.deepEqual([el('ov-target').min,el('ov-target').max,el('ov-speed').min,el('ov-speed').max],[10.3,270.9,5,285]);
  el('ov-speed').value='100';el('ov-enable').onclick();
  assert.deepEqual(JSON.parse(JSON.stringify(calls.at(-1))),{name:'group_enable',args:{ids:[1],speed_deg_s:100}});
  feedback.torque=1;await complete();
  assert.equal(el('ov-enable').textContent,'Enabled');
  el('ov-target').value='90';el('ov-motion').onsubmit({preventDefault(){}});
  assert.deepEqual(JSON.parse(JSON.stringify(calls.at(-1))),{name:'group_move',args:{ids:[1,2],degrees:90,speed_deg_s:100}});
  el('ov-stop').onclick();await complete();
  assert.deepEqual(JSON.parse(JSON.stringify(calls.at(-1))),{name:'group_stop',args:{ids:[1,2]}});
  await complete();assert.equal(state.selected,1);
});
test('a secondary device can move while the primary is stale; deselect all and stale group cannot move',async()=>{
  const {el,state,feedback,pick,calls,render,complete}=groupedFixture();
  pick(2,true);pick(1,false);
  state.error='ID 1 timed out';state.monitor_nodes[0].telemetry_fresh=false;render();
  assert.equal(el('ov-angle-actual').textContent,'Actual 180.00°');assert.equal(el('ov-loop').disabled,true);
  el('ov-speed').value='20';el('ov-target').value='150';el('ov-motion').onsubmit({preventDefault(){}});
  assert.deepEqual(JSON.parse(JSON.stringify(calls[0])),{name:'group_move',args:{ids:[2],degrees:150,speed_deg_s:20}});
  await complete();
  state.monitor_nodes[1].telemetry_fresh=false;render();
  assert.equal(el('ov-go').disabled,true);assert.equal(el('ov-stop').disabled,false);
  pick(2,false);render();assert.equal(el('ov-enable').disabled,true);assert.equal(el('ov-stop').disabled,true);
  assert.equal(el('ov-angle-actual').textContent,'0 selected');assert.equal(calls.length,1);
});

function mirrorFixture() {
  const f=groupedFixture();
  f.state.group_mirror_control=3;f.feedback.torque=1;f.pick(2,true);
  f.el('ov-target').value='176';f.el('ov-mirror-toggle').onclick();
  const center=id=>f.el('ov-mirror-members').children[id-1].children[1].children[0];
  const direction=id=>f.el('ov-mirror-members').children[id-1].children[2].children[0];
  for(const id of [1,2]) {center(id).value='90';center(id).oninput();}
  return {...f,center,direction};
}

test('mirror setup sends nothing and never reuses an absolute target as its offset',()=>{
  const {el,calls,center,direction}=mirrorFixture();
  assert.equal(el('ov-target').value,'0.00');assert.equal(el('ov-target-label').textContent,'Offset (°)');
  assert.equal(direction(1).value,'1');assert.equal(direction(2).value,'-1');
  assert.equal(el('ov-angle').hidden,true);assert.equal(el('ov-reference').disabled,true);
  center(1).onkeydown({key:'Enter',preventDefault(){}});
  direction(2).value='1';direction(2).onchange();
  assert.equal(calls.length,0);
  el('ov-mirror-toggle').onclick();
  assert.equal(el('ov-target').value,'176.00');assert.equal(el('ov-mirror-panel').hidden,true);
  el('ov-mirror-toggle').onclick();assert.equal(el('ov-target').value,'0.00');
  assert.equal(calls.length,0);
});

test('mirror sends positive and negative offsets through its own command and returns to centers',async()=>{
  const {el,calls,complete}=mirrorFixture();
  for(const offset of [1,-1]) {
    el('ov-target').value=String(offset);el('ov-target').oninput();
    el('ov-speed').value='60';el('ov-motion').onsubmit({preventDefault(){}});
    assert.deepEqual(JSON.parse(JSON.stringify(calls.at(-1))),{name:'group_mirror_move_v3',args:{
      ids:[1,2],offset_deg:offset,shortest:true,speed_deg_s:60,members:[
        {id:1,center_deg:90,direction:1,center_override:true,reference_token:null},{id:2,center_deg:90,direction:-1,center_override:true,reference_token:null}]}});
    await complete();
  }
  el('ov-mirror-zero').onclick();assert.equal(calls.at(-1).args.offset_deg,0);await complete();
  el('ov-stop').onclick();assert.equal(calls.at(-1).name,'group_stop');await complete();
});

test('mirror validates every center and offset while Stop remains usable',async()=>{
  const {el,state,calls,center,render}=mirrorFixture();
  el('ov-mirror-shortest').checked=false;el('ov-mirror-shortest').onchange();
  el('ov-target').value='100';el('ov-target').oninput();
  assert.equal(el('ov-mirror-move').disabled,true);
  el('ov-motion').onsubmit({preventDefault(){}});assert.equal(calls.length,0);
  assert.equal(el('ov-mirror-zero').disabled,false);assert.equal(el('ov-stop').disabled,false);
  center(2).value='';center(2).oninput();
  assert.equal(el('ov-mirror-zero').disabled,true);assert.equal(center(2).disabled,false);
  center(2).value='90';center(2).oninput();el('ov-target').value='1';el('ov-target').oninput();
  state.monitor_nodes[1].telemetry_fresh=false;render();
  assert.equal(el('ov-mirror-move').disabled,true);assert.equal(el('ov-stop').disabled,false);
  state.monitor_nodes[1].telemetry_fresh=true;state.calibration={state:'running'};render();
  assert.equal(el('ov-mirror-toggle').disabled,true);assert.equal(el('ov-mirror-panel').hidden,true);
});

test('mirror is unavailable on an older server and never falls back to an ordinary group move',()=>{
  const f=groupedFixture();f.pick(2,true);
  assert.equal(f.el('ov-mirror-toggle').disabled,true);f.el('ov-mirror-toggle').onclick();
  assert.equal(f.calls.length,0);assert.equal(f.el('ov-mirror-panel').hidden,true);
  const {el,state,calls,render}=mirrorFixture();
  state.group_mirror_control=true;render();
  el('ov-motion').onsubmit({preventDefault(){}});
  assert.equal(el('ov-mirror-move').disabled,true);assert.equal(calls.length,0);
});

test('mirror centers and offset convert units without motion and retain reference tokens',async()=>{
  const {el,state,calls,center,render,complete}=mirrorFixture();
  state.angle_references={1:{counts:300,angle_degrees:90,token:'one'},2:{counts:2048,angle_degrees:90,token:'two'}};
  render();el('ov-target').value='1';el('ov-target').oninput();el('ov-units').onclick();
  assert.equal(center(1).value,'300');assert.equal(center(2).value,'2048');
  assert.equal(el('ov-target').value,'11');assert.equal(calls.length,0);
  el('ov-motion').onsubmit({preventDefault(){}});
  assert.equal(calls.at(-1).args.offset_deg,11*360/4096);
  assert.deepEqual(Array.from(calls.at(-1).args.members,m=>m.reference_token),['one','two']);await complete();
});

test('mirror retains separately captured zeros after a servo moves and exposes signed actual and sent error',()=>{
  const {el,state,feedback,pick,render,calls}=groupedFixture();
  state.group_mirror_control=3;feedback.torque=1;
  state.angle_references={1:{counts:1024,angle_degrees:0,token:'zero-one'},2:{counts:2048,angle_degrees:0,token:'zero-two'}};
  Object.assign(feedback,{position:1081,goal_position:1082});
  Object.assign(state.monitor_nodes[1].overview,{position:2048,goal_position:2048});
  pick(2,true);el('ov-mirror-toggle').onclick();
  const cells=id=>el('ov-mirror-feedback').children[id-1].children.map(n=>n.textContent);
  assert.deepEqual(cells(1),['ID 1','0.00°','+5.10°','+5.10°','+5.01°','−0.088°']);
  assert.deepEqual(cells(2),['ID 2','0.00°','0.00°','0.00°','0.00°','0.000°']);
  const centers=()=>el('ov-mirror-members').children.map(n=>n.children[1].children[0].value);
  assert.deepEqual(centers(),['90.00','180.00']);
  el('ov-target').value='-5';el('ov-target').oninput();
  assert.equal(el('ov-mirror-move').disabled,false);
  assert.equal(cells(1)[1],'−5.00°');assert.equal(cells(2)[1],'−5.00°');
  Object.assign(feedback,{position:967,goal_position:967});
  Object.assign(state.monitor_nodes[1].overview,{position:2105,goal_position:2104});render();
  assert.equal(cells(1)[4],'−5.01°');assert.equal(cells(2)[4],'−5.01°');assert.equal(cells(2)[5],'−0.088°');
  feedback.output_position=feedback.goal_position+.001;render();
  assert.match(cells(1)[5],/^\+0\.0000[1-9]/);assert.notEqual(cells(1)[5],'+0.000°');
  el('ov-mirror-toggle').onclick();el('ov-mirror-toggle').onclick();
  assert.deepEqual(centers(),['90.00','180.00']);assert.equal(calls.length,0);
  state.monitor_nodes[1].telemetry_fresh=false;render();assert.equal(cells(2)[4],'—');assert.equal(cells(2)[5],'—');
});

test('fractional target stays separate from register and measured position in both modes',()=>{
  const {el,state,feedback,pick,render}=groupedFixture();
  state.group_mirror_control=3;
  state.angle_references={1:{counts:2063.5625,command_counts:2063,angle_degrees:43.25,token:'anchor'}};
  Object.assign(feedback,{torque:1, position:2076, output_position:2076.5625, goal_position:2077,
    request_residual_deg:1.2-14*360/4096});
  render();
  assert.equal(el('ov-requested-target').textContent,'44.45°');
  assert.equal(el('ov-goal-feedback').textContent,'44.48°');
  assert.equal(el('ov-angle-actual').textContent,'Actual 44.39°');
  pick(2,true);el('ov-mirror-toggle').onclick();
  const row=el('ov-mirror-feedback').children[0].children;
  assert.deepEqual(row.slice(2,5).map(cell=>cell.textContent),['+1.20°','+1.23°','+1.14°']);
});

test('mirror Shortest defaults on and displays modular signed angles without moving on toggle',()=>{
  const {el,state,feedback,calls,render}=mirrorFixture();
  assert.equal(el('ov-mirror-shortest').checked,true);
  state.angle_references={1:{counts:0,angle_degrees:0,token:'zero-one'},2:{counts:0,angle_degrees:0,token:'zero-two'}};
  Object.assign(feedback,{position:4039,goal_position:0});
  Object.assign(state.monitor_nodes[1].overview,{position:57,goal_position:0});render();
  const cells=id=>el('ov-mirror-feedback').children[id-1].children;
  assert.equal(cells(1)[4].textContent,'−5.01°');assert.equal(cells(2)[4].textContent,'−5.01°');
  el('ov-target').value='360';el('ov-target').oninput();assert.equal(cells(1)[1].textContent,'0.00°');
  assert.equal(el('ov-mirror-move').disabled,false);assert.equal(calls.length,0);
  el('ov-mirror-shortest').checked=false;el('ov-mirror-shortest').onchange();
  assert.equal(cells(1)[4].textContent,'−5.01°');assert.equal(cells(2)[4].textContent,'−5.01°');
  assert.equal(calls.length,0);
});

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

test('Actual angle uses the measured output while the native goal keeps its own role',()=>{
  const {el,state,feedback,render}=consoleFixture();
  feedback.position=1884;feedback.output_position=2110;feedback.goal_position=2110;
  state.angle_references={1:{counts:2110,angle_degrees:90,token:'output'}};
  render();
  assert.equal(el('ov-angle-actual').textContent,'Actual 90.00°');
  assert.equal(el('ov-goal-feedback').textContent,'90.00°');
});

test('zero button addresses checked servos only and changes drafts without issuing a move',async()=>{
  const f=groupedFixture(),{el,state,calls,render,complete}=f;
  el('ov-device-options').children[1].children[0].checked=true;
  el('ov-device-options').children[1].children[0].onchange();
  assert.equal(el('ov-reference').disabled,false);
  el('ov-reference').onclick();
  assert.equal(calls.length,1);
  assert.deepEqual(JSON.parse(JSON.stringify(calls[0])),{name:'set_reference',args:{ids:[1,2],degrees:90}});
  state.angle_references={1:{counts:300,angle_degrees:90,token:'one'},2:{counts:2048,angle_degrees:90,token:'two'}};
  Object.assign(state.monitor_nodes[1].control,{position_min_deg:-169.7,position_max_deg:90.9});
  await complete();
  assert.equal(el('ov-target').value,'90.00');
  assert.equal(calls.length,1);
  state.monitor_nodes.forEach(n=>n.overview.torque=1);render();
  el('ov-target').value='90';el('ov-motion').onsubmit({preventDefault(){}});
  assert.equal(calls.at(-1).args.relative_to_zero,true);
  await complete();
  state.monitor_nodes[1].telemetry_fresh=false;render();
  assert.equal(el('ov-reference').disabled,true);
});

test('single control shows and commands its working zero while raw feedback stays intact',async()=>{
  const {el,state,feedback,calls,render,complete}=consoleFixture();
  state.angle_references={1:{counts:300,token:'zero'}};render();
  assert.equal(el('ov-target').value,'0.00');
  assert.equal(el('ov-angle-actual').textContent,'Actual 0.00°');
  assert.equal(el('ov-goal-feedback').textContent,'0.00°');
  assert.equal(feedback.position,300);
  feedback.torque=1;render();
  el('ov-target').value='45';el('ov-motion').onsubmit({preventDefault(){}});
  assert.equal(calls.at(-1).args.position,512);
  assert.equal(calls.at(-1).args.relative_to_zero,true);
  await complete();
});

test('unit switch preserves the draft and sends no command; counts map back once',async()=>{
  const {el,state,device,feedback,calls,render,complete}=consoleFixture();
  feedback.torque=1;device.source_firmware={version:'0.5.27'};render();
  el('ov-target').value='90';el('ov-speed').value='90';el('ov-speed').oninput();
  el('ov-units').onclick();
  assert.equal(calls.length,0);
  assert.equal(el('ov-target').value,'1024');
  assert.equal(el('ov-speed').value,'1024');
  assert.equal(el('ov-target').max,4095);
  assert.equal(el('ov-speed-label').textContent,'Speed (counts/s)');
  assert.equal(el('ov-angle-actual').textContent,'Actual 300 counts');
  assert.equal(el('ov-goal-feedback').textContent,'300 counts');
  el('ov-motion').onsubmit({preventDefault(){}});
  assert.equal(calls.at(-1).args.position,1024);
  assert.equal(calls.at(-1).args.speed,1024);
  await complete();
  el('ov-units').onclick();
  assert.equal(el('ov-target').value,'90.00');assert.equal(el('ov-speed').value,'90.00');
  assert.equal(calls.length,1);
});

test('counts use each member speed conversion and keep zero offsets in the common command',async()=>{
  const {el,state,pick,calls,complete,render}=groupedFixture();
  pick(2,true);state.monitor_nodes.forEach(n=>n.overview.torque=1);
  state.angle_references={1:{counts:300,token:'one'},2:{counts:2048,token:'two'}};
  Object.assign(state.monitor_nodes[1].control,{position_min_deg:-169.7,position_max_deg:90.9});render();
  el('ov-target').value='45';el('ov-speed').value='90';el('ov-units').onclick();
  assert.equal(calls.length,0);assert.equal(el('ov-target').value,'512');
  el('ov-motion').onsubmit({preventDefault(){}});
  assert.equal(calls.at(-1).args.degrees,45);assert.equal(calls.at(-1).args.speed_deg_s,90);
  assert.equal(calls.at(-1).args.relative_to_zero,true);await complete();
});

test('assigned reference sets current and sent angles, converts the input, and Enter never moves',async()=>{
  const {el,state,feedback,calls,render,complete}=groupedFixture();
  state.angle_references={1:{counts:300,angle_degrees:90,token:'ref'}};render();
  assert.equal(el('ov-angle-actual').textContent,'Actual 90.00°');
  assert.equal(el('ov-goal-feedback').textContent,'90.00°');
  assert.equal(el('ov-target').value,'90.00');
  el('ov-units').onclick();
  assert.equal(el('ov-reference-value').value,'1024');
  assert.equal(el('ov-target').value,'1024');
  el('ov-reference-value').value='512';
  el('ov-reference-value').onkeydown({key:'Enter',preventDefault(){}});
  assert.deepEqual(JSON.parse(JSON.stringify(calls)),[{name:'set_reference',args:{ids:[1],degrees:45}}]);
  state.angle_references[1]={counts:300,angle_degrees:45,token:'ref2'};
  await complete();
  assert.equal(el('ov-target').value,'512');
  feedback.position=310;render();assert.equal(el('ov-angle-actual').textContent,'Actual 522 counts');
  for(let i=0;i<3;i++){
    el('ov-units').onclick();
    for(const id of ['ov-target','ov-speed','ov-reference-value']) assert.match(el(id).value,/^\d+\.\d{2}$/);
    el('ov-units').onclick();
    for(const id of ['ov-target','ov-speed','ov-reference-value']) assert.match(el(id).value,/^\d+$/);
  }
  assert.equal(calls.length,1);
});

test('counts display as integers in drafts, feedback and acceleration without sending commands',()=>{
  const {el,state,device,calls,render}=consoleFixture();
  device.kinematics=true;
  state.details={kinematics:{output:{speed_deg_s:-0.001}}};
  el('ov-setting').value='41';render();
  el('ov-target').value='91.23';el('ov-speed').value='90.15';
  el('ov-units').onclick();
  for (const id of ['ov-target','ov-speed','ov-setting-value']) assert.match(String(el(id).value),/^\d+$/);
  assert.equal(el('ov-speed-feedback').textContent,'0 counts/s');
  assert.equal(el('ov-angle-value').textContent,'1038');
  assert.equal(calls.length,0);
});

test('counts toggle preserves unsupported speed registers and fractional PWM values',async()=>{
  const {el,feedback,calls,render,complete}=consoleFixture();
  feedback.mode=1;feedback.speed_divisor=1;feedback.torque=1;render();
  el('ov-target').value='-90';el('ov-units').onclick();
  assert.equal(el('ov-target').value,'-90');
  assert.equal(el('ov-target').max,3250);
  el('ov-motion').onsubmit({preventDefault(){}});
  assert.equal(calls.at(-1).args.value,-90);await complete();
  feedback.mode=2;render();el('ov-target').value='12.3';
  el('ov-units').onclick();el('ov-units').onclick();
  assert.equal(el('ov-target').value,'12.3');
});

test('latched native stop remains visible after the live alarm clears',()=>{
  const {el,feedback,render,calls}=consoleFixture();
  feedback.alarm=0;feedback.torque=0;feedback.stop_reason='current limit';render();
  assert.equal(el('ov-status').textContent,'Stopped: current limit');
  assert.equal(calls.length,0);
  feedback.stop_reason='';render();assert.equal(el('ov-status').hidden,true);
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
  assert.equal(speed.value,'6.00');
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
