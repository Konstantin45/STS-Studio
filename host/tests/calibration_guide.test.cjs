const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const script = readFileSync(path.join(__dirname, '../static/calibration-guide.js'), 'utf8');

function fixture() {
  const nodes = new Map(), calls = [];
  const element = () => ({
    value:'', dataset:{}, children:[], events:{}, parentElement:{},
    setAttribute(key, value) { this[key] = value; },
    addEventListener(key, fn) { this.events[key] = fn; },
    showModal() { this.open = true; },
    close() { this.open = false; this.events.close?.(); },
    reset() {}, reportValidity() { return true; }, closest() { return this.parentElement; },
    replaceChildren(...children) { this.children = children; }, append(...children) { this.children.push(...children); }
  });
  function el(id) {
    if (!nodes.has(id)) nodes.set(id, element());
    return nodes.get(id);
  }
  const device = {id:1,uid:'physical-unit'};
  const state = {view:'calibration', source:'live',port:'bench',selected:1,devices:[device]};
  let complete;
  const document = {getElementById:el, createElement:element, addEventListener:(_,fn) => fn()};
  const api = (name,args) => {
    calls.push({name,args:{...args}});
    return new Promise(resolve => {complete = resolve;});
  };
  const guide = vm.runInNewContext(script + '\nCalibrationGuide',
    {state,document,api,notice(){},refresh(){},crypto:{randomUUID:()=>'request-1'}});
  const render = (cal={},active=false) => guide.render(state,device,cal,active,true);
  const submit = () => el('guided-form').onsubmit({preventDefault(){}});
  render();
  return {state,device,el,calls,submit,render,guide,complete:()=>complete()};
}

test('step circles inspect local evidence without motion and keep the selected stage until Follow', () => {
  const {el,render,guide,calls}=fixture();
  const steps=[
    {id:'preflight',short:'Preflight',label:'Verify device',state:'completed',fraction:1,criterion:'UID matches.',detail:'UID verified.'},
    {id:'range',short:'PWM range',label:'Measure PWM',state:'running',fraction:.25,criterion:'Signed movement.'},
    {id:'drive',short:'Motor',label:'Motor model',state:'pending',fraction:0}];
  const cal={guided:true,run_id:'bench-test',current_stage:'range',stage_progress:.25,progress:.2,steps};
  render(cal,true);
  assert.match(el('wizard-stage-title').textContent,/Step 2 of 3 · Measure PWM · 25%/);
  assert.match(el('wizard-total').textContent,/Overall 20%/);
  const circle=el('wizard-rail').children[0].children[0];
  circle.onclick();
  assert.match(el('wizard-criterion').textContent,/UID matches/);
  assert.match(el('wizard-actual').textContent,/UID verified/);
  assert.equal(calls.length,0);
  steps[1].state='completed'; steps[2].state='running';
  render({...cal,current_stage:'drive',stage_progress:.2,progress:.4},true);
  assert.equal(el('wizard-rail').children[0].children[0],circle);
  assert.equal(guide.inspectedStage(),'preflight');
  assert.equal(guide.stagePlots([{title:'Motor motion'}],true).length,0);
  el('wizard-follow').onclick();
  assert.equal(guide.inspectedStage(),'drive');
  assert.equal(guide.stagePlots([{title:'Motor motion'}],true).length,1);
  assert.equal(calls.length,0);
});

test('reviewing a historical step and choosing Run again only opens preparation', () => {
  const {el,guide,calls}=fixture();
  const a={guided:true,archive:{run_id:'historic',uid:'physical-unit',outcome:'completed'},
    steps:[{id:'controller',label:'Controller',state:'retained',criterion:'Matched returns.',
      facts:[['Below · 1','2.885 → 3.579 counts MAE']],detail:'Tracking increased.'}]};
  guide.renderResult(a,{},'physical-unit');
  assert.equal(el('wizard-rail').children[0].children[0].dataset.tone,'amber');
  assert.match(el('wizard-facts').children[1].textContent,/2.885 → 3.579/);
  el('wizard-rerun').onclick();
  assert.equal(el('guided-dialog').open,true);
  assert.equal(calls.length,0);
});

test('preload requires compatible firmware and a supported constant-torque fixture', async () => {
  const {device,el,submit,calls,complete,render}=fixture();
  Object.assign(device,{output_correction:true,as5600_diagnostics:true}); render();
  el('guided-open').onclick(); assert.equal(el('guided-loaded-option').disabled,true);
  el('guided-cancel').onclick();
  device.loaded_output_sweep=true;render();el('guided-open').onclick();
  el('guided-scope').value='loaded_output';el('guided-scope').onchange();
  assert.equal(el('guided-load-fields').hidden,false);
  el('guided-load-mass').value='200';el('guided-load-radius').value='15';
  await submit();assert.equal(calls.length,0);
  el('guided-load-supported').checked=true;
  const started=submit();
  assert.equal(calls[0].args.loaded_output,true); assert.equal(calls[0].args.pulley_radius_mm,15);
  complete();await started;
  const pending={uid:device.uid,run_id:'run-1',phase:'positive',token:'load-1',message:'Apply positive torque.'};
  render({guided:true,run_id:'run-1',waiting_operator:pending,steps:[{id:'output_map',label:'Output',state:'running'}]},true);
  assert.equal(el('wizard-operator').hidden,false);
  const confirmed=el('wizard-confirm').onclick(); await el('wizard-confirm').onclick();
  assert.equal(calls.length,2); assert.equal(calls[1].name,'calibrate_load_confirm');
  assert.equal(calls[1].args.token,'load-1'); complete();await confirmed;
});

test('opening or cancelling preparation sends nothing; only Ready starts the bound run once', async () => {
  const {el,calls,submit,complete} = fixture();
  el('guided-open').onclick();
  assert.equal(el('guided-dialog').open,true);
  assert.equal(calls.length,0);
  el('guided-cancel').onclick();
  await submit();
  assert.equal(calls.length,0);
  el('guided-open').onclick();
  el('guided-limit').value='12';
  const started=submit();
  await submit();
  assert.deepEqual(calls,[{name:'calibrate',args:{
    id:1,uid:'physical-unit',guided:true,ready:true,request_id:'request-1',max_minutes:12
  }}]);
  complete();
  await started;
  assert.equal(el('guided-dialog').open,false);
});

test('a replacement servo with the same address invalidates the confirmation', async () => {
  const {el,device,submit,calls,render} = fixture();
  el('guided-open').onclick();
  device.uid='different-unit';
  await submit();
  render();
  assert.equal(el('guided-dialog').open,false);
  assert.equal(calls.length,0);
});

test('an optional encoder gap is validated before movement', async () => {
  const {el,submit,calls,complete} = fixture();
  el('guided-open').onclick();
  el('guided-gap').value = '0';
  await submit();
  assert.equal(calls.length, 0);
  assert.match(el('guided-error').textContent, /above 0/);
  el('guided-gap').value = '0.09';
  const started = submit();
  assert.equal(calls[0].args.return_gap_target_deg, 0.09);
  complete();
  await started;
});

test('resume reuses the selected recording only for its physical servo', async () => {
  const {guide, device, el, submit, complete, calls} = fixture();
  device.as5600_diagnostics = true;
  const run = 'a'.repeat(32);
  for (const uid of ['different-unit', device.uid]) {
    guide.renderResult({guided:true, archive:{uid,run_id:run}, resume_drive_run:run}, {}, device.uid);
    el('guided-open').onclick();
    assert.equal(el('guided-resume-drive').checked, uid === device.uid);
    assert.equal(el('guided-keep-filter').disabled, uid === device.uid);
    if (uid===device.uid) assert.equal(el('guided-keep-filter').checked,true);
    el('guided-keep-filter').checked = true;
    const started = submit();
    const args = calls.at(-1).args;
    assert.equal(args.resume_drive_run, uid === device.uid ? run : undefined);
    assert.equal(args.keep_sensor_settings, true);
    complete();
    await started;
  }
});

test('full-turn correction requires a capable servo and a fresh checkbox selection', async () => {
  const {device,el,calls,submit,complete} = fixture();
  el('guided-open').onclick();
  assert.equal(el('guided-full-turn').disabled,true);
  el('guided-cancel').onclick();
  device.output_correction=true;
  el('guided-open').onclick();
  assert.equal(el('guided-full-turn').checked,false);
  el('guided-full-turn').checked=true;
  const started=submit();
  assert.equal(calls[0].args.full_turn_output,true);
  complete();
  await started;
  el('guided-open').onclick();
  assert.equal(el('guided-full-turn').checked,false);
});

test('output-only mode requests the full-turn comparison and resets on reopening', async () => {
  const {device,el,calls,submit,complete}=fixture();
  Object.assign(device,{output_correction:true,as5600_diagnostics:true});
  el('guided-open').onclick();
  assert.equal(el('guided-scope-label').hidden,false);
  el('guided-scope').value='output_only';
  el('guided-scope').onchange();
  assert.match(el('guided-scope-info').textContent,/AS5600/);
  const launched=submit();
  assert.equal(calls[0].args.output_only,true);
  assert.equal(calls[0].args.full_turn_output,true);
  complete();
  await launched;
  el('guided-open').onclick();
  assert.equal(el('guided-scope').value,'sequence');
  assert.equal(el('guided-full-turn').checked,false);
});

test('results distinguish a proposed set of gains from verified settings on the servo', () => {
  const {guide,el}=fixture();
  const controller_tuning={state:'retained',reason:'Held-out motion did not improve.',
    baseline_gains:{position_gain:6,velocity_kp:24,velocity_ki:5},
    candidate_gains:{position_gain:5,velocity_kp:25,velocity_ki:6}};
  guide.renderResult({guided:true,controller_tuning,archive:{outcome:'completed'}},{},null);
  assert.match(el('guided-result-models').textContent,/retained.*6 \/ 24 \/ 5.*5 \/ 25 \/ 6/);
  assert.match(el('guided-result-models').textContent,/Held-out motion/);
});

test('output reports distinguish sector agreement from a rejected local return', () => {
  const {guide,el}=fixture();
  const scores={
    ascending:{active_deg:.1,candidate_deg:.03,active_peak_deg:.4,candidate_peak_deg:.14,
      improved_sectors:104,total_sectors:128},
    descending:{active_deg:.11,candidate_deg:.04,active_peak_deg:.32,candidate_peak_deg:.5,
      improved_sectors:98,total_sectors:128}};
  const output_correction={state:'retained',scores,travel_improves_both:true,
    local_returns:{state:'rejected',reason:'At 90°, RMS drive increased.',
      peak_settled_error_counts:{active:1,candidate:2}}};
  guide.renderResult({guided:true,output_correction,archive:{outcome:'completed'}},{},null);
  let lines=el('guided-result-models').textContent;
  assert.match(lines,/Full-turn agreement.*motor encoder/);
  assert.match(lines,/ascending · RMS.*peak.*104\/128 sectors improved/);
  assert.match(lines,/descending · RMS.*peak.*98\/128 sectors improved/);
  assert.match(lines,/Local returns · rejected.*1.00 → 2.00 counts.*90°/);
  guide.renderResult({guided:true,output_correction:{state:'retained',
    scores:{ascending:{active_deg:.2,candidate_deg:.1},descending:{active_deg:.21,candidate_deg:.12}}},
    archive:{outcome:'completed'}},{},null);
  lines=el('guided-result-models').textContent;
  assert.match(lines,/descending · RMS 0.2100° → 0.1200°/);
  assert.doesNotMatch(lines,/peak|sectors improved|Local returns|NaN|undefined/);
});

test('run shows estimated time and stop; partial results keep the recorded failure and map readback', () => {
  const {el,guide,render} = fixture();
  render({guided:true,elapsed_s:61,remaining_s:125,steps:[{label:'Motor response',state:'running'}]},true);
  assert.equal(el('guided-phase').textContent,'Motor response');
  assert.equal(el('guided-time').textContent,'1:01 elapsed · ~2:05 left');
  assert.equal(el('stop-run').hidden,false);
  const rejected = {guided:true,uid:'physical-unit',run_id:'run-2',state:'completed',
    message:'Active map retained after validation', steps:[{label:'Motor response', state:'rejected'}],
    metrics:{device_readback:{generation:8,map_percent:75,torque:0}}};
  guide.renderResult({archive:{run_id:'run-2',outcome:'completed'}},rejected,'physical-unit');
  assert.match(el('guided-outcome').textContent,/rejected/);
  assert.match(el('guided-profile').textContent,/75%/);
  assert.match(el('guided-decision').textContent,/retained/);
  guide.renderResult({archive:{run_id:'other',outcome:'completed'}},rejected,'physical-unit');
  assert.equal(el('guided-result').hidden,true);
});

test('interrupted runs distinguish a held servo and missing release readback', () => {
  const {el,guide} = fixture();
  const result = {guided:true, archive:{run_id:'stopped',outcome:'failed'},
    steps:[], summary:{decision:'Preflight failed'}, profile_decision:'Original profile verified',
    device_readback:{torque:1, alarm:4}};
  guide.renderResult(result,{},'physical-unit');
  assert.equal(el('guided-decision').textContent,'Preflight failed · Original profile verified');
  assert.match(el('guided-profile').textContent,/torque still enabled · alarm 0x04/);
  delete result.device_readback;
  guide.renderResult(result,{},'physical-unit');
  assert.equal(el('guided-profile').textContent,'torque unverified');
});

test('each encoder keeps its own evidence and action when register comparison is unavailable', () => {
  const {el,guide,render} = fixture();
  const encoder_health = {sensors:{
    output:{state:'ok', stationary_span_counts:1, errors_delta:0, reason:'Observed both directions.'},
    motor:{state:'inconclusive', reason:'Too few samples.', action:'Repeat the check.'}
  }, moves:[{output_counts:-4,motor_counts:null},{output_counts:4,motor_counts:null}]};
  const as5600 = {state:'skipped', reason:'Register reads unavailable on this firmware.'};
  const cal = {guided:true,encoder_health,as5600};
  render(cal,true);
  guide.renderResult({...cal,archive:{run_id:'run',outcome:'completed'}},{},'physical-unit');
  for (const id of ['guided-live-encoders', 'guided-result-encoders']) {
    const [output, motor, check] = el(id).children;
    assert.match(output.children[0].textContent,/AS5600.*Output.*OK/);
    assert.match(output.children[1].textContent,/span 1 count.*-4 \/ \+4 counts.*0 read errors/);
    assert.match(motor.children[0].textContent,/MT6701.*Motor.*Inconclusive/);
    assert.match(motor.children.at(-1).textContent,/Repeat/);
    assert.equal(check.children.length,2);
    assert.match(check.children[0].textContent,/Skipped/);
  }
  guide.renderResult({guided:true,archive:{run_id:'old',outcome:'completed'}},{},'physical-unit');
  assert.equal(el('guided-result-encoders').hidden,true);
});

test('live register traces use their individual timestamps and signed change across zero', () => {
  const {guide} = fixture();
  const chart = guide.registerPlot({points:[[4294967292,4095,4294967294,51], [3,0,5,50]]}, 1000);
  const [raw,angle] = JSON.parse(JSON.stringify(chart.series));
  assert.deepEqual(raw,{name:'RAW ANGLE',x:[0,.007],y:[0,1]});
  assert.deepEqual(angle,{name:'ANGLE',x:[.002,.009],y:[0,-1]});
  assert.equal(guide.registerPlot({},1000),null);
});

test('register report shows measured magnet flags, verified configuration and paired evidence', () => {
  const {guide,el} = fixture();
  const diag = {state:'retained', reason:'Reversal response worsened.', status:0x30, agc:0, magnitude:0,
    baseline_conf:0, trial_conf:4, active_conf:0, runs:[
      {kind:'rest',repeat:1,mode:'baseline',raw_rms_counts:.5,angle_rms_counts:0,usable:true},
      {kind:'rest',repeat:1,mode:'trial',raw_rms_counts:.2,angle_rms_counts:.1,usable:true},
      {kind:'reverse',repeat:1,direction:-1,mode:'trial',response_ms:5.1,angle_response_ms:10,usable:false}
    ]};
  guide.renderResult({guided:true,archive:{run_id:'run',outcome:'completed'},as5600:diag},{},'unit');
  const [detail] = el('guided-result-encoders').children;
  assert.match(detail.children[2].textContent,/field too weak.*AGC 0.*magnitude 0/);
  assert.match(detail.children[3].textContent,/Original 0x0000.*Trial 0x0004.*Readback 0x0000/);
  const [, , rest,reverse] = detail.children[4].children;
  assert.equal(rest.children[1].textContent,'0.50 / 0.00');
  assert.equal(rest.children[2].textContent,'0.20 / 0.10');
  assert.equal(reverse.children[1].textContent,'—');
  assert.equal(reverse.children[2].textContent,'5.1 / 10.0 · partial');
});
