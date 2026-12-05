const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');
const {execFileSync} = require('node:child_process');

const script = readFileSync(path.join(__dirname, '../static/calibration-guide.js'), 'utf8');
const settingsScript = readFileSync(path.join(__dirname, '../static/workspace.js'), 'utf8').split('const StudioLayout =')[0];
const page = readFileSync(path.join(__dirname, '../static/index.html'), 'utf8');
const ids = new Set(Array.from(page.matchAll(/\bid="([^"]+)"/g), match => match[1]));
const verifiedChecks=(...keys)=>Object.fromEntries(keys.map(k=>[k,['verified','Read back in this run.']]));
const preflightChecks=verifiedChecks('identity','range','guard');
const encoderChecks=verifiedChecks('motor','output','moves');

test('holding task displays its recorded duration without hardcoding the legacy window',()=>{
  for(const duration of [4,8]){
    const {device,render,selectStage,el}=fixture();
    render({uid:device.uid,guided:true,run_id:'holding-'+duration,state:'completed',
      steps:[{id:'rotor',state:'completed',tasks:{holding:['verified',`Observed duration: ${duration} s.`]}}]});
    selectStage('Rotor map');
    const text=el('wizard-tasks').children.map(row=>row.textContent || row.children.map(c=>c.textContent).join(' ')).join('|');
    assert.match(text,/Observe extended holding/);
    assert.match(text,new RegExp(`Observed duration: ${duration} s`));
    assert.doesNotMatch(text,/Observe holding for four seconds/);
  }
});

test('accepted physical precision matrices are green while offline holdout remains explicitly inconclusive',()=>{
  for (const [key,label] of [['observer','Observer'],['trajectory_feedforward','Feedforward']]) {
    const record=JSON.parse(execFileSync('python',['-c',
      'import json,sys; from test_precision_trial_evidence import snapshot; from wizard_evidence import attach; r,_=snapshot(sys.argv[1]); r["steps"]=attach(r["steps"],r["metrics"]); print(json.dumps(r))',key],
      {cwd:path.join(__dirname,'../..'),env:{...process.env,PYTHONPATH:path.join(__dirname,'..')},encoding:'utf8'}));
    for (const proof of [true,false]) {
      const raw=structuredClone(record);
      if (!proof) delete raw.steps[0].physical_trial_qualification;
      const {device,render,stageButton,selectStage,el}=fixture();
      device.uid=raw.uid;device[key]=true;
      render(raw);selectStage(label);
      if (proof) assert.equal(stageButton(label).dataset.tone,'green');
      else assert.notEqual(stageButton(label).dataset.tone,'green');
      if (proof) assert.equal(stageButton(label).children[2].textContent,'Complete');
      else assert.notEqual(stageButton(label).children[2].textContent,'Complete');
      const tasks=el('wizard-tasks').children.map(row=>row.textContent || row.children.map(c=>c.textContent).join(' ')).join('|');
      assert.match(tasks,/Inconclusive/);
      assert.match(tasks,/Check independent data/);
    }
  }
});

test('actual be404 standing Gains are complete in a fresh MCP-started live chain, and optional Rotor retry is skipped',()=>{
  const data=JSON.parse(readFileSync(path.join(__dirname,'../testdata/controller_standing_be404.json'),'utf8'));
  const record=JSON.parse(execFileSync('python',['-c',
    'import sys,json; from controller_standing import project; from wizard_evidence import attach; d=json.load(sys.stdin); r=d["snapshot"]; m=r["metrics"]; m["controller_standing"]=project(d["standing"],m,d["center"]); r["steps"]=attach(r["steps"],m); print(json.dumps(r))'],
    {cwd:path.join(__dirname,'../..'),env:{...process.env,PYTHONPATH:path.join(__dirname,'..')},input:JSON.stringify(data),encoding:'utf8'}));
  const {device,render,stageButton,selectStage,el}=fixture();
  device.uid=record.uid;
  render(record); // No UI request or historical tracker seeded this calibration.
  assert.equal(stageButton('Gains').children[2].textContent,'Complete');
  assert.equal(stageButton('Gains').dataset.tone,'green');
  selectStage('Gains');
  const taskRows=el('wizard-tasks').children;
  const taskText=taskRows.map(row=>row.textContent || row.children.map(c=>c.textContent).join(' ')).join('|');
  assert.doesNotMatch(taskText,/Waiting|Not run|Retained/);
  assert.match(taskText,/Select gains/);
  selectStage('Rotor map');
  const rotorText=el('wizard-tasks').children.map(row=>row.textContent || row.children.map(c=>c.textContent).join(' ')).join('|');
  assert.match(rotorText,/Skipped/);
  assert.doesNotMatch(rotorText,/Waiting/);
});

test('Backlash explains calibrated opposing loads and does not offer a bare-shaft run',()=>{
  const {device,render,selectStage,el}=fixture();
  device.backlash=true;device.loaded_output_sweep=true;
  render();selectStage('Backlash');
  assert.equal(el('wizard-rerun').disabled,true);
  const description=el('wizard-explanation').textContent;
  assert.match(description,/calibrated opposing loads/);
  assert.doesNotMatch(description,/Start with the shaft free|Requires clamped/);
});

test('manual Backlash keeps Run visible and opens the required load setup without starting hardware',async()=>{
  const {device,render,selectStage,el,calls,runTest}=fixture();
  Object.assign(device,{backlash:true,loaded_output_sweep:true,as5600_diagnostics:true,output_correction:true});
  render({run_id:'bare-map',uid:device.uid,guided:true,state:'completed',current_stage:'output_map',
    steps:[{id:'output_map',state:'completed',tasks:verifiedChecks('travel','returns','decision')}]});
  selectStage('Backlash');
  assert.equal(el('wizard-rerun').hidden,false);
  assert.equal(el('wizard-rerun').disabled,true);
  assert.equal(el('wizard-run-reason').hidden,false);
  assert.match(el('wizard-run-reason').textContent,/constant-torque pulley.*recordings at two masses/);
  assert.equal(el('wizard-setup').hidden,false);
  el('wizard-setup').onclick();
  assert.equal(el('cal-setup-view').open,true);
  assert.equal(el('guided-options').hidden,false);
  assert.equal(el('guided-load-label').hidden,false);
  assert.equal(el('guided-load-note').hidden,false);
  await runTest();assert.equal(calls.length,0);
  el('guided-use-load').checked=true;el('guided-use-load').onchange();
  assert.equal(el('guided-load-fields').hidden,false);
  assert.equal(el('wizard-rerun').disabled,true);
  assert.match(el('wizard-run-reason').textContent,/mass.*radius/);
  el('guided-load-mass').value='100';el('guided-load-radius').value='20';el('guided-load-radius').oninput();
  assert.equal(el('wizard-rerun').disabled,false);
  assert.equal(calls.length,0); // The backend still validates the actual loaded recordings on explicit Run.
  selectStage('Fixed output');
  assert.equal(el('wizard-rerun').hidden,false);
});

test('actual 41ad rotor checkpoint stays Complete after later output-map failure and readback changes',()=>{
  const snapshot=JSON.parse(readFileSync(path.join(__dirname,'../testdata/rotor_41ad_checkpoint.json'),'utf8'));
  // Exercise the real backend projection and then the UI's required-check gate.
  const project=record=>JSON.parse(execFileSync('python',['-c',
    'import sys,json; from wizard_evidence import attach; r=json.load(sys.stdin); r["steps"]=attach(r["steps"],r["metrics"],archived=True); print(json.dumps(r))'],
    {cwd:path.join(__dirname,'../..'),env:{...process.env,PYTHONPATH:path.join(__dirname,'..')},input:JSON.stringify(record),encoding:'utf8'}));
  for (const generation of [14,15,null]) {
    const record=structuredClone(snapshot);
    record.metrics.device_readback=generation===null?{}:{...record.metrics.device_readback,generation};
    const {device,render,stageButton,selectStage,el}=fixture();
    device.uid=record.uid;
    render(project(record),false);
    assert.equal(stageButton('Rotor map').children[2].textContent,'Complete');
    assert.equal(stageButton('Output map').children[2].textContent,'Rejected');
    assert.equal(stageButton('Returns').children[2].textContent,'Not run');
    selectStage('Rotor map');
    assert.match(el('wizard-tasks').children.map(row=>row.textContent || row.children.map(c=>c.textContent).join(' ')).join('|'),/Read saved rotor map/);
  }
});


function stoppedChain(render,stage) {
  const order=['preflight','encoders','output_filter','range','drive','rotor','controller','output_map','returns','verify'];
  const checks={preflight:['identity','range','guard'],encoders:['motor','output','moves'],output_filter:['baseline','decision'],
    range:['positive','negative','interval'],drive:['record','fit','holdout'],rotor:['coverage','compare','stored'],
    controller:['candidate','compare','stored'],output_map:['travel','returns','decision'],returns:['1','2','3'],verify:['profile','torque','lock','alarm']};
  const index=order.indexOf(stage),root='a'.repeat(32);
  render({guided:true,uid:'physical-unit',run_id:root,stage:'sequence',state:'failed',current_stage:stage,sequence:order,
    steps:order.map((id,i)=>({id,state:i<index?'verified':i===index?'failed':'not_run',
      tasks:i<index?verifiedChecks(...checks[id]):{},facts:i<index?[[id,'Measured in this chain']]:[]}))},false);
  return root;
}

test('fresh and reset views require Preflight and Continue resumes the failed range without skipping it',async()=>{
  const {el,render,guide,selectStage,stageButton,start,runTest,calls,complete}=fixture();
  for (const reset of [false,true]) {
    if (reset) await el('wizard-reset').onclick();
    selectStage('Rotor map');assert.equal(el('wizard-rerun').disabled,true);
    await runTest();assert.equal(calls.filter(c=>c.name==='calibrate').length,reset?1:0);
    const pending=start();
    assert.equal(calls.at(-1).args.start_stage,undefined);
    assert.equal(calls.at(-1).args.test_stage,undefined);
    assert.equal(calls.at(-1).args.chain_id,undefined);
    complete();await pending;
  }
  const root=stoppedChain(render,'range');
  assert.equal(el('guided-open').textContent,'Continue calibration');
  selectStage('Rotor map');await runTest();assert.equal(calls.filter(c=>c.name==='calibrate').length,2);
  assert.equal(el('wizard-rerun').disabled,true);
  const pending=start();
  assert.equal(calls.at(-1).args.start_stage,'range');
  assert.equal(calls.at(-1).args.chain_id,root);
  const count=calls.length;await start();assert.equal(calls.length,count);
  complete();await pending;
  assert.equal(stageButton('PWM range').children[2].textContent,'Rejected');
  assert.equal(stageButton('Rotor map').children[2].textContent,'Not run');
  assert.equal(guide.stagePlots([],true).length,0);
});

test('local Preflight then individual tests form one chain and keep the selected result through finalization',async()=>{
  const {el,device,render,guide,selectStage,stageButton,runTest,start,calls,complete}=fixture();
  device.as5600_diagnostics=true;render();
  const root='d'.repeat(32),uid='physical-unit';
  const order=['preflight','encoders','output_filter','range','drive','rotor','controller','returns','verify'];
  const checks={preflight:['identity','range','guard'],encoders:['motor','output','moves'],
    output_filter:['baseline','decision'],range:['positive','negative','interval'],drive:['record','fit','holdout']};
  const names={preflight:'Preflight',encoders:'Encoders',output_filter:'Hysteresis',range:'PWM range',drive:'Motor model'};
  await el('wizard-reset').onclick();
  const done=[];
  for (const [id,name] of Object.entries(names)) {
    selectStage(name);assert.equal(el('wizard-rerun').disabled,false,name);
    const pending=runTest();assert.equal(calls.at(-1).args.test_stage,id);
    assert.equal(calls.at(-1).args.chain_id,id==='preflight'?undefined:root);
    complete();await pending;
    const base={uid,guided:true,chain_id:root,run_id:id==='preflight'?root:'local-'+id,stage:id,
      test_stage:id,local_stage:id,sequence:order,history_context:{build:'043',sensor_conf:4}};
    for (const internal_check of ['preflight',null,'verify']) {
      render({...base,state:'running',current_stage:id,internal_check,
        steps:[{id,state:'running'}]},true);
      assert.equal(guide.inspectedStage(),id);
      assert.equal(stageButton(name)['aria-current'],'step');
      assert.notEqual(stageButton('Readback').dataset.tone,'green');
      for (const prior of done) assert.equal(stageButton(names[prior]).dataset.tone,'green');
    }
    render({...base,state:'completed',current_stage:id,internal_check:'verify',
      steps:[{id,state:'completed',tasks:verifiedChecks(...checks[id]),facts:[[id,'Actual measured result']]}]},false);
    assert.equal(guide.inspectedStage(),id);
    assert.equal(stageButton(name).children[2].textContent,'Complete');
    done.push(id);
  }
  selectStage('Encoders');
  assert.match(el('wizard-facts').children.map(n=>n.textContent).join('|'),/Actual measured result/);
  assert.equal(el('wizard-previous').hidden,true);
  // Clearing explicit inspection makes Continue choose the first unfinished stage.
  el('wizard-follow').onclick();
  const next=start();assert.equal(calls.at(-1).args.start_stage,'rotor');complete();await next;
  for (const name of ['Backlash','Fixed output','Readback']) assert.equal(stageButton(name).children[2].textContent,'Not run');
});

test('a restarted local chain waits for prefix evidence and hydrates only its own archive measurements',()=>{
  const {render,guide,stageButton,selectStage,el}=fixture();
  const root='e'.repeat(32),ctx={build:'043',sensor_conf:4};
  render({uid:'physical-unit',guided:true,chain_id:root,run_id:'child',test_stage:'drive',current_stage:'drive',
    sequence:['preflight','encoders','range','drive','rotor','verify'],history_context:ctx,
    state:'failed',steps:[{id:'drive',state:'failed'}]},false);
  assert.equal(el('wizard-rerun').disabled,true);
  const rows=[{id:'preflight',state:'completed',tasks:preflightChecks},
    {id:'encoders',state:'completed',tasks:encoderChecks,facts:[['Encoder result','Actual chain measurement']]},
    {id:'range',state:'completed',tasks:verifiedChecks('positive','negative','interval')}];
  guide.loadHistory('physical-unit',[
    {uid:'physical-unit',run_id:'foreign',chain_id:'f'.repeat(32),chain_steps:[{id:'rotor',state:'retained'}]},
    {uid:'physical-unit',run_id:root,stage:'sequence',history_context:ctx,chain_steps:rows,
      sequence:['preflight','encoders','range','drive','rotor','verify']}]);
  assert.equal(el('wizard-rerun').disabled,false);
  assert.equal(stageButton('Encoders').dataset.tone,'green');
  selectStage('Encoders');assert.match(el('wizard-facts').children.map(n=>n.textContent).join('|'),/Actual chain measurement/);
  assert.equal(stageButton('Rotor map').children[2].textContent,'Not run');
  render({uid:'physical-unit',guided:true,chain_id:root,run_id:'changed',test_stage:'drive',current_stage:'drive',
    history_context:{...ctx,sensor_conf:8},steps:[{id:'drive',state:'running'}]},true);
  assert.equal(stageButton('Encoders').dataset.tone,'green');
});

test('rotor capture names the actual acquisition gains and never guesses stored gains',()=>{
  const {render,el}=fixture();
  for (const [gain_source,expected] of [
    ['Held-out motor model, temporary acquisition settings','Capture with temporary model gains'],
    ['Installed gains verified against the held-out motor model','Capture with stored gains'],
    [undefined,'Capture rotor response']]) {
    render({uid:'physical-unit',guided:true,run_id:'rotor',test_stage:'rotor',current_stage:'rotor',phase:'rotor',total:8,
      metrics:{rotor_acquisition:{gain_source,acquisition_gains:[11,1,10]}},steps:[{id:'rotor',state:'running'}]},true);
    assert.equal(el('wizard-tasks').children[0].children[1].textContent,expected);
  }
});

test('same-chain sensor controller and rotor commits preserve earlier measured outcomes and plots',()=>{
  const {render,stageButton,selectStage,guide,el}=fixture();
  const root='8'.repeat(32),uid='physical-unit';
  const context={build:'043',sensors:[1,1,2,2,6000000],native_settings:'initial',sensor_conf:4,
    gains:[9,1,7],rotor:0,working_pwm:[45,60],profile:13};
  const measured=(id,keys)=>({id,state:'completed',tasks:verifiedChecks(...keys),
    facts:[[id,'Original measured result']],plots:[{title:id+' measured plot'}]});
  const original=[measured('preflight',['identity','range','guard']),measured('encoders',['motor','output','moves']),
    measured('output_filter',['baseline','decision']),measured('range',['positive','negative','interval']),
    measured('drive',['record','fit','holdout'])];
  render({uid,guided:true,chain_id:root,run_id:root,stage:'sequence',history_context:{...context},
    current_stage:'rotor',state:'failed',steps:[...original,{id:'rotor',state:'failed'}]},false);
  const updates=[
    ['output_filter',{sensor_conf:8,native_settings:'filter committed',profile:14},['baseline','decision']],
    ['rotor',{gains:[11,1,10],rotor:100,profile:15},['coverage','compare','stored']],
    ['controller',{gains:[10,2,9],working_pwm:[46,61],native_settings:'gains committed',profile:16},['candidate','compare','stored']]];
  const names=['Preflight','Encoders','Hysteresis','PWM range','Motor model'];
  for (const [id,change,keys] of updates) {
    Object.assign(context,change);
    render({uid,guided:true,chain_id:root,run_id:'local-'+id,stage:id,test_stage:id,
      history_context:{...context},current_stage:id,state:'completed',steps:[measured(id,keys)]},false);
    for (const name of names) assert.equal(stageButton(name).children[2].textContent,'Complete',name+' after '+id);
    selectStage('Encoders');
    assert.match(el('wizard-facts').children.map(n=>n.textContent).join('|'),/Original measured result/);
    assert.equal(guide.stagePlots([],true)[0].title,'encoders measured plot');
  }
  assert.equal(stageButton('Rotor map').children[2].textContent,'Complete');
  render({uid,guided:true,chain_id:root,run_id:'firmware-change',test_stage:'range',current_stage:'range',
    history_context:{...context,build:'044'},steps:[{id:'range',state:'running'}]},true);
  assert.equal(stageButton('Encoders').dataset.tone,'green');
  assert.equal(stageButton('Rotor map').dataset.tone,'green');
  selectStage('Encoders');
  assert.equal(el('wizard-record-context').hidden,false);
  assert.match(el('wizard-record-context').textContent,/Recorded with different firmware/);
  assert.equal(guide.stagePlots([],true)[0].title,'encoders measured plot');
});

test('parameter tables distinguish calculated and applied values and preserve each disclosure without calls',()=>{
  const {render,selectStage,el,calls}=fixture();
  const table={columns:['Parameter','Calculated','Applied / stored','Units','Meaning'],note:'Recorded values.',
    rows:[['Position P','9','6','1/s','Position error to requested speed.']]};
  const snapshot={uid:'physical-unit',guided:true,run_id:'parameters',state:'completed',steps:[
    {id:'controller',state:'retained',tasks:verifiedChecks('candidate','compare','stored'),parameter_table:table},
    {id:'rotor',state:'completed',tasks:verifiedChecks('coverage','compare','stored'),parameter_table:{...table,
      rows:[['Map','128 coefficients; -2 to 2.25','128 coefficients; -2 to 2.25','output counts','<Recorded, not HTML>']]}},
    {id:'output_map',state:'pending'}]};
  render(snapshot);selectStage('Gains');
  assert.equal(el('wizard-stage-details').open,false);
  assert.equal(el('wizard-parameters').hidden,false);
  assert.equal(el('wizard-parameters').open,false);
  assert.deepEqual(el('wizard-parameter-body').children[0].children.map(n=>n.textContent),table.rows[0]);
  el('wizard-parameters').open=true;
  render(snapshot);assert.equal(el('wizard-parameters').open,true);
  selectStage('Rotor map');assert.equal(el('wizard-parameters').open,false);
  assert.equal(el('wizard-parameter-body').children[0].children[4].textContent,'<Recorded, not HTML>');
  selectStage('Gains');assert.equal(el('wizard-parameters').open,true);
  selectStage('Output map');assert.equal(el('wizard-parameters').hidden,true);
  assert.equal(calls.length,0);
});

test('source coefficient arrays stay collapsed and render every value only on expansion',()=>{
  const {render,selectStage,el,calls}=fixture();
  const rows=Array.from({length:1025},(_,i)=>[`[${i}]`,String(i-512),'Not recorded',String(i-512)]);
  render({uid:'physical-unit',guided:true,run_id:'source-parameters',state:'completed',steps:[
    {id:'output_map',state:'completed',parameter_table:{columns:['Parameter','Calculated','Applied in RAM','Saved readback','Units','Meaning'],
      note:'Source readback.',rows:[['Output map','1025 values','Not recorded','1025 values','counts','Source coordinates']],
      sections:[{title:'Output encoder compensation · 1025 values',columns:['Index','Calculated','Applied in RAM','Saved readback'],rows}]}},
    {id:'rotor',state:'completed',parameter_table:{columns:[],rows:[],note:'No valid source body.',sections:[]}}]});
  selectStage('Output map');
  const detail=el('wizard-parameter-sections').children[0];
  assert.equal(detail.children.length,1);
  detail.open=true;detail.ontoggle();
  const body=detail.children[1].children[0].children[1];
  assert.equal(body.children.length,1025);
  assert.deepEqual(body.children[1024].children.map(c=>c.textContent),rows[1024]);
  detail.ontoggle();assert.equal(detail.children.length,2);
  selectStage('Rotor map');
  assert.equal(el('wizard-parameters').hidden,false);
  assert.equal(el('wizard-parameter-sections').children.length,0);
  assert.equal(el('wizard-parameter-note').textContent,'No valid source body.');
  assert.equal(calls.length,0);
});

test('restart after firmware update restores only the selected chain and its recorded parameters',()=>{
  const {render,guide,stageButton,selectStage,el}=fixture();
  const uid='physical-unit',root='30101cf5fa124343b38f46fa4d531e44';
  render({uid,guided:true,chain_id:root,run_id:'ecd7a123a16b4db797ea0fc0d0bcebf6',test_stage:'returns',
    history_context:{build:'049',profile:19},current_stage:'returns',state:'completed',
    steps:[{id:'returns',state:'completed'}]},false);
  const table={columns:['Parameter','Calculated','Applied / stored','Units','Meaning'],
    rows:[['Position P','9','6','1/s','Position error to requested speed.']]};
  guide.loadHistory(uid,[{uid,run_id:root,stage:'sequence',history_context:{build:'044',profile:19},
    chain_steps:[{id:'controller',state:'retained',tasks:verifiedChecks('candidate','compare','stored'),parameter_table:table}]},
    {uid,run_id:'foreign',chain_id:'other-chain',chain_steps:[{id:'rotor',state:'completed',tasks:verifiedChecks('coverage','compare','stored')}]}]);
  assert.equal(stageButton('Gains').children[2].textContent,'Complete');
  assert.equal(stageButton('Rotor map').children[2].textContent,'Not run');
  selectStage('Gains');
  assert.equal(el('wizard-parameters').hidden,false);
  assert.equal(el('wizard-parameter-body').children[0].children[2].textContent,'6');
  assert.match(el('wizard-record-context').textContent,/original test results/);
});

test('restart replaces stale cached outcomes with the newest same-chain measured attempt',()=>{
  for (const legacyCache of [false,true]) {
    const storage=new Map(),root='7'.repeat(32),uid='physical-unit',ctx={build:'043',sensors:[1,1,2,2,6000000]};
    const first=fixture(storage);
    first.render({uid,guided:true,chain_id:root,run_id:root,stage:'sequence',history_context:ctx,
      state:'failed',current_stage:'encoders',steps:[{id:'preflight',state:'completed',tasks:preflightChecks},
        {id:'encoders',state:'failed',facts:[['Outcome','Stale failure']]}]},false);
    if (legacyCache) {
      const saved=JSON.parse(storage.get('sts-calibration-chain:'+uid));
      for (const row of Object.values(saved.rows)) delete row.chainRun;
      storage.set('sts-calibration-chain:'+uid,JSON.stringify(saved));
    }
    const fresh=fixture(storage);
    const live={uid,guided:true,chain_id:root,run_id:'local-drive',test_stage:'drive',current_stage:'drive',
      history_context:ctx,steps:[{id:'drive',state:'running'}]};
    fresh.render(live,true);
    const old={uid,run_id:root,stage:'sequence',completed_at:'2026-11-30T09:00:00Z',history_context:ctx,
      chain_steps:[{id:'encoders',state:'failed',facts:[['Outcome','Stale failure']]}]};
    const newest={uid,run_id:'new-encoder-test',chain_id:root,completed_at:'2026-11-30T10:00:00Z',history_context:ctx,
      chain_steps:[{id:'encoders',state:'completed',tasks:encoderChecks,facts:[['Outcome','Newest measured pass']],
        plots:[{title:'Latest encoder plot'}]}]};
    fresh.guide.loadHistory(uid,[old,newest]); // Deliberately not sorted.
    fresh.selectStage('Encoders');
    assert.equal(fresh.stageButton('Encoders').children[2].textContent,'Complete');
    assert.match(fresh.el('wizard-facts').children.map(n=>n.textContent).join('|'),/Newest measured pass/);
    assert.equal(fresh.guide.stagePlots([],true)[0].title,'Latest encoder plot');
    const failed={...newest,run_id:'latest-encoder-test',completed_at:'2026-11-30T11:00:00Z',
      chain_steps:[{id:'encoders',state:'failed',facts:[['Outcome','Newest measured rejection']]}]};
    fresh.guide.loadHistory(uid,[old,newest,failed]);
    fresh.render({...live,prerequisite_source:{stages:['encoders'],run_id:newest.run_id},
      prerequisite_steps:[{...newest.chain_steps[0],reused:true,source_run:newest.run_id}]},true);
    fresh.selectStage('Encoders');
    assert.equal(fresh.stageButton('Encoders').children[2].textContent,'Rejected');
    assert.match(fresh.el('wizard-facts').children.map(n=>n.textContent).join('|'),/Newest measured rejection/);
    fresh.render({...live,run_id:'live-encoder-test',test_stage:'encoders',current_stage:'encoders',
      steps:[{id:'encoders',state:'running'}]},true);
    fresh.guide.loadHistory(uid,[failed,newest,old]);
    assert.equal(fresh.stageButton('Encoders').dataset.tone,'active');
  }
});

test('supported fresh sequences include output mapping by default and keep an explicit opt out',async()=>{
  const {device,render,el,start,calls,complete}=fixture();
  Object.assign(device,{output_correction:true,as5600_diagnostics:true});render();
  let pending=start();assert.equal(calls.at(-1).args.full_turn_output,true);complete();await pending;
  el('guided-full-turn').checked=false;el('guided-full-turn').onchange();render();
  assert.equal(el('guided-full-turn').checked,false);
  pending=start();assert.equal(calls.at(-1).args.full_turn_output,undefined);complete();await pending;
});

test('preparation shows the achieved resting angle without claiming the measurement passed',()=>{
  const {render,el,stageButton,selectStage}=fixture();
  const metrics={stage_preparation:{encoders:[{state:'verified',requested_center:2048,achieved_reference:2044,quiet_ms:408}]}};
  const cal={guided:true,run_id:'prepare',current_stage:'encoders',metrics,steps:[
    {id:'preflight',state:'completed',tasks:preflightChecks},{id:'encoders',state:'running',fraction:0}]};
  render(cal,true);
  const facts=()=>el('wizard-facts').children.map(n=>n.textContent).join('|');
  assert.match(facts(),/Preparation\|Ready/);
  assert.match(facts(),/179\.65°.*requested 180\.00°/);
  assert.match(facts(),/Both shafts at rest\|408 ms/);
  assert.equal(stageButton('Encoders').dataset.tone,'active');
  assert.equal(stageButton('Encoders').children[2].textContent,'Running 0%');
  metrics.stage_preparation.encoders[0].first_arm={state:'failed',reason:'Motor sample did not advance.'};
  render(cal,true);
  assert.match(facts(),/Preparation\|Stopped/);
  assert.match(facts(),/Motor sample did not advance/);
  selectStage('Preflight');assert.doesNotMatch(facts(),/Starting angle|Both shafts at rest/);
});

function fixture(storage=new Map(), delayReset=false, fetchPlots=undefined) {
  const nodes = new Map(), calls = [];
  const element = () => ({
    value:'', dataset:{}, children:[], events:{}, parentElement:{},
    setAttribute(key, value) { this[key] = value; },
    showModal() { this.open=true; }, close() { this.open=false;this.onclose?.(); },
    focus() { document.activeElement=this; }, isConnected:true, getClientRects() { return [{}]; },
    addEventListener(key, fn) { this.events[key] = fn; },
    reset() {}, reportValidity() { return true; }, closest() { return this.parentElement; },
    replaceChildren(...children) { this.children = children; }, append(...children) { this.children.push(...children); }
  });
  function el(id) {
    assert.ok(ids.has(id), 'Missing Studio element #' + id);
    if (!nodes.has(id)) {
      const node = element();
      const tag = page.match(new RegExp('<[^>]*\\bid="' + id + '"[^>]*>'))[0];
      node.value = tag.match(/\bvalue="([^"]*)"/)?.[1] || '';
      if (id==='source-gate-holding-mode' || id==='source-gate-holding-fixture') {
        const select=page.slice(page.indexOf(tag),page.indexOf('</select>',page.indexOf(tag)));
        node.options=Array.from(select.matchAll(/<option value="([^"]*)"/g),m=>({value:m[1],hidden:false}));
        node.value=node.options[0].value;
      }
      for (const prop of ['checked','hidden','disabled']) node[prop] = new RegExp('\\s' + prop + '(?:\\s|/?>)').test(tag);
      nodes.set(id, node);
    }
    return nodes.get(id);
  }
  const device = {id:1,uid:'physical-unit',board:1,motor:1,output:2,timed:2,clock:6000000,caps:63};
  const state = {view:'calibration', source:'live',port:'bench',selected:1,devices:[device]};
  let complete, fail, requestNumber = 0;
  const document = {getElementById:el, createElement:element, addEventListener:(name,fn) => {if(name==='DOMContentLoaded')fn();}};
  const api = (name,args) => {
    calls.push({name,args:{...args}});
    if (name==='profile_read') return Promise.resolve({id:device.id,uid:device.uid,generation:19,crc32:12345});
    const response=name==='calibration_reset'?{state:'verified',profile:{uid:args.uid},request:args}:undefined;
    if (name==='calibration_reset' && !delayReset) return Promise.resolve(response);
    return new Promise((resolve, reject) => {complete = (value=response)=>resolve(value); fail = reject;});
  };
  const sessionStorage={getItem:k=>storage.get(k) ?? null,setItem:(k,v)=>storage.set(k,v),removeItem:k=>storage.delete(k)};
  const guide = vm.runInNewContext(settingsScript + '\n' + script + '\nCalibrationGuide',
    {state,document,api,sessionStorage,fetch:fetchPlots,notice(){},refresh(){},crypto:{randomUUID:()=>'request-'+(++requestNumber)}});
  const render = (cal={},active=false) => guide.render(state,device,cal,active,true);
  const start = () => el('guided-open').onclick();
  const runTest = () => el('wizard-rerun').onclick();
  const stageButton = label => {
    const item = el('wizard-rail').children.flatMap(group=>group.children[1].children).find(li => li.children[0].children[1].textContent === label);
    assert.ok(item, 'Missing stage ' + label);
    return item.children[0];
  };
  const selectStage = label => stageButton(label).onclick();
  render();
  return {state,device,el,calls,start,runTest,stageButton,selectStage,render,guide,
    complete:value=>complete(value),fail:message=>fail(new Error(message))};
}

test('source reconnect restores only device stage bits despite a newer complete archive and browser cache',()=>{
  const storage=new Map(), first=fixture(storage), uid=first.device.uid;
  const method='servoproject_7a80c914_sts_banks_v1', chain='a'.repeat(32);
  const order=['preflight','encoders','range','drive','controller','rotor','returns','verify'];
  const saved=mask=>({uid,method,guided:true,saved_profile:true,state:'idle',chain_id:chain,
    profile_generation:9,profile_body_crc32:123,sequence:order,
    steps:[...order.map((id,i)=>({id,state:mask&(1<<i)?'completed':'pending',
      criterion:'Original source criterion',detail:'Read from servo profile 9.'})),
      ...['output_filter','observer','trajectory_feedforward','output_map','backlash','fixed_output'].map(id=>({id,state:'unavailable'}))]});
  const archive={guided:true,method,chain_id:chain,archive:{uid,run_id:chain,outcome:'completed'},steps:saved(255).steps};
  first.render({...saved(255),run_id:chain});
  for (const f of [first,fixture(storage)]) {
    f.device.source_calibration={sequence:order};f.state.analysis=archive;
    const cal={persisted_profile:saved(7)};
    f.render(cal);f.guide.renderResult(archive,cal,uid);
    for (const name of ['Preflight','Encoders','PWM range']) assert.equal(f.stageButton(name).dataset.tone,'green');
    for (const name of ['Motor model','Gains','Rotor map','Readback','Output map'])
      assert.notEqual(f.stageButton(name).dataset.tone,'green');
    f.selectStage('Encoders');
    const tasks=f.el('wizard-tasks').children.map(row=>row.children.map(c=>c.textContent).join(' ')).join('|');
    assert.match(tasks,/Source stage criterion/);assert.match(tasks,/Read from servo profile 9/);
    assert.doesNotMatch(tasks,/Small reversals|AS5600 at rest/);
    f.render({persisted_profile:saved(0)});
    assert.notEqual(f.stageButton('Preflight').dataset.tone,'green');
  }
});

test('source rail shows working stages and honest output-map preparation, with functions inside Motor model',()=>{
  const f=fixture(),method='servoproject_7a80c914_sts_banks_v1',chain='c'.repeat(32);
  const order=['preflight','encoders','range','drive','controller','rotor','returns','verify'];
  const manual=['output_filter','observer','trajectory_feedforward','output_map','backlash','fixed_output'];
  const saved={uid:f.device.uid,method,guided:true,saved_profile:true,state:'completed',chain_id:chain,
    profile_generation:28,profile_body_crc32:123,sequence:order,output_map_present:false,internal_feedforward:true,
    steps:[...order.map(id=>({id,state:'completed',criterion:'Original source criterion'})),
      ...manual.map(id=>({id,state:'unavailable'}))]};
  f.device.source_calibration={sequence:order};
  const cal={persisted_profile:saved};f.render(cal);
  const labels=()=>f.el('wizard-rail').children.flatMap(g=>g.children[1].children.map(li=>li.children[0].children[1].textContent));
  assert.deepEqual(labels(),['Preflight','Encoders','PWM range','Motor model','Gains','Rotor map','Output map','Returns','Readback','Clamped output','Approach to stops','Lever + weight']);
  assert.equal(f.stageButton('Output map').children[2].textContent,'Preparation required');
  assert.notEqual(f.stageButton('Output map').dataset.tone,'green');
  assert.match(f.el('wizard-start-note').textContent,/Free-shaft calibration complete/);
  assert.match(f.el('wizard-start-note').textContent,/Output map has not been measured in this profile/);
  f.selectStage('Output map');
  assert.equal(f.el('wizard-rerun').disabled,true);
  assert.match(f.el('wizard-explanation').textContent,/full turn under clockwise load/);
  assert.match(f.el('wizard-explanation').textContent,/stops and waits.*Press Ready/);
  assert.doesNotMatch(f.el('wizard-explanation').textContent,/remove the lever and load|Start unloaded|six seconds/);
  f.selectStage('Motor model');
  let facts=f.el('wizard-facts').children.map(x=>x.textContent).join(' ');
  assert.match(facts,/Observer.*Included in the source controller/);
  assert.match(facts,/Feedforward.*Enabled in the saved profile/);
  saved.internal_feedforward=false;f.render(cal);f.selectStage('Motor model');
  facts=f.el('wizard-facts').children.map(x=>x.textContent).join(' ');
  assert.match(facts,/Feedforward.*Disabled in the saved profile/);
  const analysis={...saved,archive:{uid:f.device.uid,run_id:chain,outcome:'completed'}};
  f.guide.renderResult(analysis,cal,f.device.uid);
  assert.equal(f.el('guided-outcome').textContent,'Free-shaft calibration complete');
  assert.match(f.el('guided-decision').textContent,/has not been measured in this profile/);
  saved.output_map_present=true;f.render(cal);
  assert.doesNotMatch(f.el('wizard-start-note').textContent,/has not been measured in this profile/);
});

test('active original source stages use their own completed criteria without legacy check fabrication',()=>{
  const f=fixture(), method='servoproject_7a80c914_sts_banks_v1';
  f.device.source_calibration={sequence:['preflight','encoders','range']};
  f.render({method,guided:true,uid:f.device.uid,run_id:'source-active',state:'running',current_stage:'range',
    steps:[{id:'preflight',state:'completed',criterion:'Verified SP4 identity and bootstrap'},
      {id:'encoders',state:'completed',criterion:'Released paired acquisitions'},
      {id:'range',state:'running'}]},true);
  assert.equal(f.stageButton('Encoders').dataset.tone,'green');
  f.selectStage('Encoders');assert.match(f.el('wizard-explanation').textContent,/Released paired acquisitions/);
  assert.doesNotMatch(f.el('wizard-explanation').textContent,/turns the shaft a short distance/);
});

function sourceFixture() {
  const f=fixture(),order=['preflight','encoders','range','drive','controller','rotor','output_map','returns','verify'];
  const finish=f.complete;f.complete=async value=>{finish(value);await new Promise(setImmediate);};
  f.device.source_paired_snapshot=true;
  f.device.source_calibration={sequence:order,output_map_fixture_required:true,manual_tests:['lever_load','fixed_output','stop_contact']};
  f.device.source_profile={valid:true,generation:28,body_crc32:123};
  f.record={method:'servoproject_7a80c914_sts_banks_v1',uid:f.device.uid,id:1,guided:true,run_id:'source-run',chain_id:'d'.repeat(32),
    state:'completed',sequence:order,steps:order.map(id=>({id,state:id==='output_map'?'pending':'completed'}))};
  f.render(f.record);
  f.gate=(stage,phase,token=stage+'-'+phase,extra={})=>{
    const record={...f.record,state:'running',current_stage:stage,waiting_step:{id:1,uid:f.device.uid,run_id:f.record.run_id,
      stage,phase,token,released:true,can_continue:true,can_skip:true,can_cancel:true,message:'Recorded release; wait for explicit action.',...extra},
      steps:f.record.steps.map(s=>s.id===stage?{...s,state:'running'}:s)};
    f.render(record,true);return record;
  };
  return f;
}

test('source output launch opens preparation without fabricating a fixture or sending the legacy map request',async()=>{
  const f=sourceFixture();f.selectStage('Output map');
  f.el('guided-source-supported').checked=false;
  f.el('guided-source-fixture-type').value='lever';f.el('guided-load-mass').value='';f.el('guided-load-radius').value='';
  f.runTest();assert.equal(f.calls.length,1);
  const args=f.calls.at(-1).args;
  assert.equal(args.test_stage,'output_map');
  for (const key of ['fixture','load_mass_g','pulley_radius_mm','release_supported','output_only','full_turn_output','loaded_output','center_bare_shaft']) assert.equal(args[key],undefined);
  await f.complete();
});

test('source released output gates never auto-advance and bind Ready Skip Cancel to the current token',async()=>{
  const f=sourceFixture();let record=f.gate('output_map','prepare');
  assert.equal(f.el('source-stage-gate').open,true);assert.equal(f.calls.length,0);
  f.render(record,true);assert.equal(f.calls.length,0);
  let prevented=false;f.el('source-stage-gate').oncancel({preventDefault(){prevented=true;}});
  assert.equal(prevented,true);assert.equal(f.calls.length,0);
  f.el('source-gate-ready').onclick();assert.equal(f.calls.length,0);
  assert.match(f.el('source-gate-error').textContent,/Confirm the checkbox/);
  f.el('source-gate-mass').value='200';f.el('source-gate-diameter').value='50';
  f.el('source-gate-diameter').oninput();
  assert.equal(f.el('source-gate-radius').value,'25');
  assert.equal(f.el('source-gate-picture').src,'/assets/fixture-drum.svg#cw');
  assert.match(f.el('source-gate-picture-note').textContent,/motor sweeps both ways/);
  f.el('source-gate-supported').checked=true;f.el('source-gate-ready').onclick();f.el('source-gate-ready').onclick();
  assert.equal(f.calls.length,1);assert.deepEqual(f.calls[0],{name:'calibrate_step',args:{id:1,uid:f.device.uid,
    run_id:f.record.run_id,stage:'output_map',token:'output_map-prepare',action:'continue',fixture:'drum',
    load_mass_g:200,pulley_radius_mm:25,drum_ready:true}});
  await f.complete();
  f.gate('output_map','cw');f.el('source-gate-skip').onclick();assert.equal(f.calls.at(-1).args.action,'skip');
  assert.equal(f.calls.at(-1).args.fixture,undefined);await f.complete();
  f.gate('output_map','ccw');assert.equal(f.el('source-gate-picture').src,'/assets/fixture-drum.svg#ccw');
  f.el('source-gate-cancel').onclick();assert.equal(f.calls.at(-1).args.action,'cancel');await f.complete();
  const before=f.calls.length;f.gate('output_map','cw','foreign',{uid:'different-unit'});
  assert.equal(f.el('source-stage-gate').open,false);f.el('source-gate-ready').onclick();assert.equal(f.calls.length,before);
  f.gate('output_map','cw','wrong-id',{id:2});assert.equal(f.el('source-stage-gate').open,false);
});

test('drum defaults, diameter conversion and draft survive reload without carrying readiness',()=>{
  const storage=new Map();
  const f=fixture(storage);
  f.device.source_calibration={sequence:['output_map'],output_map_fixture_required:true};f.device.source_paired_snapshot=true;
  const record={uid:f.device.uid,id:1,guided:true,run_id:'run',state:'running',current_stage:'output_map',
    method:'servoproject_7a80c914_sts_banks_v1',steps:[{id:'output_map',state:'running'}],
    waiting_step:{id:1,uid:f.device.uid,run_id:'run',stage:'output_map',phase:'prepare',token:'setup',released:true,can_continue:true}};
  f.render(record,true);
  assert.equal(f.el('source-gate-mass').value,'200');assert.equal(f.el('source-gate-diameter').value,'50');
  assert.match(f.el('source-gate-calculation').textContent,/0\.049 N\u00b7m \(0\.50 kgf\u00b7cm\)/);
  assert.match(f.el('source-gate-calculation').textContent,/157 mm.*210 mm/);
  f.el('source-gate-diameter').value='60';f.el('source-gate-diameter').oninput();
  f.el('source-gate-mass').value='250';f.el('source-gate-mass').oninput();
  f.el('source-gate-supported').checked=true;
  const fresh=fixture(storage);Object.assign(fresh.device,f.device);fresh.render(record,true);
  assert.equal(fresh.el('source-gate-diameter').value,'60');assert.equal(fresh.el('source-gate-radius').value,'30');
  assert.equal(fresh.el('source-gate-mass').value,'250');assert.equal(fresh.el('source-gate-supported').checked,false);
  assert.equal(fresh.calls.length,0);
});

test('Ready keeps request errors inside the dialog and unlocks retry',async()=>{
  const f=sourceFixture();const record=f.gate('output_map','prepare');
  f.el('source-gate-supported').checked=true;f.el('source-gate-ready').onclick();
  f.fail('Servo is unavailable');await new Promise(setImmediate);
  assert.equal(f.el('source-gate-error').hidden,false);
  assert.match(f.el('source-gate-error').textContent,/Servo is unavailable/);
  assert.equal(f.el('source-gate-ready').disabled,false);
  assert.equal(f.el('source-stage-gate').open,true);
  f.render(record,true);assert.match(f.el('source-gate-error').textContent,/Servo is unavailable/);
});

test('source output Apply waits for its recorded plot and bare gate requires only explicit Ready',async()=>{
  const f=sourceFixture();let record=f.gate('output_map','review');
  assert.equal(f.el('source-gate-ready').textContent,'Apply map');assert.equal(f.el('source-gate-ready').disabled,true);
  f.el('source-gate-ready').onclick();assert.equal(f.calls.length,0);
  record.steps.find(s=>s.id==='output_map').plots=[{title:'Original output correction',series:[{x:[0,1],y:[0,1]}]}];
  f.render(record,true);assert.equal(f.el('source-gate-plots').hidden,false);assert.equal(f.el('source-gate-ready').disabled,false);
  f.el('source-gate-ready').onclick();assert.equal(f.calls.at(-1).args.action,'continue');await f.complete();
  f.gate('returns','bare','remove-fixture',{can_skip:false});
  assert.equal(f.el('source-gate-fixture-fields').hidden,true);assert.equal(f.el('source-gate-skip').hidden,true);
  assert.match(f.el('source-stage-gate-title').textContent,/Remove the fixture/);
  f.el('source-gate-ready').onclick();assert.equal(f.calls.at(-1).args.stage,'returns');assert.equal(f.calls.at(-1).args.fixture,undefined);
  await f.complete();f.render(f.record);assert.equal(f.el('source-stage-gate').open,false);
});

test('source manual checks send declared geometry and remain recorded evidence rather than profile greens',async()=>{
  const f=sourceFixture();f.selectStage('Lever + weight');
  f.el('guided-load-mass').value='200';f.el('guided-load-radius').value='111';f.el('guided-source-supported').checked=true;
  f.runTest();const args=f.calls.at(-1).args;
  assert.equal(args.test_stage,'lever_load');assert.equal(args.fixture,undefined);assert.equal(args.center_bare_shaft,undefined);
  await f.complete();
  const manual={id:'lever_load',uid:f.device.uid,state:'recorded',profile_generation:28,profile_body_crc32:123,
    fixture:{type:'lever',load_mass_g:200,lever_distance_mm:111},facts:[['Hanging mass','200 g']],
    trial_report:{title:'Loaded measured holds',columns:['Target','Error'],rows:[[['3°',''],['0.1°','Measured']]],note:'No retuning.'}};
  f.render({...f.record,manual_result:manual});f.selectStage('Lever + weight');
  assert.equal(f.stageButton('Lever + weight').children[2].textContent,'Recorded');assert.notEqual(f.stageButton('Lever + weight').dataset.tone,'green');
  assert.match(f.el('wizard-record-context').textContent,/Edited setup values have not been verified/);
  assert.equal(f.el('wizard-trials').hidden,false);
  f.device.source_profile.generation=29;f.render({...f.record,manual_result:manual});
  assert.equal(f.stageButton('Lever + weight').children[0].textContent,'✓');
  assert.equal(f.stageButton('Lever + weight').children[2].textContent,'Recorded');
  f.selectStage('Clamped output');f.runTest();
  assert.equal(f.calls.at(-1).args.test_stage,'fixed_output');assert.equal(f.calls.at(-1).args.clamped,undefined);
  assert.equal(f.calls.at(-1).args.load_mass_g,undefined);await f.complete();
});

test('connecting to the servo shows loading instead of a blank not-run map',()=>{
  const f=sourceFixture();
  f.guide.render(f.state,undefined,{state:'idle'},false,false);
  assert.equal(f.el('wizard-rail').hidden,true);
  assert.equal(f.el('wizard-detail').hidden,true);
  assert.match(f.el('wizard-report-status').textContent,/Reading saved calibration/);
  assert.equal(f.el('guided-open').disabled,true);
  f.render(f.record);
  assert.equal(f.el('wizard-rail').hidden,false);
  assert.equal(f.el('wizard-report-status').hidden,true);
});

test('reloaded manual report keeps its table and plots alongside device-authoritative calibration stages',()=>{
  const f=sourceFixture();
  const manual={id:'fixed_output',uid:f.device.uid,state:'recorded',profile_generation:28,profile_body_crc32:123,
    fixture:{type:'clamped_output'},plots:[{title:'Motor shaft displacement',series:[{x:[0,1],y:[0,.5]}]}],
    trial_report:{title:'Manual measurement',columns:['Travel'],rows:[[['0.47','']]],note:'Measured'}};
  f.state.analysis={...f.record,state:'completed',manual_result:manual,archive:{run_id:'manual-run',uid:f.device.uid,outcome:'recorded'}};
  const cal={state:'idle',persisted_profile:{...f.record,profile_generation:28,profile_body_crc32:123}};
  f.render(cal);f.selectStage('Clamped output');
  assert.equal(f.el('wizard-trials').hidden,false);
  assert.equal(f.guide.stagePlots([]).length,1);
  assert.equal(f.stageButton('Preflight').dataset.tone,'green');
  f.state.analysis.archive.uid='another-physical-device';f.render(cal);
  assert.equal(f.el('wizard-trials').hidden,true);
});

test('manual measurements keep checkmarks across restored generations, changed settings and reload',()=>{
  for(const crc of [123,456]){
    const f=sourceFixture();
    f.device.source_profile={valid:true,generation:99,body_crc32:crc};
    const reports=Object.fromEntries([['fixed_output','Clamped output'],['stop_contact','Approach to stops']].map(([id])=>[id,{
      id,uid:f.device.uid,state:'recorded',profile_generation:96,profile_body_crc32:123,
      fixture:{type:id},trial_report:{title:'Measured',columns:['Travel'],rows:[[['0.47','']]]},
      plots:[{title:id,series:[{x:[0,1],y:[0,.47]}]}]}]));
    const cal={state:'idle',persisted_profile:{...f.record,profile_generation:99,profile_body_crc32:crc,manual_results:reports}};
    for(let poll=0;poll<2;poll++){
      f.render(cal);
      for(const name of ['Clamped output','Approach to stops']){
        f.selectStage(name);
        assert.equal(f.stageButton(name).children[0].textContent,'✓');
        assert.equal(f.stageButton(name).children[2].textContent,'Recorded');
        assert.equal(f.el('wizard-trials').hidden,false);
        assert.equal(f.guide.stagePlots([]).length,1);
      }
    }
    reports.stop_contact.state='failed';f.render(cal);
    assert.equal(f.stageButton('Approach to stops').children[0].textContent,'×');
    f.selectStage('Approach to stops');assert.equal(f.el('wizard-trials').hidden,false);
  }
});

test('cancelling an unstarted manual test preserves independent measured reports after reload',()=>{
  const f=sourceFixture();
  const manual={id:'fixed_output',uid:f.device.uid,state:'recorded',profile_generation:28,profile_body_crc32:123,
    fixture:{type:'clamped_output'},plots:[{title:'Saved motor travel',series:[{x:[0,1],y:[0,.47]}]}],
    trial_report:{title:'Manual measurement',columns:['Travel'],rows:[[['0.47','']]],note:'Measured'}};
  const profile={...f.record,profile_generation:28,profile_body_crc32:123,manual_results:{fixed_output:manual}};
  f.render({state:'idle',persisted_profile:profile});f.selectStage('Clamped output');
  assert.equal(f.el('wizard-trials').hidden,false);assert.equal(f.guide.stagePlots([]).length,1);
  f.render({...f.record,state:'stopped',current_stage:'lever_load',final_phase:'lever_load',manual_result:null,
    persisted_profile:profile,manual_results:profile.manual_results});
  f.selectStage('Clamped output');
  assert.equal(f.el('wizard-trials').hidden,false);assert.equal(f.guide.stagePlots([]).length,1);
  assert.equal(f.stageButton('Preflight').dataset.tone,'green');
  f.render({state:'idle',persisted_profile:profile});f.selectStage('Clamped output');
  assert.equal(f.el('wizard-trials').hidden,false);assert.equal(f.guide.stagePlots([]).length,1);
});

test('Recorded run switches both ways without losing other manual results or selected-stage focus',()=>{
  const f=sourceFixture(),uid=f.device.uid;
  const report=(id,value,run)=>({id,uid,state:'recorded',source_run:run,fixture:{type:id},
    trial_report:{title:id,columns:['Travel'],rows:[[[value,'']]]},
    plots:[{title:id+value,series:[{x:[0,1],y:[0,Number(value)]}]}]});
  const reports={fixed_output:report('fixed_output','0.47','clamp-latest'),
    stop_contact:report('stop_contact','0.25','stops-latest'),lever_load:report('lever_load','0.10','lever-latest')};
  const cal={state:'idle',persisted_profile:{...f.record,profile_generation:108,manual_results:reports}};
  f.render(cal);f.selectStage('Clamped output');
  const archives=[['clamp-old',report('fixed_output','0.32','clamp-old')],['clamp-latest',reports.fixed_output]];
  for(const [run,manual] of [...archives,...archives]){
    const a={...f.record,manual_result:manual,archive:{run_id:run,uid,outcome:'recorded'}};
    f.guide.inspectArchive(run);
    // Polls can still contain the preceding archive while the new one loads.
    f.render(cal);
    f.state.analysis={...a,state:'running'};f.render(cal);
    f.state.analysis=a;f.render(cal);f.guide.renderResult(a,cal,uid);
    assert.equal(f.guide.inspectedStage(),'fixed_output');
    assert.equal(f.guide.inspectedRun(),run);
    assert.equal(f.guide.stagePlots([])[0].title,manual.plots[0].title);
    for(const [id,label] of [['stop_contact','Approach to stops'],['lever_load','Lever + weight']]){
      assert.equal(f.stageButton(label).children[0].textContent,'✓');
      f.selectStage(label);assert.equal(f.el('wizard-trials').hidden,false);
      assert.equal(f.guide.stagePlots([])[0].title,reports[id].plots[0].title);
    }
    f.selectStage('Clamped output');
  }
  f.state.analysis={};f.guide.inspectArchive(null);f.render(cal);f.selectStage('Clamped output');
  assert.equal(f.guide.stagePlots([])[0].title,reports.fixed_output.plots[0].title);
  assert.equal(f.calls.length,0);
});

test('viewing an old failed manual attempt preserves its evidence and the latest recorded checkmark',()=>{
  const f=sourceFixture(),uid=f.device.uid;
  const latest={id:'fixed_output',uid,state:'recorded',trial_report:{title:'Latest',columns:['Travel'],rows:[[['0.47','']]]}};
  const cal={state:'idle',persisted_profile:{...f.record,manual_results:{fixed_output:latest}}};
  f.render(cal);f.selectStage('Clamped output');
  const old={...f.record,state:'failed',message:'Old attempt failed',manual_result:{...latest,state:'failed',trial_report:{...latest.trial_report,title:'Old partial measurement'}},
    archive:{run_id:'old-failed',uid,outcome:'failed'}};
  f.state.analysis=old;f.guide.inspectArchive('old-failed');f.render(cal);f.guide.renderResult(old,cal,uid);
  assert.equal(f.stageButton('Clamped output').children[0].textContent,'✓');
  assert.equal(f.el('wizard-trial-title').textContent,'Old partial measurement');
  assert.equal(f.el('wizard-interruption').hidden,false);
  assert.equal(f.calls.length,0);
});

test('an archive for another physical servo cannot inherit independent manual reports',()=>{
  const f=sourceFixture(),uid=f.device.uid;
  f.render({state:'idle',persisted_profile:{...f.record,manual_results:{fixed_output:{
    id:'fixed_output',uid,state:'recorded',trial_report:{rows:[[['0.47','']]]}}}}});
  const a={...f.record,uid:'another-servo',manual_result:{id:'fixed_output',uid,state:'recorded',trial_report:{rows:[[['0.47','']]]}},
    archive:{run_id:'foreign',uid:'another-servo',outcome:'recorded'}};
  f.guide.inspectArchive('foreign');f.guide.renderResult(a,{},null);
  assert.notEqual(f.stageButton('Clamped output').children[0].textContent,'✓');
  assert.equal(f.calls.length,0);
});

test('manual failure keeps its measured table and plots beside the separate failure message',()=>{
  const f=sourceFixture();
  const manual={id:'fixed_output',uid:f.device.uid,state:'failed',profile_generation:28,profile_body_crc32:123,
    fixture:{type:'clamped_output',output_guard_counts:2},facts:[['Output movement limit','2 counts']],
    plots:[{title:'Motor shaft displacement',series:[{x:[0,1],y:[0,.5]}]}],
    trial_report:{title:'Manual measurement',columns:['Travel'],rows:[[['0.59°','Settled']]],note:'Output moved 3 counts.'}};
  f.render({...f.record,state:'failed',final_phase:'fixed_output',message:'Output moved 3 counts.',manual_result:manual});
  f.selectStage('Clamped output');
  assert.equal(f.el('wizard-interruption').hidden,false);
  assert.equal(f.el('wizard-trials').hidden,false);
  assert.equal(f.guide.stagePlots([]).length,1);
});

test('both manual tests use one released Ready dialog containing only their fixture fields',async()=>{
  for (const [label,stage] of [['Clamped output','fixed_output'],['Lever + weight','lever_load']]) {
    const f=sourceFixture();f.selectStage(label);
    const pending=f.runTest();
    assert.equal(f.calls.length,1);assert.equal(f.calls[0].args.test_stage,stage);
    assert.equal(f.calls[0].args.release_supported,undefined);
    assert.equal(f.el('wizard-setup').hidden,true);assert.ok(!f.el('cal-setup-view').open);
    await f.complete();await pending;
    f.gate(stage,'prepare');assert.equal(f.el('source-stage-gate').open,true);
    assert.equal(f.el('source-gate-manual-fields').hidden,false);
    assert.equal(f.el('source-gate-fixture-fields').hidden,true);
    f.el('source-gate-ready').onclick();assert.equal(f.calls.length,1);
    f.el('source-gate-manual-supported').checked=true;
    f.el('source-gate-ready').onclick();assert.equal(f.calls.length,1);
    if(stage==='fixed_output') {
      assert.equal(f.el('source-gate-output-guard').value,'2');
      f.el('source-gate-output-guard').value='3';f.el('source-gate-clamped').checked=true;
    }
    else {f.el('source-gate-lever-mass').value='200';f.el('source-gate-lever-distance').value='111';}
    f.el('source-gate-ready').onclick();f.el('source-gate-ready').onclick();
    assert.equal(f.calls.length,2);assert.equal(f.calls[1].name,'calibrate_step');
    assert.equal(f.calls[1].args.release_supported,true);
    assert.equal(f.calls[1].args.fixture,stage==='fixed_output'?'clamped_output':'lever');
    assert.equal(f.calls[1].args.output_guard_counts,stage==='fixed_output'?3:undefined);
    await f.complete();
  }
});

test('holding confirmation selects a real bare fixture without invented mass and clears readiness on mode changes',async()=>{
  const f=sourceFixture();f.gate('lever_load','prepare');
  f.el('source-gate-manual-supported').checked=true;
  f.el('source-gate-holding-fixture').value='bare';f.el('source-gate-holding-fixture').onchange();
  assert.equal(f.el('source-gate-manual-supported').checked,false);
  assert.equal(f.el('source-gate-holding-mode').value,'baseline');
  assert.equal(f.el('source-gate-picture').hidden,true);
  assert.equal(f.el('source-gate-lever-mass-label').hidden,true);
  f.el('source-gate-holding-mode').value='velocity';f.el('source-gate-holding-mode').onchange();
  f.el('source-gate-ready').onclick();assert.equal(f.calls.length,0);
  f.el('source-gate-manual-supported').checked=true;f.el('source-gate-ready').onclick();
  const a=f.calls.at(-1).args;
  assert.equal(a.fixture,'bare');assert.equal(a.load_mass_g,0);assert.equal(a.lever_distance_mm,0);
  assert.equal(a.gain_confirmation_condition,'velocity');assert.equal(a.gain_confirmation,true);
  assert.equal(a.unloaded_confirmed,true);assert.equal(a.gain_study,true);
  await f.complete();
});

test('loaded gain comparison records the explicitly confirmed return arc',async()=>{
  const f=sourceFixture();f.gate('lever_load','prepare');
  f.el('source-gate-holding-mode').value='compare';f.el('source-gate-holding-mode').onchange();
  assert.equal(f.el('source-gate-return-label').hidden,false);
  f.el('source-gate-lever-mass').value='200';f.el('source-gate-lever-distance').value='150';
  f.el('source-gate-manual-supported').checked=true;
  f.el('source-gate-return-arc').value='190';f.el('source-gate-ready').onclick();assert.equal(f.calls.length,0);
  f.el('source-gate-return-arc').value='100';f.el('source-gate-ready').onclick();
  const a=f.calls.at(-1).args;
  assert.equal(a.fixture,'lever');assert.equal(a.gain_study,true);assert.equal(a.recenter_max_deg,100);
  assert.equal(a.load_mass_g,200);assert.equal(a.lever_distance_mm,150);
  await f.complete();
});

test('source control choices are explicit and final readback reports scope without claiming a loaded result',async()=>{
  const f=sourceFixture();f.selectStage('Returns');
  f.el('guided-inertia-margin').value='1.3';f.el('guided-outer-speed').value='4';f.el('guided-control-auto').checked=false;f.runTest();
  assert.deepEqual(JSON.parse(JSON.stringify(f.calls.at(-1).args.control_qualification)),{inertia_margin:1.3,outer_speed:4,automatic:false,speed_mode:'measured',position_span_deg:30,max_position_span_deg:120,maximum_pwm:1000});
  await f.complete();
  f.render({...f.record,final_control:{gains:{outer_speed:4,inertia:1.3046875,filter_speed:640},outer_coefficient:.0024,
    complementary_a:.0048,loaded_verification:'not_tested',qualification_scope:'Measured bare-shaft envelope only'}});
  f.selectStage('Readback');const facts=f.el('wizard-facts').children.map(n=>n.textContent).join(' ');
  assert.match(facts,/Saved inertia margin 1.3046875/);assert.match(facts,/Saved outer-loop response 4/);
  assert.match(facts,/Saved complementary coefficient 0.0048/);assert.match(facts,/Measured bare-shaft envelope only/);
  assert.match(facts,/Not part of this qualification/);assert.doesNotMatch(facts,/Loaded.*passed/i);
});

test('source PWM allowance is displayed in percent and submitted once in physical per-mille units',async()=>{
  const f=sourceFixture();f.selectStage('Returns');
  for (const invalid of ['', '-1', '0', '0.05', '100.1', '73.55', 'NaN']) {
    f.el('guided-maximum-pwm').value=invalid;f.runTest();assert.equal(f.calls.length,0);
    assert.match(f.el('guided-error').textContent,/Maximum PWM/);
  }
  f.el('guided-maximum-pwm').value='73.5';f.runTest();
  assert.equal(f.calls.length,1);assert.equal(f.calls[0].args.control_qualification.maximum_pwm,735);
  await f.complete();
  assert.match(page,/Maximum PWM \(%\)/);
  assert.match(page,/Maximum PWM is an upper allowance/);
});

test('qualified PWM display uses accepted envelope evidence, not the requested or transient cap',()=>{
  const f=sourceFixture(),facts=()=>f.el('wizard-facts').children.map(n=>n.textContent).join(' ');
  const record={...f.record,control_qualification:{maximum_pwm:1000},
    metrics:{effective_environment:{effective_pwm_max:700}},
    final_control:{envelope:{effective_pwm_max:500}}};
  f.render(record);f.selectStage('Returns');
  assert.match(facts(),/Requested PWM allowance 100\.0%/);
  assert.match(facts(),/Qualified PWM limit 50\.0%/);
  assert.doesNotMatch(facts(),/Qualified PWM limit (70|100)\.0%/);
  f.guide.renderResult({...record,archive:{uid:f.device.uid,run_id:f.record.run_id,outcome:'completed'}},{},f.device.uid);
  f.selectStage('Readback');assert.match(facts(),/Qualified PWM limit 50\.0%/);
  f.render({...record,final_control:undefined});f.selectStage('Returns');
  assert.match(facts(),/Requested PWM allowance 100\.0%/);assert.doesNotMatch(facts(),/Qualified PWM limit/);
});

test('adaptive qualification shows accepted measured points and boundaries without rejecting the saved stage',()=>{
  const f=sourceFixture(),envelope={attained_requested_speeds_deg_s:[.2,1,160],
    measured_speed_range_deg_s:[.176,157.432],tested_position_span_deg:61.115,
    boundaries:[{requested_speed_deg_s:240,kind:'travel',reason:'Reciprocal move exceeds the allowed travel.'}],
    full_physical_range_verified:false};
  const report={title:'Final dual-feedback qualification',columns:['Output hold','Assessment'],
    rows:[[['0.020 degrees','0.176 degrees limit'],['Passed','6-second hold']]],
    note:'Studio reference: 2 AS counts median error and span over 6 seconds.'};
  const record={...f.record,metrics:{source_control_qualification:{measurements:{envelope}}},
    final_control:{envelope},steps:f.record.steps.map(s=>s.id==='returns'?{...s,trial_report:report}:s)};
  const facts=()=>f.el('wizard-facts').children.map(n=>n.textContent).join(' ');
  f.render(record);f.selectStage('Returns');
  assert.match(facts(),/Accepted measured speeds \(magnitude\) 0\.176–157\.432 °\/s/);
  assert.match(facts(),/Qualified requested speeds 0\.200, 1\.000, 160\.000/);
  assert.match(facts(),/Measured position span 61\.115°/);
  assert.match(facts(),/Unqualified speed boundary 240\.000 °\/s requested.*allowed travel/);
  assert.match(facts(),/full physical range remains unverified/);
  assert.equal(f.stageButton('Returns').dataset.tone,'green');assert.equal(f.el('wizard-warnings').hidden,true);
  assert.match(f.el('wizard-trial-note').textContent,/2 AS counts.*6 seconds/);
  f.guide.renderResult({...record,archive:{uid:f.device.uid,run_id:f.record.run_id,outcome:'completed'}},{},f.device.uid);
  f.selectStage('Readback');assert.match(facts(),/0\.176–157\.432 °\/s/);
  assert.match(facts(),/240\.000 °\/s requested/);
  f.render(f.record);f.selectStage('Returns');assert.doesNotMatch(facts(),/Accepted measured speeds|Unqualified speed boundary|Measured position span/);
  const options=page.slice(page.indexOf('<fieldset id="guided-source-control"'),page.indexOf('</fieldset>',page.indexOf('<fieldset id="guided-source-control"')));
  assert.match(options,/at most eight requested speeds/);assert.match(options,/up to 120°/);
  assert.doesNotMatch(options,/5, 20 and 50/);
});

test('source range displays recorded burst speeds and independent encoder travel without a full-range claim',()=>{
  const f=sourceFixture(),motion={device_seconds:.156,samples:17,tail_motor_speed_deg_s:-231.4,
    tail_output_speed_deg_s:-230.8,motor_travel_deg:-30.25,output_travel_deg:-30.1,
    tail_p10_p90_span_deg_s:8.2,physical_pwm_peak:293};
  const record={...f.record,metrics:{source_range:{full_speed_range_qualified:false,trials:[
    {level:300,sign:-1,repeat:2,stop_reason:'requested_duration',motion},
    {level:20,sign:1,repeat:0,complete:false}]}}};
  f.render(record);f.selectStage('PWM range');
  const content=node=>[node.textContent || '',...(node.children || []).map(content)].join(' ');
  const table=content(f.el('wizard-trial-body'));
  assert.equal(f.el('wizard-trial-body').children.length,1);
  assert.match(table,/300 \/ 1023.*− direction.*repetition 3/);
  assert.match(table,/0\.156 s.*17 paired receipts/);
  assert.match(table,/Motor -231\.400 °\/s.*Output -230\.800 °\/s/);
  assert.match(table,/Motor -30\.250 °.*Output -30\.100 °/);
  assert.match(f.el('wizard-trial-note').textContent,/not a sustainable maximum/);
  assert.match(f.el('wizard-trial-note').textContent,/full speed range is not qualified/);
  f.guide.renderResult({...record,archive:{uid:f.device.uid,run_id:f.record.run_id,outcome:'completed'}},{},f.device.uid);
  f.selectStage('PWM range');assert.equal(content(f.el('wizard-trial-body')),table);
});

test('a fresh source sequence sends bounded defaults and a skipped optional map does not become the next step again',async()=>{
  const f=sourceFixture();f.record.steps.forEach(s=>s.state='pending');f.render(f.record);f.selectStage('Preflight');
  f.start();assert.equal(f.calls.at(-1).name,'calibrate');
  assert.deepEqual(JSON.parse(JSON.stringify(f.calls.at(-1).args.control_qualification)),
    {inertia_margin:2,outer_speed:2,automatic:true,speed_mode:'measured',position_span_deg:30,max_position_span_deg:120,maximum_pwm:1000});
  assert.equal(f.calls.at(-1).args.fixture,undefined);await f.complete();
  f.record.steps.forEach(s=>s.state=s.id==='output_map'?'skipped':'completed');f.render(f.record);f.selectStage('Lever + weight');
  assert.equal(f.el('guided-open').disabled,true);assert.match(f.el('wizard-start-note').textContent,/Output map was skipped/);
  assert.notEqual(f.stageButton('Output map').dataset.tone,'green');
});

test('source theory remains inside collapsed evidence and separates recorded timing from generic diagrams',()=>{
  const f=fixture(),method='servoproject_7a80c914_sts_banks_v1';
  const order=['preflight','encoders','range','drive','controller','rotor','returns','verify'];
  f.device.source_calibration={sequence:order};
  const record={method,uid:f.device.uid,guided:true,run_id:'theory-run',state:'completed',sequence:order,
    steps:order.map(id=>({id,state:'completed'})),metrics:{source_model:{generator:{control_period_s:.0008},
      cadence:{selected_period_s:.012,mean_device_period_s:.0127}},source_range:{minimum_pwm:55,maximum_pwm:160}}};
  f.render(record);f.selectStage('Motor model');
  assert.match(page,/<details id="wizard-stage-details">[\s\S]*?<div id="wizard-theory" hidden>/);
  assert.equal(Boolean(f.el('wizard-stage-details').open),false);
  assert.equal(f.el('wizard-theory').hidden,false);
  const description=()=>f.el('wizard-theory-text').children.map(p=>p.textContent).join(' ');
  assert.match(description(),/explicit experiment setting, not an automatically measured optimum/);
  assert.match(description(),/Model\/control cycle time is the MCU controller period/);
  assert.match(description(),/lower PWM bound comes from the range measurement/);
  assert.equal(f.el('wizard-theory-image').src,'/assets/servoproject/cascade-control-loop.png');
  assert.equal(f.el('wizard-theory-open').href,f.el('wizard-theory-image').src);
  assert.match(f.el('wizard-theory-image').alt,/Kalman observer/);
  assert.match(f.el('wizard-theory-source').href,/7a80c914.*Theory.md#system-identification/);
  const facts=()=>f.el('wizard-facts').children.map(n=>n.textContent).join(' ');
  assert.match(facts(),/Recorded model\/control period 0.800 ms/);
  assert.match(facts(),/Selected capture period 12.000 ms/);
  assert.match(facts(),/Measured mean capture period 12.700 ms/);
  assert.match(facts(),/55 to 160 \/ 1023/);
  assert.doesNotMatch(facts(),/0.600 ms|10.000 ms|40 to 120/);
  f.guide.renderResult({...record,archive:{uid:f.device.uid,run_id:record.run_id,outcome:'completed'}},{},f.device.uid);
  f.selectStage('Motor model');
  assert.match(facts(),/Recorded model\/control period 0.800 ms/);
  assert.match(facts(),/Measured mean capture period 12.700 ms/);
  assert.match(facts(),/55 to 160 \/ 1023/);
  f.selectStage('Gains');
  assert.equal(f.el('wizard-theory-image').src,'/assets/servoproject/full-control-loop.png');
  assert.match(description(),/does not measure the payload or prove stability/);
  f.selectStage('Encoders');assert.match(description(),/disables ongoing position correction from the output encoder/);
  f.selectStage('Output map');assert.match(description(),/under constant clockwise torque, then under constant counterclockwise torque/);
  f.selectStage('Rotor map');assert.equal(f.el('wizard-theory-figure').hidden,true);
  f.selectStage('Readback');assert.equal(f.el('wizard-theory').hidden,true);
  record.metrics={};f.render(record);f.selectStage('Motor model');
  assert.doesNotMatch(facts(),/capture period|Recorded PWM bounds/);
  f.device.source_calibration=null;f.render({...record,method:undefined});f.selectStage('Motor model');
  assert.equal(f.el('wizard-theory').hidden,true);
});

test('source plot artifacts are fetched once outside API and cached for their stage',async()=>{
  for (const [stage,label] of [['drive','Motor model'],['returns','Returns']]) {
  const pending=[];
  const {device,render,selectStage,guide,calls,el}=fixture(new Map([['sts-key','local-key']]),false,
    (url,options)=>new Promise(resolve=>pending.push({url,options,resolve})));
  device.uid='a'.repeat(24);
  const ref={kind:'source_plot_artifact',schema:1,id:'c'.repeat(64),uid:device.uid,run_id:'b'.repeat(32),stage,plot_count:1};
  const snapshot={uid:device.uid,run_id:ref.run_id,guided:true,state:'completed',current_stage:stage,
    steps:[{id:stage,state:'completed',plot_artifact:ref}]};
  render(snapshot);selectStage(label);
  assert.equal(pending.length,1);
  assert.equal(pending[0].url,'/calibration-plots/'+ref.id);
  assert.equal(pending[0].options.headers['X-Studio-Key'],'local-key');
  assert.equal(el('wizard-plot-status').hidden,false);
  pending[0].resolve({ok:true,json:async()=>({schema:1,uid:ref.uid,run_id:ref.run_id,stage,
    plots:[{title:'Source response',series:[{name:'Measured',x:[0],y:[2]}]}]})});
  await new Promise(setImmediate);
  assert.equal(guide.stagePlots([],true)[0].title,'Source response');
  assert.equal(guide.stagePlots([],true)[0].artifact_id,ref.id);
  render(snapshot);selectStage(label);
  assert.equal(pending.length,1);assert.equal(calls.length,0);
  assert.equal(el('wizard-plot-status').hidden,true);
  }
});

test('late or foreign plot replies cannot repaint another selected test or run',async()=>{
  const pending=[];
  const {device,render,selectStage,guide,el,calls}=fixture(new Map(),false,
    ()=>new Promise(resolve=>pending.push(resolve)));
  device.uid='a'.repeat(24);
  const ref={kind:'source_plot_artifact',schema:1,id:'c'.repeat(64),uid:device.uid,run_id:'b'.repeat(32),stage:'drive',plot_count:1};
  const snapshot={uid:device.uid,run_id:ref.run_id,guided:true,state:'completed',current_stage:'drive',steps:[
    {id:'drive',state:'completed',plot_artifact:ref},{id:'rotor',state:'completed'}]};
  render(snapshot);selectStage('Motor model');selectStage('Rotor map');
  pending[0]({ok:true,json:async()=>({schema:1,uid:ref.uid,run_id:ref.run_id,stage:'drive',plots:[{title:'Old response',series:[]}]})});
  await new Promise(setImmediate);
  assert.equal(guide.stagePlots([],true).length,0);
  selectStage('Motor model');assert.equal(pending.length,2);
  pending[1]({ok:true,json:async()=>({schema:1,uid:ref.uid,run_id:'d'.repeat(32),stage:'drive',plots:[]})});
  await new Promise(setImmediate);
  assert.equal(guide.stagePlots([],true).length,0);
  assert.match(el('wizard-plot-status').textContent,/do not match/);
  render(snapshot);assert.equal(pending.length,2);assert.equal(calls.length,0);
});

test('restarting a source stage hides its old table and plots while keeping preceding results',async()=>{
  const pending=[],f=fixture(new Map(),false,()=>new Promise(resolve=>pending.push(resolve)));
  f.device.uid='a'.repeat(24);
  const oldRun='b'.repeat(32),newRun='d'.repeat(32),report={title:'Measured returns',columns:['Result'],rows:[[['Old result','']]]};
  const ref={kind:'source_plot_artifact',schema:1,id:'c'.repeat(64),uid:f.device.uid,run_id:oldRun,stage:'returns',plot_count:1};
  const record={method:'servoproject_7a80c914_sts_banks_v1',uid:f.device.uid,run_id:oldRun,guided:true,
    state:'completed',current_stage:'returns',steps:[
      {id:'drive',state:'completed',source_run:oldRun,trial_report:report},
      {id:'returns',state:'completed',trial_report:report,plot_artifact:ref}]};
  f.render(record);f.selectStage('Returns');
  pending[0]({ok:true,json:async()=>({schema:1,uid:ref.uid,run_id:oldRun,stage:'returns',plots:[{title:'Old graph',series:[]}]})});
  await new Promise(setImmediate);
  assert.equal(f.el('wizard-trials').hidden,false);assert.equal(f.guide.stagePlots([],true).length,1);
  const running={...record,run_id:newRun,state:'running',progress:null,
    steps:record.steps.map(s=>s.id==='returns'?{...s,state:'running'}:s)};
  f.render(running,true);f.selectStage('Returns');
  assert.equal(f.el('wizard-trials').hidden,true);assert.equal(f.guide.stagePlots([],true).length,0);
  assert.equal(pending.length,1);assert.equal(f.stageButton('Motor model').dataset.tone,'green');
  f.selectStage('Motor model');assert.equal(f.el('wizard-trials').hidden,false);
  const fresh={...running,steps:running.steps.map(s=>s.id==='returns'?{
    id:s.id,state:'running',source_run:newRun,completed_moves:1,trial_report:{...report,rows:[[['New result','']]]}}:s)};
  f.render(fresh,true);f.selectStage('Returns');
  assert.equal(f.el('wizard-trials').hidden,false);
  const text=node=>[node.textContent || '',...(node.children || []).map(text)].join(' ');
  assert.match(text(f.el('wizard-trial-body')),/New result/);
  assert.doesNotMatch(text(f.el('wizard-trial-body')),/Old result/);
  assert.match(text(f.stageButton('Returns')),/Running · 1 move/);
  assert.equal(f.guide.stagePlots([],true).length,0);
});

test('whole stage starts collapsed and remembers each stage choice across polling and navigation',()=>{
  const {render,selectStage,el}=fixture();
  const cal={run_id:'compact',uid:'physical-unit',guided:true,state:'completed',current_stage:'rotor',steps:[
    {id:'range',state:'retained',detail:'The existing range was retained after the recorded checks.'},
    {id:'rotor',state:'retained',detail:'The original map was retained because the candidate did not improve both directions.'}]};
  render(cal);selectStage('Rotor map');
  assert.equal(el('wizard-stage-details').open,false);
  assert.equal(el('wizard-stage-result').hidden,false);
  assert.match(el('wizard-stage-result').textContent,/did not improve both directions/);
  el('wizard-stage-details').open=true;
  render(cal);
  assert.equal(el('wizard-stage-details').open,true);
  selectStage('PWM range');
  assert.equal(el('wizard-stage-details').open,false);
  assert.match(el('wizard-stage-result').textContent,/existing range was retained/);
  selectStage('Rotor map');
  assert.equal(el('wizard-stage-details').open,true);
  el('wizard-stage-details').open=false;
  selectStage('PWM range');selectStage('Rotor map');
  assert.equal(el('wizard-stage-details').open,false);
  render({...cal,run_id:'new-run'});
  assert.equal(el('wizard-stage-details').open,false);
});

test('only the executing stage tile shows its measured percentage, without inventing preparation progress',()=>{
  const {render,stageButton}=fixture();
  for (const [fraction,expected] of [[0,'Running 0%'],[.436,'Running 44%'],[1.2,'Running 100%'],[undefined,'Running']]) {
    render({run_id:'percent',guided:true,state:'running',current_stage:'rotor',steps:[
      {id:'range',state:'retained',fraction:1}, {id:'rotor',state:'running',fraction}]},true);
    assert.equal(stageButton('Rotor map').children[2].textContent,expected);
    assert.doesNotMatch(stageButton('PWM range').children[2].textContent,/%/);
  }
  render({run_id:'preparing',guided:true,state:'running',test_stage:'rotor',local_stage:'rotor',
    internal_check:'preflight',current_stage:'rotor',steps:[{id:'rotor',state:'running',fraction:.5}]},true);
  assert.doesNotMatch(stageButton('Rotor map').children[2].textContent,/%/);
});

test('source progress belongs only to the currently executing tile even while inspecting another stage',()=>{
  const f=sourceFixture();
  const record={...f.record,state:'running',current_stage:'range',progress:.43,
    steps:f.record.steps.map(s=>({...s,state:s.id==='range'?'running':s.id==='preflight'?'completed':'pending'}))};
  for (const [progress,expected] of [[.43,'Running 43%'],[0,'Running 0%'],[undefined,'Running']]) {
    f.render({...record,progress},true);f.selectStage('Preflight');
    assert.equal(f.stageButton('PWM range').children[2].textContent,expected);
    assert.doesNotMatch(f.stageButton('Preflight').children[2].textContent,/%/);
    assert.doesNotMatch(f.stageButton('Motor model').children[2].textContent,/%/);
  }
  f.render({...record,state:'failed'},false);
  assert.doesNotMatch(f.stageButton('PWM range').children[2].textContent,/%/);
});

test('successful retries remain in recorded data without cluttering the interface',()=>{
  const {render,el,stageButton,selectStage}=fixture();
  const warnings=[{reason:'The approach stalled.',recovery:'A new approach with verified trial gains passed.'}];
  const pre={id:'preflight',label:'Verify device',state:'completed',tasks:preflightChecks,warnings};
  const enc={id:'encoders',label:'Check the encoders',state:'running'};
  const cal={guided:true,run_id:'sample',current_stage:'encoders',steps:[pre,enc]};
  render(cal,true);
  const circle=stageButton('Preflight');
  selectStage('Preflight');
  assert.equal(circle.dataset.tone,'green');
  assert.match(circle.children[2].textContent,/complete/i);
  assert.equal(el('wizard-warnings').hidden,true);
  assert.equal(el('wizard-warning-list').children.length,0);
  assert.equal(pre.warnings[0].recovery,warnings[0].recovery);
  for (const state of ['failed','rejected']) {
    render({...cal,steps:[{...pre,state,retry:true},enc]},true);
    assert.equal(circle.dataset.tone,'red');
    assert.equal(circle.children[0].textContent,'×');
    assert.match(el('wizard-inspected').textContent,/Rejected/i);
  }
  selectStage('Encoders');
  assert.equal(el('wizard-warnings').hidden,true);
});

test('a stored map can pass with a quantified drive effort warning',()=>{
  const {render,el,stageButton,selectStage}=fixture();
  const warning={side:'above',metric:'return_rms',reason:'At 356°, the map used 3.06% and 2.79% RMS PWM; the limit was 12%.'};
  const step={id:'output_map',state:'verified',warnings:[warning],tasks:verifiedChecks('travel','returns','decision')};
  render({guided:true,state:'completed',run_id:'recorded-map',uid:'physical-unit',current_stage:'verify',steps:[step]},false);
  selectStage('Output map');
  assert.equal(stageButton('Output map').dataset.tone,'green');
  assert.match(el('wizard-inspected').textContent,/Complete/i);
  assert.equal(el('wizard-warnings').hidden,false);
  assert.equal(el('wizard-warning-title').textContent,'Warnings');
  const row=el('wizard-warning-list').children[0];
  assert.equal(row.children[0].textContent,warning.reason);
  assert.equal(row.children.length,1);
});

test('measured settings are visible in the selected card and clear when inspecting another stage',()=>{
  const {render,el,selectStage}=fixture();
  const report={title:'Settings compared on the servo',columns:['Setting','From below','From above'],
    rows:[[['6 / 24 / 5','Kept'],['2/2 settled','154 ms minimum'],['2/2 settled','161 ms minimum']]]};
  render({guided:true,run_id:'trial',current_stage:'rotor',steps:[
    {id:'controller',label:'Controller settings',state:'retained',trial_report:report},
    {id:'rotor',label:'Rotor map',state:'running'}]},true);
  selectStage('Gains');
  assert.equal(el('wizard-trials').hidden,false);
  assert.equal(el('wizard-trial-head').children[0].children[1].textContent,'From below');
  const row=el('wizard-trial-body').children[0].children;
  assert.equal(row[0].children[0].textContent,'6 / 24 / 5');
  assert.equal(row[1].children[1].textContent,'154 ms minimum');
  selectStage('Rotor map');
  assert.equal(el('wizard-trials').hidden,true);
});

test('the entire stage body shares one disclosure with Run and graphs outside, including older recordings', () => {
  const {el,guide,selectStage,calls}=fixture();
  const parents=new Map(),stack=[],voids=new Set(['input','br','hr','img','meta','link']);
  for(const match of page.matchAll(/<(\/?)([a-z][a-z\d]*)\b([^>]*)>/gi)){
    const [,close,tag,attributes]=match;
    if(close){
      const index=stack.findLastIndex(n=>n.tag===tag);
      if(index>=0)stack.length=index;
    } else {
      const id=attributes.match(/\bid="([^"]+)"/)?.[1];
      if(id)parents.set(id,stack.map(n=>n.id).filter(Boolean));
      if(!voids.has(tag) && !attributes.endsWith('/'))stack.push({tag,id});
    }
  }
  assert.match(page,/<details id="wizard-stage-details">\s*<summary[^>]*><h2 id="wizard-inspected"><\/h2><\/summary>/);
  for(const id of ['wizard-explanation','wizard-tasks','wizard-stage-result','wizard-trials','wizard-warning-list','wizard-measurements','wizard-facts'])
    assert.ok(parents.get(id).includes('wizard-stage-details'),id+' belongs to the unified stage body');
  for(const id of ['wizard-rerun','wizard-setup','wizard-run-reason','wizard-follow','stop-run','guided-error','wizard-operator','wizard-step-action','wizard-interruption','analysis-plots','live-plots'])
    assert.ok(!parents.get(id).includes('wizard-stage-details'),id+' stays available outside the collapsed body');
  assert.doesNotMatch(page,/id="wizard-description"|Description and checks/);
  assert.match(page,/<button[^>]*id="wizard-rerun"[^>]*aria-label="Run this test only"/);
  assert.match(page,/<div class="wizard-toolbar"[^>]*>[\s\S]*?id="stop-run"[^>]*>[^<]*<\/button>\s*<span id="guided-time"/);
  assert.equal((page.match(/id="guided-time"/g)||[]).length,1);
  selectStage('Encoders');
  const paragraph=el('wizard-explanation');
  const expected=paragraph.textContent;
  assert.match(expected,/at rest.*each way.*change in direction.*Remove the lever and load/i);
  guide.renderResult({guided:true,archive:{run_id:'historic',uid:'physical-unit'},
    steps:[{id:'encoders',label:'Encoders',state:'verified',what:'Old purpose',
      why:'Old reason',how:'Old procedure',operator:'Old operator instruction'}]}, {},'physical-unit');
  assert.equal(paragraph.textContent,expected);
  assert.equal(paragraph.children.length,0);
  assert.equal(calls.length,0);
});

test('step circles inspect local evidence without motion and keep the selected stage until Follow', () => {
  const {el,stageButton,render,guide,calls}=fixture();
  const steps=[
    {id:'preflight',short:'Preflight',label:'Verify device',state:'completed',tasks:preflightChecks,fraction:1,criterion:'UID matches.',detail:'UID verified.'},
    {id:'range',short:'PWM range',label:'Measure PWM',state:'running',fraction:.25,criterion:'Signed movement.'},
    {id:'drive',short:'Motor',label:'Motor model',state:'pending',fraction:0}];
  const cal={guided:true,run_id:'bench-test',current_stage:'range',stage_progress:.25,progress:.2,steps};
  render(cal,true);
  assert.equal(el('wizard-inspected').textContent,'Measure PWM · Running');
  assert.equal(stageButton('PWM range').children[2].textContent,'Running 25%');
  assert.match(stageButton('PWM range')['aria-label'],/Running 25%/);
  const circle=stageButton('Preflight');
  circle.onclick();
  const details=el('wizard-facts').children.map(n=>n.textContent).join(' ');
  assert.match(details,/UID matches/);
  assert.equal(el('wizard-stage-result').textContent,'UID verified.');
  assert.doesNotMatch(page,/id="wizard-(?:actual|criterion|launch-plan)"/);
  assert.doesNotMatch(el('wizard-explanation').textContent,/release torque|remove the lever/i);
  assert.equal(calls.length,0);
  steps[1].state='completed'; steps[2].state='running';
  render({...cal,current_stage:'drive',stage_progress:.2,progress:.4},true);
  assert.equal(stageButton('Preflight'),circle);
  assert.equal(guide.inspectedStage(),'preflight');
  assert.equal(guide.stagePlots([{title:'Motor motion'}],true).length,0);
  el('wizard-follow').onclick();
  assert.equal(guide.inspectedStage(),'drive');
  assert.equal(guide.stagePlots([{title:'Motor motion'}],true).length,1);
  assert.equal(calls.length,0);
});

test('stage buttons survive full runs, focused tests, and archived snapshots',()=>{
  const {el,guide,render,stageButton,selectStage,calls}=fixture();
  const names=['Preflight','Encoders','Hysteresis','PWM range','Motor model','Gains',
    'Observer','Feedforward','Rotor map','Output map','Backlash','Fixed output','Returns','Readback'];
  const rail=el('wizard-rail');
  const original=names.map(stageButton);
  function checkRail() {
    const tests=rail.children.flatMap(group=>group.children[1].children);
    assert.deepEqual(tests.map(item=>item.children[0].children[1].textContent),names);
    for (const [index,button] of original.entries()) assert.equal(tests[index].children[0],button);
  }
  checkRail();
  const pre={id:'preflight',short:'PREFLIGHT',label:'Check limits',state:'completed',tasks:preflightChecks};
  const enc={id:'encoders',short:'Older short name',label:'Check both sensors',state:'running'};
  const waiting={id:'verify',short:'Verify later',label:'Read saved settings',state:'pending'};
  render({guided:true,run_id:'full',current_stage:'encoders',steps:[pre,enc,waiting]},true);
  checkRail();
  assert.equal(stageButton('Preflight').dataset.tone,'green');
  assert.equal(stageButton('Encoders')['aria-current'],'step');
  assert.match(stageButton('Readback').children[2].textContent,/not run/i);
  assert.match(stageButton('Fixed output').children[2].textContent,/not run|outside/i);
  render({guided:true,test_stage:'rotor',run_id:'one-test',current_stage:'rotor',
    steps:[pre,{id:'rotor',label:'Rotor map',state:'running'},waiting]},true);
  checkRail();
  assert.equal(stageButton('Rotor map')['aria-current'],'step');
  assert.match(stageButton('Gains').children[2].textContent,/not run|outside/i);
  render({guided:true,test_stage:'rotor',state:'stopped',uid:'physical-unit',run_id:'one-test',current_stage:'rotor',
    steps:[pre,{id:'rotor',label:'Rotor map',state:'stopped'},waiting]},false);
  guide.renderResult({guided:true,archive:{run_id:'one-test',uid:'physical-unit',outcome:'stopped'},
    steps:[pre,{id:'compare',label:'Compare matched returns',state:'running'},waiting]}, {},'physical-unit');
  checkRail();
  assert.ok(original.every(button=>button['aria-current']!=='step' && button.children[2].textContent!=='Running'));
  selectStage('Rotor map');
  assert.ok(el('wizard-tasks').children.some(row=>row.children[1].textContent==='Compare active and candidate maps'));
  assert.equal(calls.length,0);
});

test('the rail follows operations without a separate transition message',()=>{
  const {el,guide,render,stageButton,selectStage,calls}=fixture();
  assert.doesNotMatch(page,/id="wizard-transition"/);
  const pre={id:'preflight',label:'Servo checks',state:'running',tasks:preflightChecks};
  const enc={id:'encoders',label:'Sensor test',state:'pending',tasks:encoderChecks};
  const read={id:'verify',label:'Final checks',state:'pending'};
  const run={guided:true,uid:'physical-unit',run_id:'first',state:'running',current_stage:'preflight',steps:[pre,enc,read]};
  render(run,true);
  const next={...run,current_stage:'encoders',steps:[{...pre,state:'completed'},{...enc,state:'running'},read]};
  render(next,true);
  selectStage('PWM range');
  render({...next,stage_progress:.44},true);
  assert.equal(guide.inspectedStage(),'range');
  assert.equal(stageButton('Encoders')['aria-current'],'step');
  render({...next,current_stage:'verify',steps:[{...pre,state:'completed'},{...enc,state:'completed'},{...read,state:'running'}]},true);
  const finished={...run,state:'completed',current_stage:'verify',
    steps:[{...pre,state:'completed'},{...enc,state:'completed'},{...read,state:'verified'}]};
  render(finished,false);
  render({...run,run_id:'second'},true);
  assert.equal(guide.inspectedStage(),'preflight');
  render({...run,run_id:'second',state:'stopped',steps:[{...pre,state:'stopped'},enc,read]},false);
  guide.renderResult({guided:true,archive:{run_id:'saved',uid:'physical-unit',outcome:'stopped'},
    steps:[{...pre,state:'completed'},{...enc,state:'running'},read]}, {},'physical-unit');
  assert.equal(el('wizard-interruption').hidden,false);
  assert.equal(calls.length,0);
});

test('independent runs do not import results from another chain or physical servo',()=>{
  const {el,device,guide,render,stageButton,selectStage,calls}=fixture();
  const outcome=(id,runId,state)=>({guided:true,test_stage:id,state:state==='failed'?'failed':'completed',
    uid:device.uid,run_id:runId,current_stage:id,
    steps:[{id:'preflight',label:'Servo identity',state:'completed'},
      {id,label:id,state,tasks:id==='encoders'?encoderChecks:{}},{id:'verify',label:'Profile readback',state:'verified'}]});
  const encoders=outcome('encoders','encoder-test','completed');
  const rotor={...outcome('rotor','rotor-test','running'),state:'running',current_stage:'rotor'};
  render(encoders,false);render(rotor,true);
  const encoded=stageButton('Encoders');
  assert.equal(encoded.dataset.tone,'gray');
  selectStage('Encoders');
  assert.equal(el('wizard-previous').textContent,'');
  assert.equal(stageButton('Rotor map')['aria-current'],'step');
  assert.match(stageButton('Gains').children[2].textContent,/not run|outside/i);

  const recorded={guided:true,archive:{uid:device.uid,run_id:'rotor-test',outcome:'completed'},
    test_stage:'rotor',steps:outcome('rotor','rotor-test','retained').steps};
  render(outcome('rotor','rotor-test','retained'),false);
  guide.inspectArchive(recorded.archive.run_id);
  guide.renderResult(recorded,{},device.uid);
  assert.match(stageButton('Encoders').children[2].textContent,/previous|not run|outside/i);
  assert.notEqual(stageButton('Encoders').dataset.tone,'green');

  const failed=outcome('encoders','repeat-encoders','failed');
  render({...failed,state:'running',steps:[{id:'encoders',label:'Encoders',state:'running'}]},true);
  render(failed,false);render({...rotor,run_id:'fresh-rotor'},true);
  assert.equal(stageButton('Encoders').dataset.tone,'gray');
  selectStage('Encoders');
  assert.equal(el('wizard-previous').textContent,'');
  const old={guided:true,test_stage:'encoders',archive:{uid:device.uid,run_id:'encoder-test',outcome:'completed',completed_at:'2026-01-01T15:00:00Z'},steps:encoders.steps};
  render(outcome('rotor','fresh-rotor','retained'),false);
  guide.inspectArchive(old.archive.run_id);
  guide.renderResult(old,{},device.uid);
  assert.equal(stageButton('Encoders').dataset.tone,'green');
  render({...rotor,run_id:'another-rotor'},true);
  assert.equal(stageButton('Encoders').dataset.tone,'gray');

  device.uid='second-physical-unit';
  render({...rotor,uid:device.uid,run_id:'unit-two'},true);
  assert.match(stageButton('Encoders').children[2].textContent,/previous|not run|outside/i);
  assert.equal(calls.length,0);
});

test('restored archive history uses the latest measured result per stage and physical UID',()=>{
  const {guide,device,stageButton,selectStage,el}=fixture();
  const rec=(run,uid,hour,results)=>({run_id:run,uid,completed_at:'2026-01-01T'+hour+':00:00Z',stage_results:results});
  const earlier=rec('earlier',device.uid,'08',{encoders:{state:'verified'},rotor:{state:'completed'}});
  const later=rec('later',device.uid,'10',{rotor:{state:'failed',detail:'Rotor test failed.'}});
  const foreign=rec('foreign','another-servo','12',{rotor:{state:'completed'}});
  guide.loadHistory(device.uid,[foreign,later,earlier]);
  assert.equal(stageButton('Encoders').dataset.tone,'gray');
  selectStage('Encoders');
  assert.equal(el('wizard-previous').textContent,'');
  assert.equal(stageButton('Rotor map').dataset.tone,'gray');
  guide.loadHistory(device.uid,[earlier]);
  selectStage('Rotor map');
  assert.equal(el('wizard-previous').textContent,'');
});

test('a previous rotor result cannot mark a pending or blocked rotor step as passed',()=>{
  const {guide,device,render,stageButton}=fixture();
  guide.loadHistory(device.uid,[{run_id:'old',uid:device.uid,completed_at:'2026-01-01T10:00:00Z',
    stage_results:{rotor:{state:'completed'}}}]);
  const run={guided:true,uid:device.uid,run_id:'new',current_stage:'drive',state:'running',
    steps:[{id:'drive',state:'running'},{id:'rotor',state:'pending'}]};
  render(run,true);
  assert.notEqual(stageButton('Rotor map').dataset.tone,'green');
  render({...run,state:'rejected',steps:[{id:'drive',state:'rejected',detail:'Validation failed.'},
    {id:'rotor',state:'not_run',detail:'Stopped at Motor model. Validation failed.'}]},false);
  assert.match(stageButton('Rotor map').children[2].textContent,/not run/i);
});

test('all stages keep their rail mark and operation list scoped to the displayed run',()=>{
  const stages=[
    ['preflight','Preflight',['identity','range','guard']],['encoders','Encoders',['motor','output','moves']],
    ['output_filter','Hysteresis',['baseline','decision']],['range','PWM range',['positive','negative','interval']],
    ['drive','Motor model',['record','fit','holdout']],['controller','Gains',['candidate','compare','stored']],
    ...[['observer','Observer'],['trajectory_feedforward','Feedforward'],['backlash','Backlash']].map(([id,name])=>[id,name,['fit','holdout','compare','stored']]),
    ['rotor','Rotor map',['capture','coverage','compare','stored']],['output_map','Output map',['travel','returns','decision']],
    ['fixed_output','Fixed output',['rest','10','20','30','40']],['returns','Returns',['1','2','3']],
    ['verify','Readback',['profile','torque','lock','alarm']]
  ];
  for (const [id,label,keys] of stages) {
    const {el,guide,device,render,stageButton,selectStage,calls}=fixture();
    const old={id,state:'verified',tasks:verifiedChecks(...keys)};
    const other=id==='drive'?'rotor':'drive';
    guide.loadHistory(device.uid,[{uid:device.uid,run_id:'previous',completed_at:'2026-01-01T10:00:00Z',
      stage_results:{[id]:{state:'verified'}}}]);
    const active={guided:true,test_stage:other,uid:device.uid,run_id:'current',state:'running',current_stage:other,
      steps:[{id:other,state:'running'}]};
    render(active,true);
    selectStage(label);
    const status=()=>stageButton(label).children[2].textContent;
    const tasks=()=>el('wizard-tasks').children;
    function gray() {
      assert.equal(stageButton(label).dataset.tone,'gray',label);
      assert.ok(tasks().length>0,label);
      assert.ok(tasks().every(row=>row.dataset.tone==='gray'),label+' operation states');
    }
    assert.equal(status(),'Not run',label);
    assert.equal(stageButton(label).dataset.tone,'gray');
    assert.ok(tasks().every(row=>row.dataset.tone==='gray'));
    assert.equal(el('wizard-previous').textContent,'');
    for (const state of ['pending','not_run']) {
      render({...active,steps:[{id:other,state:'running'},{...old,state}]},true);
      selectStage(label);
      assert.equal(status(),'Not run',label);
      assert.equal(stageButton(label).dataset.tone,'gray');
    }
    render({...active,state:'stopped'},false);
    function archive(runId,steps) {
      const archive={uid:device.uid,run_id:runId,outcome:'completed'};
      guide.inspectArchive(runId);guide.renderResult({guided:true,archive,steps},{},device.uid);
      selectStage(label);
    }
    archive('excluded',[{id:other,state:'completed'}]);
    assert.equal(status(),'Not run',label);
    assert.equal(el('wizard-previous').textContent,'',label);
    gray();
    archive('unproven',[{id,state:'completed'}]);
    assert.equal(status(),'Not run',label);
    gray();
    archive('measured',[old]);
    assert.equal(stageButton(label).dataset.tone,'green',label);
    assert.equal(tasks().filter(row=>row.dataset.tone==='green').length,keys.length,label);
    assert.equal(calls.length,0);
  }
});

test('an interruption readback shows the released servo without passing final verification',()=>{
  const {el,guide,device,stageButton,selectStage,calls}=fixture();
  const receipt={generation:7,map_percent:75,torque:0,lock:1,alarm:0};
  function open(id,outcome,readback,phase) {
    const archive={uid:device.uid,run_id:id,stage:'drive',outcome};
    guide.inspectArchive(id);
    guide.renderResult({archive,final_phase:phase,summary:{decision:'Recording ended.'},
      individual_metrics:{device_readback:readback}}, {},device.uid);
    selectStage('Readback');
  }
  open('cleanup','failed',{...receipt,purpose:'after_interruption'},'drive');
  assert.equal(stageButton('Readback').children[2].textContent,'Not run');
  assert.ok(el('wizard-tasks').children.every(row=>row.dataset.tone==='gray'));
  assert.match(el('guided-profile').textContent,/read after interruption.*torque released/i);
  open('final','completed',{...receipt,purpose:'final'},'verify');
  assert.equal(stageButton('Readback').dataset.tone,'green');
  assert.ok(el('wizard-tasks').children.every(row=>row.dataset.tone==='green'));
  open('partial','completed',{generation:7,purpose:'final'},'verify');
  assert.equal(stageButton('Readback').children[2].textContent,'Rejected');
  assert.equal(el('wizard-tasks').children.filter(row=>row.dataset.tone==='green').length,1);
  assert.equal(calls.length,0);
});

test('a rejected motor model exposes the failing PWM band and recovery even when another stage is pinned',()=>{
  const {calls,el,guide,render,selectStage}=fixture();
  const stages=[{id:'preflight',label:'Servo checks',state:'completed'},
    {id:'drive',label:'Measure motor speed',state:'running'},{id:'verify',label:'Read final profile',state:'pending'}];
  const run={guided:true,uid:'physical-unit',run_id:'model',state:'running',current_stage:'drive',steps:stages};
  render(run,true);selectStage('Preflight');
  const reason='Held-out velocity prediction did not beat the directional baseline.';
  render({...run,state:'rejected',current_stage:'verify',
    steps:[stages[0],{...stages[1],state:'rejected',detail:reason},{...stages[2],state:'verified'}],
    metrics:{motor_model:{validation_bands:[
      {pwm:[45,48],relative_rmse:1.274,improves_baseline:false},
      {pwm:[49,54],relative_rmse:.792,improves_baseline:true}]},device_readback:{torque:0}}},false);
  assert.equal(guide.inspectedStage(),'preflight');
  assert.equal(el('wizard-interruption').hidden,false);
  assert.match(el('wizard-stop-title').textContent,/motor model.*rejected/i);
  assert.match(el('wizard-stop-reason').textContent,/predict speed better than the reference.*4\.5.4\.8% PWM.*1\.274.*below 1/i);
  assert.doesNotMatch(el('wizard-stop-reason').textContent,/0\.792/);
  assert.match(el('wizard-stop-recovery').textContent,/torque released.*measured and predicted speeds.*remove any lever/i);
  assert.equal(el('wizard-inspect-stop').hidden,false);
  el('wizard-inspect-stop').onclick();assert.equal(guide.inspectedStage(),'drive');
  assert.equal(el('wizard-inspect-stop').hidden,true);
  assert.match(el('wizard-stop-reason').textContent,/directional baseline/);
  assert.equal(calls.length,0);
  render({...run,run_id:'new-model'},true);
  assert.equal(el('wizard-interruption').hidden,true);
});

test('the c40 motor retries are separate from the rotor stop in current and archived results',()=>{
  const reason='Motor acquisition clock did not advance continuously before identification.';
  const stop='Encoder acquisition changed without a verified profile transaction before the measurement.';
  const recoveries=['pwm-prepare-origin-drive-1-52-block-2: a new released window passed both shaft checks in 79.5 ms.',
    'drive-1-52-block-2-attempt-2 completed from a verified released start.'];
  for(const archived of [false,true]){
    const {el,render,guide,selectStage}=fixture();
    const run={guided:true,uid:'physical-unit',run_id:'c40',state:'failed',current_stage:'rotor',final_phase:'rotor',
      message:stop,steps:[{id:'drive',state:'completed',detail:'Model beat the baseline at 16 of 16 PWM levels.',
        warnings:recoveries.map(recovery=>({reason,recovery,kind:"recovered_sampling"})),tasks:verifiedChecks('record','fit','holdout')},
        {id:'rotor',state:'failed',detail:stop},{id:'controller',state:'not_run'}]};
    if(archived) guide.renderResult({...run,archive:{uid:run.uid,run_id:run.run_id,outcome:'failed'}},{},run.uid);
    else render(run);
    selectStage('Motor model');
    assert.equal(el('wizard-warnings').hidden,true);
    assert.match(el('wizard-inspected').textContent,/complete/i);
    const facts=el('wizard-facts').children.map(n=>n.textContent);
    for(const recovered of recoveries) assert.ok(!facts.includes(reason+' '+recovered));
    assert.equal(el('wizard-interruption').hidden,false);
    assert.equal(el('wizard-stop-title').textContent,'Calibration stopped at Rotor map · Failed');
    assert.equal(el('wizard-stop-reason').textContent,stop);
    assert.equal(el('wizard-inspect-stop').hidden,false);
    el('wizard-inspect-stop').onclick();
    assert.equal(guide.inspectedStage(),'rotor');
    assert.equal(el('wizard-warnings').hidden,true);
  }
});

test('an earlier rejected stage cannot add its diagnostics to the terminal stage',()=>{
  const {el,render}=fixture();
  const reason='The rotor profile transaction could not be verified.';
  render({guided:true,uid:'physical-unit',run_id:'terminal',state:'failed',current_stage:'verify',final_phase:'rotor',
    steps:[{id:'drive',state:'rejected',detail:'Held-out velocity prediction failed.'},
      {id:'rotor',state:'failed',detail:reason,warnings:[{reason:'Frame unavailable.'}]},{id:'verify',state:'not_run'}],
    metrics:{motor_model:{validation_bands:[{pwm:[45,48],relative_rmse:1.274,improves_baseline:false}]}}});
  assert.equal(el('wizard-stop-title').textContent,'Calibration stopped at Rotor map · Failed');
  assert.equal(el('wizard-stop-reason').textContent,reason);
  assert.equal(el('wizard-warning-title').textContent,'Warnings');
});

test('an isolated historical result cannot launch without its completed chain prefix', async () => {
  const {el,stageButton,guide,calls,runTest,complete}=fixture();
  const a={guided:true,archive:{run_id:'historic',uid:'physical-unit',outcome:'completed'},
    steps:[{id:'controller',label:'Controller',state:'retained',criterion:'Matched returns.',
      facts:[['Below · 1','2.885 → 3.579 counts MAE']],detail:'Tracking increased.'}]};
  guide.renderResult(a,{},'physical-unit');
  assert.equal(stageButton('Gains').dataset.tone,'green');
  assert.match(el('wizard-facts').children[1].textContent,/2.885 → 3.579/);
  assert.equal(calls.length,0);
  assert.equal(el('wizard-rerun').disabled,true);
  await runTest();assert.equal(calls.length,0);
});

test('an existing manual API session can finish its token-bound boundary',async()=>{
  const {el,selectStage,render,guide,calls,runTest,complete}=fixture();
  const prompt={uid:'physical-unit',stage:'rotor',run_id:'bench',token:'one',attempt:2,can_continue:false,can_repeat:true,message:'Coverage rejected.'};
  const cal={guided:true,id:1,run_id:'bench',step_mode:'manual',current_stage:'rotor',waiting_step:prompt,
    steps:[{id:'rotor',label:'Rotor',state:'rejected'},{id:'verify',label:'Verify',state:'pending'}]};
  render(cal,true);
  assert.equal(el('wizard-continue').disabled,true);
  await el('wizard-continue').onclick();
  selectStage('Readback');
  assert.equal(el('wizard-step-action').hidden,true);
  assert.equal(el('wizard-rerun').hidden,false);
  assert.equal(el('wizard-rerun').disabled,true);
  assert.equal(el('wizard-setup').hidden,true);
  await runTest();assert.equal(calls.length,0);
  el('wizard-follow').onclick();
  const run=runTest();await runTest();assert.equal(calls.length,1);
  assert.equal(calls[0].name,'calibrate_step');
  assert.equal(calls[0].args.token,'one');
  assert.equal(calls[0].args.action,'repeat');
  assert.equal(calls[0].args.uid,'physical-unit');
  complete();await run;
  render({...cal,waiting_step:{...prompt,can_continue:true,token:'two'}},true);
  const advance=el('wizard-continue').onclick();assert.equal(calls[1].args.action,'continue');complete();await advance;
  render({...cal,step_mode:'automatic'},true);
  assert.equal(el('wizard-continue').hidden,true);
  render({...cal,waiting_step:{...prompt,uid:'other'}},true);
  assert.equal(el('wizard-step-action').hidden,true);
  assert.equal(guide.inspectedStage(),'rotor');
});

test('stand-alone rotor shows trial progress, actual readback, and contextual steps in an archive',()=>{
  const {el,selectStage,render,guide,calls}=fixture();
  const cal={state:'running',stage:'rotor',phase:'rotor',run_id:'unit',step:4,total:8,progress:.5,
    message:'Temporary-gain rotor recording 5 of 8',uid:'physical-unit'};
  render(cal,true);
  assert.match(el('wizard-inspected').textContent,/Measure rotor disturbance · Running/);
  assert.equal(guide.inspectedStage(),'rotor');
  assert.match(el('wizard-tasks').children[1].children[3].textContent,/Recording 5 of 8/);
  assert.match(el('wizard-explanation').textContent,/effort/);
  const a={archive:{stage:'rotor',run_id:'unit',uid:'physical-unit',outcome:'completed'},summary:{decision:'Active profile retained. Missing phase bins.'},
    individual_metrics:{rotor_acquisition:{attempts:[{prefix:'rotor',state:'incomplete',verified_segments:4},
      {prefix:'rotor-trial',state:'captured',verified_segments:8}]},device_readback:{torque:0,lock:1,alarm:0,map_percent:100,generation:12}}};
  guide.renderResult(a,{...cal,state:'completed'},'physical-unit');
  const first=el('wizard-tasks').children[0].children;
  assert.equal(first[2].textContent,'Stopped');
  assert.equal(first[3].textContent,'4 of 8 passes verified.');
  assert.equal(el('wizard-tasks').children[3].children[2].textContent,'Not run');
  assert.equal(el('wizard-rail').children.flatMap(g=>g.children[1].children).some(s=>s.children[0].title.startsWith('Compare matched')),false);
  selectStage('Gains');assert.match(el('wizard-inspected').textContent,/Not run/i);
  assert.equal(calls.length,0);
});

test('mounted returns and clamped pulses validate their fixture inline on the basic board',async()=>{
  const {el,state,device,guide,complete,calls,selectStage,runTest}=fixture();
  device.caps=18;
  guide.render(state,device,{},false,false,true);
  assert.equal(el('guided-open').disabled,true);
  selectStage('Fixed output');
  assert.equal(el('guided-open').hidden,false);assert.equal(el('guided-open').disabled,true);
  assert.match(el('wizard-explanation').textContent,/clamp.*both directions/i);
  const fixed=runTest();assert.equal(calls[0].args.test_stage,'fixed_output');complete();await fixed;
  assert.equal(calls[0].args.center_bare_shaft,undefined);
  stoppedChain(cal=>guide.render(state,device,cal,false,false,true),'returns');selectStage('Returns');
  el('guided-fixture').value='mounted';el('guided-fixture').onchange();
  assert.match(el('wizard-explanation').textContent,/support.*release/i);
  el('guided-arc').value='180';await runTest();assert.equal(calls.length,1);
  el('guided-arc').value='2.8125';
  const mounted=runTest();
  assert.deepEqual(calls[1].args,{id:1,uid:device.uid,guided:true,ready:true,request_id:'request-2',test_stage:'returns',
    fixture:'mounted',supported_load:true,radius_counts:32,chain_id:'a'.repeat(32)});
  complete();await mounted;
  selectStage('Gains');assert.equal(el('wizard-rerun').hidden,false);assert.equal(el('wizard-rerun').disabled,true);
  selectStage('PWM range');assert.equal(el('wizard-rerun').hidden,false);assert.equal(el('wizard-rerun').disabled,true);
  assert.match(el('wizard-explanation').textContent,/requires temporary profile trials/i);
});

test('a continuation after Output map excludes full-turn mapping even when previously enabled',async()=>{
  const {render,el,device,selectStage,start,complete,calls}=fixture();
  Object.assign(device,{output_correction:true,as5600_diagnostics:true});render();
  assert.equal(el('guided-full-turn').checked,true);
  selectStage('Rotor map');
  el('guided-full-turn').checked=true;el('guided-full-turn').onchange();
  stoppedChain(render,'verify');selectStage('Readback');
  const launched=start();
  assert.equal(calls[0].args.full_turn_output,undefined);
  assert.equal(calls[0].args.start_stage,'verify');
  assert.equal(calls[0].args.test_stage,undefined);
  assert.doesNotMatch(page,/Run test ·|id="wizard-launch-plan"|<h1>Calibration<\/h1>/);
  complete();await launched;
});

test('fresh Start begins at Preflight regardless of selection while the local button runs only that test', async()=>{
  const {el,selectStage,start,runTest,complete,calls,render}=fixture();
  assert.match(el('wizard-explanation').textContent,/stationary.*remove the lever/i);
  assert.doesNotMatch(page,/id="guided-(?:dialog|ready|step-mode)"|Step by step/);
  selectStage('Rotor map');assert.equal(calls.length,0);
  let running=start();
  assert.equal(calls[0].args.start_stage,undefined);assert.equal(calls[0].args.test_stage,undefined);
  assert.equal(el('wizard-rerun').textContent,'Run');
  assert.match(el('wizard-start-note').textContent,/begins at Preflight/);
  assert.equal(calls[0].args.step_mode,undefined);complete();await running;
  stoppedChain(render,'rotor');selectStage('Rotor map');running=runTest();
  assert.equal(calls[1].args.test_stage,'rotor');assert.equal(calls[1].args.start_stage,undefined);
  complete();await running;
});

test('browsing an archive cannot launch an unverified suffix',async()=>{
  for (const id of ['rotor','verify']) {
    const {el,guide,start,complete,calls}=fixture();
    const record={run_id:'historic',uid:'physical-unit',outcome:'completed',stage:id==='rotor'?'rotor':'sequence'};
    const archive=id==='rotor'?{archive:record,summary:{decision:'Active profile retained. Missing phase bins.'}}:
      {guided:true,archive:record,steps:[{id:'preflight',label:'Preflight',state:'completed'},
        {id:'verify',short:'Readback',label:'Verify stored profile',state:'verified'}]};
    guide.renderResult(archive,{},'physical-unit');
    assert.equal(guide.inspectedStage(),id);
    const run=start();assert.equal(calls[0].args.start_stage,undefined);assert.equal(calls[0].args.test_stage,undefined);complete();await run;
    const rows=el('wizard-tasks').children;
    assert.ok(rows.every(row=>!row['aria-label']));
    assert.ok(rows.every(row=>row.children[1].className==='operation-title' && row.children[2].className==='operation-status'));
  }
});

test('an operation names its recorded outcome once, including older prefixed descriptions',()=>{
  const {el,guide}=fixture();
  guide.renderResult({guided:true,archive:{run_id:'old',outcome:'completed'},steps:[
    {id:'rotor',state:'retained',label:'Rotor map',tasks:{
      capture:['stopped','4/8 verified · gains 6 / 24.'],coverage:['rejected','Rejected · Too few samples.'],
      compare:['not_run','Not run: no candidate.']}}]}, {},null);
  const [coverage,compare]=el('wizard-tasks').children.slice(2,4);
  assert.equal(coverage.children[0]['aria-hidden'],'true');
  assert.equal(coverage.children[1].textContent,'Check phase coverage');
  assert.equal(coverage.children[2].textContent,'Rejected');
  assert.match(coverage.children[3].textContent,/too few samples/i);
  assert.equal(compare.children[1].textContent,'Compare active and candidate maps');
  assert.equal(compare.children[2].textContent,'Not run');
  assert.equal(compare.children[3].textContent,'no candidate.');
  assert.equal(el('wizard-tasks').children[0].children[3].textContent,'4 of 8 passes verified.');
  assert.ok(el('wizard-facts').children.some(row=>row.textContent.includes('gains 6 / 24')));
  assert.equal(el('wizard-measurements').hidden,false);
  assert.ok(!coverage['aria-label'] && !compare['aria-label']);
});

test('the output map offers measured preload and requires a supported fixture', async () => {
  const {device,el,selectStage,runTest,calls,complete,render}=fixture();
  Object.assign(device,{output_correction:true,as5600_diagnostics:true,loaded_output_sweep:true});
  stoppedChain(render,'output_map');selectStage('Output map');
  el('guided-use-load').checked=true;el('guided-use-load').onchange();
  assert.equal(el('guided-load-fields').hidden,false);
  assert.equal(el('guided-open').hidden,false);assert.equal(el('guided-open').disabled,true);
  assert.match(el('wizard-explanation').textContent,/support.*release/i);
  selectStage('Preflight');assert.equal(el('guided-open').disabled,true);
  selectStage('Output map');assert.equal(el('guided-use-load').checked,true);
  el('guided-load-mass').value='200';el('guided-load-radius').value='0';
  await runTest();assert.equal(calls.length,0);
  el('guided-load-radius').value='15';
  el('guided-load-radius').oninput();
  const started=runTest();
  assert.equal(calls[0].args.loaded_output,true);assert.equal(calls[0].args.load_mass_g,200);
  assert.equal(calls[0].args.center_bare_shaft,undefined);
  assert.equal(calls[0].args.pulley_radius_mm,15);assert.equal(calls[0].args.release_supported,true);
  complete();await started;
  const pending={uid:device.uid,run_id:'run-1',phase:'positive',token:'load-1',message:'Apply positive torque.'};
  render({guided:true,run_id:'run-1',waiting_operator:pending,steps:[{id:'output_map',label:'Output',state:'running'}]},true);
  assert.equal(el('wizard-operator').hidden,false);
  const confirmed=el('wizard-confirm').onclick();await el('wizard-confirm').onclick();
  assert.equal(calls.length,2);assert.equal(calls[1].name,'calibrate_load_confirm');
  assert.equal(calls[1].args.token,'load-1');complete();await confirmed;
});

test('a supported backlash test starts its calibrated pulley comparison directly',async()=>{
  const {device,el,selectStage,runTest,calls,complete,render}=fixture();
  Object.assign(device,{backlash:true,loaded_output_sweep:true});
  render();selectStage('Backlash');
  el('guided-use-load').checked=true;el('guided-use-load').onchange();
  assert.equal(el('guided-open').hidden,false);assert.equal(el('guided-open').disabled,true);
  assert.match(el('wizard-explanation').textContent,/apply, reverse and remove/i);
  el('guided-load-mass').value='100';el('guided-load-radius').value='20';
  el('guided-load-radius').oninput();
  const started=runTest();
  assert.equal(calls.length,1);
  assert.equal(calls[0].args.loaded_backlash,true);
  assert.equal(calls[0].args.center_bare_shaft,undefined);
  assert.equal(calls[0].args.test_stage,'backlash');
  assert.equal(calls[0].args.full_turn_output,undefined);
  assert.equal(calls[0].args.loaded_output,undefined);
  complete();await started;
});

test('a single start is device-bound and double clicking either launch button cannot duplicate it',async()=>{
  const {el,start,runTest,calls,complete}=fixture();
  el('guided-limit').value='12';
  const running=start();await start();await runTest();
  assert.equal(calls.length,1);
  assert.equal(calls[0].name,'calibrate');
  assert.equal(calls[0].args.id,1);assert.equal(calls[0].args.uid,'physical-unit');
  assert.equal(calls[0].args.ready,true);assert.equal(calls[0].args.max_minutes,12);
  assert.equal(calls[0].args.center_bare_shaft,true);
  complete();await running;
});

test('a replacement servo at the same address invalidates the inputs shown for its predecessor',async()=>{
  const {el,device,selectStage,runTest,calls,render}=fixture();
  selectStage('Returns');el('guided-fixture').value='mounted';el('guided-fixture').onchange();
  el('guided-arc').value='7';
  device.uid='different-unit';
  await runTest();assert.equal(calls.length,0);
  render();selectStage('Returns');assert.equal(el('guided-fixture').value,'bare');
  assert.equal(Number(el('guided-arc').value),2.8125);
  assert.equal(calls.length,0);
});

test('verified servo reset starts a fresh wizard, survives refresh, and leaves the archive accessible',async()=>{
  const storage=new Map();
  const first=fixture(storage);
  const run={guided:true,uid:first.device.uid,run_id:'saved-test',state:'failed',current_stage:'rotor',final_phase:'rotor',
    message:'Positioning failed.',steps:[{id:'rotor',state:'failed',detail:'Positioning failed.'}]};
  const archive={...run,archive:{run_id:run.run_id,uid:run.uid,outcome:'failed'}};
  const data=JSON.stringify(archive);
  first.device.profile={generation:13,crc32:987};
  first.state.analysis=archive; first.render(run); first.guide.renderResult(archive,run,run.uid);
  assert.equal(first.stageButton('Rotor map').dataset.tone,'red');
  await first.el('wizard-reset').onclick();
  assert.equal(first.guide.isReset(),true);
  assert.equal(first.stageButton('Rotor map').dataset.tone,'gray');
  first.render(run);first.guide.renderResult(archive,run,run.uid);
  assert.equal(first.el('wizard-interruption').hidden,true);
  assert.equal(first.el('guided-result').hidden,true);
  assert.equal(first.el('wizard-previous').textContent,'');
  assert.deepEqual(first.device.profile,{generation:13,crc32:987});
  assert.equal(JSON.stringify(first.state.analysis),data);
  const reopened=fixture(storage);
  reopened.state.analysis=archive;reopened.render(run);reopened.guide.renderResult(archive,run,run.uid);
  assert.equal(reopened.guide.isReset(),true);
  assert.equal(reopened.stageButton('Rotor map').dataset.tone,'gray');
  reopened.guide.inspectArchive(run.run_id);reopened.guide.renderResult(archive,run,run.uid);
  assert.equal(reopened.stageButton('Rotor map').dataset.tone,'red');
  assert.equal(reopened.el('wizard-stop-reason').textContent,run.message);
  assert.deepEqual(first.calls.map(c=>c.name),['profile_read','calibration_reset']);
  assert.equal(first.calls[1].args.expected_generation,19);
  assert.equal(first.calls[1].args.expected_crc32,12345);
  assert.equal(reopened.calls.length,0);
});

test('running keeps global controls visible and disabled; reset never sends STOP or hides an external run',async()=>{
  const {el,render,start,runTest,calls,guide,device}=fixture();
  const run={guided:true,uid:device.uid,run_id:'r1',state:'running',current_stage:'drive',steps:[{id:'drive',state:'running'}]};
  await el('wizard-reset').onclick();
  render(run,true);
  assert.equal(guide.isReset(),false);
  for(const id of ['wizard-reset','guided-open']){
    assert.equal(el(id).hidden,false);
    assert.equal(el(id).disabled,true);
  }
  el('wizard-reset').onclick();await start();await runTest();
  assert.equal(guide.activeStage(),'drive');
  assert.equal(el('stop-run').hidden,false);
  assert.deepEqual(calls.map(c=>c.name),['profile_read','calibration_reset']);
});

test('reset followed by a fresh full run never imports old failures facts or plots into unmeasured stages',async()=>{
  for (const start_stage of [undefined,'preflight']) {
    const {el,guide,device,render,stageButton,selectStage}=fixture();
    const uid=device.uid,origin='c'.repeat(32);
    const ids=['drive','controller','rotor','observer','output_map'];
    const names=['Motor model','Gains','Rotor map','Observer','Output map'];
    const old=ids.map(id=>({id,state:'rejected',detail:'OLD failure',facts:[['OLD fact','OLD value']],plots:[{title:'OLD plot'}]}));
    guide.loadHistory(uid,[{uid,run_id:origin,completed_at:'2026-11-30T09:00:00Z',
      stage_results:Object.fromEntries(old.map(row=>[row.id,row]))}]);
    render({uid,guided:true,stage:'sequence',run_id:origin,state:'rejected',current_stage:'rotor',steps:old},false);
    await el('wizard-reset').onclick();assert.equal(guide.isReset(),true);
    const fresh={uid,guided:true,stage:'sequence',run_id:'fresh-full',start_stage,
      prerequisite_source:{stages:['output_map'],run_id:origin},
      prerequisite_steps:[{...old.at(-1),state:'verified',reused:true,source_run:origin}]};
    for (const terminal of [false,true]) {
      const later=ids.filter(id=>id!=='output_map').map(id=>({id,state:terminal?'not_run':'pending'}));
      const result={...fresh,state:terminal?'rejected':'running',current_stage:terminal?'range':'preflight',
        final_phase:terminal?'range':undefined,message:terminal?'Current range rejected.':'Checking servo.',
        steps:[{id:'preflight',state:terminal?'completed':'running'},
          {id:'range',state:terminal?'rejected':'pending'},...later]};
      render(result,!terminal);
      if (terminal) guide.renderResult({...result,archive:{uid,run_id:result.run_id,stage:'sequence',outcome:'rejected'}},{},uid);
      assert.equal(guide.isReset(),false);
      for (const name of names) {
        assert.equal(stageButton(name).dataset.tone,'gray',name);
        assert.equal(stageButton(name).children[3].textContent,'',name);
        assert.equal(stageButton(name).children[3].hidden,true,name);
        selectStage(name);
        assert.equal(guide.stagePlots([],true).length,0,name);
        assert.doesNotMatch(el('wizard-facts').children.map(n=>n.textContent).join('|'),/OLD/);
      }
    }
  }
});

test('a rejected launch leaves the warning and retry on the selected stage',async()=>{
  const {el,selectStage,runTest,calls,complete,fail,render}=fixture();
  stoppedChain(render,'rotor');selectStage('Rotor map');
  const first=runTest();assert.equal(calls.length,1);
  fail('Servo returned a busy response.');await first;
  assert.equal(el('guided-error').hidden,false);
  assert.match(el('guided-error').textContent,/busy response/);
  assert.equal(el('wizard-rerun').disabled,false);
  const second=runTest();assert.equal(calls.length,2);assert.equal(calls[1].args.test_stage,'rotor');
  assert.equal(calls[1].args.request_id,calls[0].args.request_id);
  complete();await second;
  const another=runTest();
  assert.notEqual(calls[2].args.request_id,calls[0].args.request_id);
  complete();await another;
});

test('a foreign archive blocks both launch routes until the connected servo is rendered again',async()=>{
  const {guide,el,stageButton,runTest,start,render,calls,complete}=fixture();
  guide.renderResult({guided:true,archive:{run_id:'foreign',uid:'another-unit',outcome:'completed'},
    steps:[{id:'rotor',label:'Rotor map',state:'retained'}]},{},'physical-unit');
  assert.equal(el('guided-result').hidden,true);
  assert.equal(stageButton('Preflight')['aria-pressed'],'true');
  assert.equal(el('guided-open').disabled,true);assert.equal(el('wizard-rerun').disabled,true);
  await runTest();await start();assert.equal(calls.length,0);
  render();
  const running=runTest();
  assert.equal(calls[0].args.uid,'physical-unit');
  assert.equal(calls[0].args.test_stage,'preflight');
  complete();await running;
});

test('an optional encoder gap is validated before starting a sequence and ignored on a rotor test',async()=>{
  const {el,selectStage,start,runTest,calls,complete,render}=fixture();
  el('guided-gap').value='0';
  await start();assert.equal(calls.length,0);
  assert.match(el('guided-error').textContent,/above 0|greater than 0/i);
  el('guided-gap').value='0.09';
  let running=start();assert.equal(calls[0].args.return_gap_target_deg,0.09);complete();await running;
  stoppedChain(render,'rotor');selectStage('Rotor map');el('guided-gap').value='0.09';
  running=runTest();assert.equal(calls[1].args.return_gap_target_deg,undefined);complete();await running;
});

test('a motor recording can be reused explicitly by its local test; global start is always fresh',async()=>{
  const {guide,device,el,start,runTest,complete,calls,render,selectStage}=fixture();
  device.as5600_diagnostics=true;render();
  const run='a'.repeat(32);
  stoppedChain(render,'drive');
  guide.renderResult({guided:true,archive:{uid:device.uid,run_id:run},resume_drive_run:run},{},device.uid);
  selectStage('Motor model');
  assert.equal(el('guided-resume-label').hidden,false);
  assert.equal(el('guided-resume-drive').checked,false);
  el('guided-resume-drive').checked=true;el('guided-resume-drive').onchange();
  let pending=runTest();
  assert.equal(calls[0].args.test_stage,'drive');
  assert.equal(calls[0].args.resume_drive_run,run);
  assert.equal(calls[0].args.keep_sensor_settings,true);
  complete();await pending;
  pending=start();
  assert.equal(calls[1].args.resume_drive_run,undefined);
  assert.equal(calls[1].args.keep_sensor_settings,undefined);
  assert.equal(calls[1].args.center_bare_shaft,true);
  complete();await pending;
});

test('free-shaft tests explain centering and settling while stationary tests do not request motion',async()=>{
  const {el,selectStage,runTest,calls,complete,render}=fixture();
  stoppedChain(render,'verify');
  for (const stage of ['Encoders','PWM range','Motor model','Gains','Rotor map','Returns']) {
    selectStage(stage);
    assert.match(el('wizard-explanation').textContent,/clear a full turn.*middle.*both shafts to settle/i);
    const running=runTest();
    assert.equal(calls.at(-1).args.center_bare_shaft,true);
    if (stage==='Returns') assert.equal(calls.at(-1).args.radius_counts,32);
    complete();await running;
  }
  for (const stage of ['Preflight','Readback']) {
    selectStage(stage);
    const running=runTest();
    assert.equal(calls.at(-1).args.center_bare_shaft,undefined);
    complete();await running;
  }
});

test('full-turn correction is optional when starting before the output map',async()=>{
  const {device,el,calls,start,complete,render}=fixture();
  Object.assign(device,{output_correction:true,as5600_diagnostics:true});render();
  assert.equal(el('guided-full-turn').checked,true);
  el('guided-full-turn').checked=true;
  const running=start();assert.equal(calls[0].args.full_turn_output,true);complete();await running;
});

test('continuing from Output map needs its own full-turn consent and retains the selected suffix',async()=>{
  const {device,el,render,selectStage,runTest,start,calls,complete}=fixture();
  Object.assign(device,{output_correction:true,as5600_diagnostics:true,loaded_output_sweep:true});render();
  stoppedChain(render,'output_map');selectStage('Output map');assert.equal(el('guided-use-load').checked,false);
  let running=runTest();assert.equal(calls[0].args.output_only,true);
  assert.equal(calls[0].args.full_turn_output,true);assert.equal(calls[0].args.loaded_output,undefined);complete();await running;
  stoppedChain(render,'output_map');selectStage('Output map');
  el('guided-full-turn').checked=false;el('guided-full-turn').onchange();
  await start();assert.equal(calls.length,1);assert.match(el('guided-error').textContent,/Confirm full-turn clearance/);
  el('guided-full-turn').checked=true;
  running=start();assert.equal(calls[1].args.start_stage,'output_map');
  assert.equal(calls[1].args.full_turn_output,true);assert.equal(calls[1].args.output_only,undefined);complete();await running;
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
  assert.match(lines,/Local returns · rejected.*peak final-window error 1.00 → 2.00 counts.*90°/);
  const verified={...output_correction,local_returns:{state:'passed',all_returns_settled:true,
    peak_fixed_time_error_counts:{active:2,candidate:1},peak_settled_error_counts:{active:2,candidate:1}}};
  guide.renderResult({guided:true,output_correction:verified,archive:{outcome:'completed'}},{},null);
  assert.match(el('guided-result-models').textContent,/peak settled error 2.00 → 1.00 counts/);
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
  assert.equal(el('guided-time').hidden,false);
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

test('verified wizard shows its whole-run decision without appending the last map trial', () => {
  const {el,guide} = fixture();
  const message='Calibration complete. Verified profile generation 13. Saved controller gains 9/1/7.';
  const reason='Both returns from above increased RMS drive.';
  const cal={guided:true, run_id:'done', state:'completed', message, metrics:{profile_decision:reason}};
  const archive={run_id:'done',outcome:'completed'};
  guide.renderResult({archive},cal,null);
  assert.equal(el('guided-decision').textContent,message);
  guide.renderResult({guided:true, archive, summary:{decision:message}, profile_decision:reason},{},null);
  assert.equal(el('guided-decision').textContent,message);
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

test('groups preserve order, earlier receipts and prerequisite attribution when a single test runs',()=>{
  const {guide,device,el,render,stageButton,selectStage}=fixture();
  const uid=device.uid, ctx={build:'v2',gains:'old',pwm_ceiling:12,working_pwm:[45,60]};
  const stages={drive:{state:'verified'},controller:{state:'verified'},rotor:{state:'failed',detail:'Missing phase samples.'}};
  const receipt={uid,run_id:'first-run',completed_at:'2026-11-29T10:00:00Z',stage_results:stages,history_context:ctx};
  guide.loadHistory(uid,[receipt]);
  const newRun={run_id:'new-run',uid,guided:true,current_stage:'preflight',test_stage:'preflight',
    test_plans:{controller:['preflight','controller','verify']},history_context:ctx,
    sequence:['preflight','encoders','output_filter','range','drive','rotor','controller','observer','trajectory_feedforward','verify'],
    steps:[{id:'preflight',state:'running'},{id:'verify',state:'pending'}]};
  render(newRun,true);
  assert.equal(el('wizard-rail').children.map(item=>item.children[0].textContent).join('|'),'Sensors|Motor model|Control|Output shaft|Validation');
  assert.equal(el('wizard-rail').children[2].children[1].children[0].children[0],stageButton('Rotor map'));
  const previous=label=>stageButton(label).children[3];
  assert.equal(previous('Rotor map').textContent,'');
  assert.equal(previous('Gains').textContent,'');
  assert.equal(stageButton('Gains').dataset.tone,'gray');
  render({...newRun,run_id:'other-run',test_stage:'controller',history_context:{...ctx,gains:'new'},
    prerequisite_source:{stages:['drive'],run_id:'earlier-chain',confirming_runs:{drive:'first-run'}}},true);
  assert.equal(stageButton('Gains').dataset.tone,'active');
  assert.equal(previous('Motor model').textContent,'');
  selectStage('Gains');assert.equal(el('wizard-previous').textContent,'');
  render({...newRun,state:'completed',steps:[{id:'preflight',state:'completed',tasks:preflightChecks}]},false);
  selectStage('Gains');assert.equal(el('wizard-rerun').disabled,true);
});

test('a saved single-test run keeps earlier receipts and does not borrow from its future',()=>{
  const {guide,device,stageButton,selectStage,el}=fixture();
  const uid=device.uid;
  const rec=(id,h,state)=>({uid,run_id:id,completed_at:'2026-11-30T'+h+':00:00Z',stage_results:state});
  const first=rec('original','08',{rotor:{state:'failed'}}),middle=rec('middle','09',{preflight:{state:'verified'}}),
    later=rec('later','10',{rotor:{state:'verified'}});
  guide.loadHistory(uid,[later,middle,first]); guide.inspectArchive('middle');
  guide.renderResult({guided:true,test_stage:'preflight',archive:{...middle,outcome:'completed'},steps:[{id:'preflight',state:'completed',tasks:preflightChecks}]},{},uid);
  selectStage('Rotor map');
  assert.equal(stageButton('Rotor map').children[3].textContent,'');
  assert.equal(el('wizard-previous').textContent,'');
  assert.doesNotMatch(el('wizard-previous').textContent,/later/);
});


test('continuation keeps focus at the selected stage during internal preflight and displays verified prior details',()=>{
  const {guide,device,render,selectStage,stageButton,el}=fixture();
  const uid=device.uid,source='a'.repeat(32),ctx={build:'042',sensors:[1,1,2,2,6000000]};
  guide.loadHistory(uid,[{uid,run_id:source,completed_at:'2026-11-30T10:00:00Z',history_context:ctx,
    stage_results:{encoders:{state:'completed',detail:'Both sensors measured.'}}}]);
  const base={guided:true,uid,run_id:'continue',chain_id:source,start_stage:'rotor',history_context:ctx,
    sequence:['preflight','encoders','output_filter','range','drive','rotor','controller','returns','verify'],
    steps:[{id:'preflight',state:'running'},{id:'rotor',state:'pending'},{id:'controller',state:'pending'},{id:'verify',state:'pending'}]};
  render({...base,current_stage:'preflight'},true);
  assert.equal(guide.inspectedStage(),'rotor');
  assert.equal(stageButton('Rotor map')['aria-current'],'step');
  assert.equal(stageButton('Preflight')['aria-current'],'false');
  assert.match(stageButton('Encoders').children[2].textContent,/Not run/);
  assert.notEqual(stageButton('Encoders').dataset.tone,'green');
  const earlier={id:'encoders',state:'completed',detail:'Both sensors measured.',reused:true,source_run:source,
    tasks:encoderChecks,facts:[['AS5600','Rest span 1 count']],plots:[{title:'Motor encoder travel'}]};
  const live={...base,current_stage:'rotor',prerequisite_source:{run_id:source,stages:['encoders']},prerequisite_steps:[earlier],
    steps:[{id:'preflight',state:'completed',tasks:preflightChecks},{id:'rotor',state:'running'},{id:'verify',state:'pending'}]};
  render(live,true);selectStage('Encoders');
  assert.equal(stageButton('Encoders').dataset.tone,'green');
  assert.equal(stageButton('Encoders').children[2].textContent,'Complete');
  assert.equal(stageButton('Encoders').children[3].textContent,'');
  assert.ok(el('wizard-tasks').children.every(row=>row.children[2].textContent==='Verified'));
  assert.match(el('wizard-facts').children.map(n=>n.textContent).join('|'),/AS5600\|Rest span 1 count/);
  assert.equal(el('wizard-previous').textContent,'');
  assert.equal(guide.stagePlots([],true)[0].title,'Motor encoder travel');
  // The same self-contained receipt survives refresh and archive display without a history cache.
  const fresh=fixture();
  fresh.guide.renderResult({...live,state:'failed',archive:{run_id:'continue',uid,outcome:'failed'}},{},uid);
  fresh.selectStage('Encoders');
  assert.equal(fresh.stageButton('Encoders').dataset.tone,'green');
  assert.match(fresh.el('wizard-facts').children.map(n=>n.textContent).join('|'),/Rest span 1 count/);
});

test('incompatible history and incomplete or unattributed receipts never become current passes',()=>{
  const {guide,device,render,stageButton}=fixture();const uid=device.uid,source='a'.repeat(32);
  guide.loadHistory(uid,[{uid,run_id:source,completed_at:'2026-11-30T10:00:00Z',history_context:{build:'041'},
    stage_results:{encoders:{state:'completed',tasks:encoderChecks}}}]);
  const cal={guided:true,uid,run_id:'continue',start_stage:'rotor',current_stage:'preflight',history_context:{build:'042'},
    steps:[{id:'preflight',state:'running'},{id:'rotor',state:'pending'}]};
  render(cal,true);
  assert.equal(stageButton('Encoders').children[3].textContent,'');
  assert.notEqual(stageButton('Encoders').dataset.tone,'green');
  for (const row of [{id:'encoders',state:'completed',tasks:encoderChecks,source_run:'wrong',reused:true},
    {id:'encoders',state:'completed',source_run:source,reused:true}]) {
    render({...cal,current_stage:'rotor',prerequisite_source:{run_id:source,stages:['encoders']},prerequisite_steps:[row]},true);
    assert.notEqual(stageButton('Encoders').dataset.tone,'green');
  }
});

test('Fixed output remains local and fresh Start always starts at Preflight',async()=>{
  const {el,selectStage,start,runTest,calls,complete}=fixture();
  selectStage('Fixed output');assert.equal(el('guided-open').disabled,false);
  let running=runTest();assert.equal(calls[0].args.test_stage,'fixed_output');complete();await running;
  selectStage('Preflight');running=start();assert.equal(calls[1].args.start_stage,undefined);
  assert.equal(calls[1].args.test_stage,undefined);complete();await running;
});


test('a local test keeps compatible earlier measurements and stays selected through checks and completion',()=>{
  const {render,guide,stageButton,selectStage,el}=fixture();
  const origin='b'.repeat(32),ctx={build:'042',sensor_conf:4,working_pwm:[45,60]};
  const prior=(id,keys)=>({id,state:'completed',reused:true,source_run:origin,verified_history:id!=='range',history_context:ctx,
    tasks:verifiedChecks(...keys),facts:[[id+' observation','Recorded measurement']]});
  const priorSteps=[prior('preflight',['identity','range','guard']),prior('verify',['profile','torque','lock','alarm']),
    prior('encoders',['motor','output','moves']),prior('output_filter',['baseline','decision']),
    prior('range',['positive','negative','interval'])];
  const source={run_id:origin,stages:['range'],history_sources:{preflight:origin,verify:origin,encoders:origin,output_filter:origin}};
  const base={uid:'physical-unit',guided:true,run_id:'local-drive',chain_id:origin,test_stage:'drive',history_context:ctx,
    prerequisite_source:source,prerequisite_steps:priorSteps};
  for (const phase of ['preflight','drive','verify']) {
    const done=phase==='verify';
    render({...base,state:'running',current_stage:phase,steps:[
      {id:'preflight',state:phase==='preflight'?'running':'completed',tasks:preflightChecks},
      {id:'drive',state:done?'completed':phase==='drive'?'running':'pending',tasks:done?verifiedChecks('record','fit','holdout'):{}},
      {id:'verify',state:done?'running':'pending'}]},true);
    assert.equal(guide.inspectedStage(),'drive');
    assert.equal(stageButton('Motor model')['aria-current'],'step');
    assert.notEqual(stageButton('Preflight')['aria-current'],'step');
    assert.notEqual(stageButton('Readback')['aria-current'],'step');
    for (const name of ['Preflight','Readback','Encoders','Hysteresis','PWM range']) assert.equal(stageButton(name).dataset.tone,'green');
    assert.equal(el('wizard-previous').textContent,'');
    assert.equal(el('wizard-previous').hidden,true);
  }
  const finished={...base,state:'completed',current_stage:'verify',steps:[
    {id:'preflight',state:'completed',tasks:preflightChecks},
    {id:'drive',state:'completed',tasks:verifiedChecks('record','fit','holdout'),facts:[['Fit','16 / 16 levels']]},
    {id:'verify',state:'completed',tasks:verifiedChecks('profile','torque','lock','alarm')}]};
  render(finished,false);assert.equal(guide.inspectedStage(),'drive');
  assert.match(el('wizard-facts').children.map(n=>n.textContent).join('|'),/16 \/ 16 levels/);
  selectStage('Encoders');assert.match(el('wizard-facts').children.map(n=>n.textContent).join('|'),/Recorded measurement/);
  assert.equal(el('wizard-previous').textContent,'');
  assert.ok(!el('wizard-rail').children.flatMap(g=>g.children[1].children).some(li=>/reus/i.test(li.children[0].children.map(x=>x.textContent).join(' '))));
  const archived=fixture();archived.guide.renderResult({...finished,archive:{uid:'physical-unit',run_id:'local-drive',outcome:'completed'}},{},'physical-unit');
  assert.equal(archived.guide.inspectedStage(),'drive');
  assert.equal(archived.stageButton('Encoders').dataset.tone,'green');
});

test('local execution metadata never updates another test at any lifecycle boundary',()=>{
  for (const selected of ['drive','rotor','preflight','verify','output_map']) {
    const {render,guide,stageButton}=fixture();
    const names={drive:'Motor model',rotor:'Rotor map',preflight:'Preflight',verify:'Readback',output_map:'Output map'};
    const base={guided:true,uid:'physical-unit',run_id:'local-'+selected,local_stage:selected,current_stage:selected,
      test_stage:selected==='output_map'?null:selected};
    for (const phase of ['preflight',selected,'verify']) {
      for (const outcome of ['running','failed','completed']) {
        const internal=phase===selected?null:phase;
        render({...base,state:outcome,internal_check:internal,execution_stage:phase,
          execution_steps:[{id:'preflight',state:'completed',tasks:preflightChecks},
            {id:'verify',state:'verified',tasks:verifiedChecks('profile','torque','lock','alarm')}],
          steps:[{id:selected,state:outcome,message:'Selected result.'}]},outcome==='running');
        assert.equal(guide.inspectedStage(),selected);
        if (outcome==='running') assert.equal(stageButton(names[selected])['aria-current'],'step');
        for (const other of ['preflight','verify'].filter(id=>id!==selected)) {
          assert.equal(stageButton(names[other]).dataset.tone,'gray');
          assert.notEqual(stageButton(names[other])['aria-current'],'step');
        }
      }
    }
  }
});

test('a local test cannot keep a prior green result after its measurement settings change',()=>{
  const {render,stageButton}=fixture();const origin='b'.repeat(32);
  const step={id:'encoders',state:'completed',reused:true,verified_history:true,source_run:origin,
    history_context:{build:'041'},tasks:encoderChecks};
  render({uid:'physical-unit',guided:true,run_id:'local',test_stage:'drive',current_stage:'drive',history_context:{build:'042'},
    prerequisite_source:{history_sources:{encoders:origin}},prerequisite_steps:[step],steps:[{id:'drive',state:'running'}]},true);
  assert.notEqual(stageButton('Encoders').dataset.tone,'green');
});


test('a failed internal check is reported on its selected local test',()=>{
  for (const check of ['preflight','verify']) {
    const {render,guide,el}=fixture();
    render({guided:true,uid:'physical-unit',run_id:'local-'+check,test_stage:'rotor',state:'failed',current_stage:check,
      final_phase:check,message:'Readback failed.',steps:[{id:check,state:'failed'},
        {id:'rotor',state:check==='preflight'?'not_run':'retained'}]},false);
    assert.equal(guide.inspectedStage(),'rotor');
    assert.match(el('wizard-stop-title').textContent,/Rotor map/);
  }
});


test('restoring the selected report hides the empty wizard and cannot launch a run',async()=>{
  const {state,device,render,el,guide,start,runTest,calls}=fixture();
  const archive={uid:device.uid,run_id:'saved',outcome:'completed'};
  for(const analysis of [
    {archive,state:'running',restoring:true},
    {archive,state:'failed',restoring:true,error:'Saved report could not be restored.'}
  ]){
    state.analysis=analysis;state.report_selection={state:'selected',uid:device.uid,run_id:'saved'};
    render();guide.renderResult(analysis,{},device.uid);
    assert.equal(el('wizard-rail').hidden,true);
    assert.equal(el('wizard-detail').hidden,true);
    assert.equal(el('wizard-start-note').hidden,true);
    assert.equal(el('wizard-report-status').hidden,false);
    assert.match(el('wizard-report-status').textContent,/Restoring selected report|could not be restored/);
    assert.equal(el('guided-open').disabled,true);
    assert.equal(el('wizard-rerun').disabled,true);
    await start();await runTest();assert.equal(calls.length,0);
  }
  state.analysis={archive,state:'completed',guided:true,steps:[{id:'rotor',state:'retained'}]};
  render();guide.renderResult(state.analysis,{},device.uid);
  assert.equal(el('wizard-report-status').hidden,true);
  assert.equal(el('wizard-rail').hidden,false);
});

test('server reset survives a fresh browser and selection supersedes old browser reset storage',()=>{
  const storage=new Map([['sts-calibration-view:physical-unit',JSON.stringify({run:'old'})]]);
  const {state,device,render,guide,stageButton}=fixture(storage);
  const archive={uid:device.uid,run_id:'selected',outcome:'completed'};
  state.report_selection={state:'selected',uid:device.uid,run_id:archive.run_id};
  state.analysis={archive,state:'completed',guided:true,steps:[{id:'rotor',state:'retained'}]};
  render();guide.renderResult(state.analysis,{},device.uid);
  assert.equal(guide.isReset(),false);
  assert.notEqual(stageButton('Rotor map').dataset.tone,'gray');
  const restarted=fixture();
  restarted.state.report_selection={state:'reset',uid:device.uid,run_id:null};
  restarted.render();assert.equal(restarted.guide.isReset(),true);
  assert.equal(restarted.stageButton('Rotor map').dataset.tone,'gray');
  restarted.device.uid='foreign-unit';restarted.render();
  assert.equal(restarted.guide.isReset(),false);
  assert.equal(restarted.stageButton('Rotor map').dataset.tone,'gray');
});


test('pending reset cannot race either launch route or send a duplicate reset',async()=>{
  const {el,calls,complete,start,runTest}=fixture(new Map(),true);
  const pending=el('wizard-reset').onclick();
  assert.equal(el('guided-open').disabled,true);
  assert.equal(el('wizard-rerun').disabled,true);
  await start();await runTest();await el('wizard-reset').onclick();
  assert.deepEqual(calls.map(c=>c.name),['profile_read','calibration_reset']);
  complete();await pending;
  const launched=start();assert.equal(calls.at(-1).name,'calibrate');
  complete();await launched;
});

test('an ambiguous reset keeps recorded outcomes and retries the same device transaction',async()=>{
  const {el,render,device,guide,stageButton,calls,fail,complete}=fixture(new Map(),true);
  const old={uid:device.uid,guided:true,stage:'sequence',run_id:'old',state:'failed',current_stage:'drive',
    steps:[{id:'preflight',state:'completed'},{id:'drive',state:'failed',detail:'Recorded model rejected.'}]};
  render(old);
  assert.equal(stageButton('Motor model').dataset.tone,'red');
  const pending=el('wizard-reset').onclick();
  assert.equal(guide.isReset(),false);
  assert.equal(stageButton('Motor model').dataset.tone,'red');
  await new Promise(setImmediate);
  const sent={...calls.at(-1).args};
  fail('Connection lost after COMMIT');await pending;
  assert.equal(guide.isReset(),false);
  assert.equal(stageButton('Motor model').dataset.tone,'red');
  assert.match(el('guided-error').textContent,/not confirmed.*Recorded results are kept.*Connection lost/);
  const retry=el('wizard-reset').onclick();
  assert.deepEqual(calls.at(-1).args,sent);
  assert.deepEqual(calls.map(call=>call.name),['profile_read','calibration_reset','calibration_reset']);
  complete();await retry;
  assert.equal(guide.isReset(),true);
  assert.equal(stageButton('Motor model').dataset.tone,'gray');
});

test('offline and busy workspaces cannot reset a servo; a foreign verification never clears history',async()=>{
  for (const change of [s=>s.source='archive',s=>s.port=null,s=>s.scanning=true,s=>s.maintenance={state:'running'}]) {
    const {state,render,el,calls}=fixture();change(state);render();
    assert.equal(el('wizard-reset').disabled,true);
    await el('wizard-reset').onclick();assert.equal(calls.length,0);
  }
  const {el,complete,guide}=fixture(new Map(),true);
  const pending=el('wizard-reset').onclick();await new Promise(setImmediate);
  complete({state:'verified',profile:{uid:'foreign'},request:{request_id:'foreign'}});await pending;
  assert.equal(guide.isReset(),false);
  assert.match(el('guided-error').textContent,/did not confirm this reset request/);
});

test('a reply for the previous physical servo cannot reset the newly selected chain',async()=>{
  const {el,device,render,guide,complete}=fixture(new Map(),true);
  const pending=el('wizard-reset').onclick();await new Promise(setImmediate);
  device.uid='replacement-unit';render();
  complete();await pending;
  assert.equal(guide.isReset(),false);
});
