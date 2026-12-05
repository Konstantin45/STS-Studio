const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const script=fs.readFileSync(path.join(__dirname,'../static/workspace.js'),'utf8').split('const StudioLayout =')[0];
const page=fs.readFileSync(path.join(__dirname,'../static/index.html'),'utf8');

function fixture() {
  const nodes=new Map(),listeners={};
  const document={activeElement:null,getElementById:el,addEventListener(name,fn){listeners[name]=fn;}};
  function el(id) {
    if(!nodes.has(id)) nodes.set(id,{
      id,hidden:false,disabled:false,isConnected:true,open:false,attributes:{},
      focus(){document.activeElement=this;},getClientRects(){return [{}];},
      setAttribute(name,value){this.attributes[name]=value;},
      showModal(){this.open=true;this.modalCount=(this.modalCount||0)+1;},
      close(){this.open=false;this.onclose();},
      getBoundingClientRect(){return {left:500,right:1000,top:0,bottom:800};}
    });
    return nodes.get(id);
  }
  const settings=vm.runInNewContext(script+'\nCalibrationSettings',{document,
    api(){assert.fail('Settings disclosure must not issue device commands');}});
  listeners.DOMContentLoaded();
  return {el,document,settings,listeners};
}

test('gear opens a native labelled dialog and close returns keyboard focus',()=>{
  const {el,document}=fixture();
  el('calibration-settings').onclick();
  assert.equal(el('cal-setup-view').open,true);
  assert.equal(el('cal-setup-view').modalCount,1);
  assert.equal(el('calibration-settings').attributes['aria-expanded'],'true');
  assert.equal(document.activeElement,el('calibration-settings-close'));
  el('calibration-settings').onclick();
  assert.equal(el('cal-setup-view').modalCount,1);
  el('calibration-settings-close').onclick();
  assert.equal(el('cal-setup-view').open,false);
  assert.equal(document.activeElement,el('calibration-settings'));
  assert.equal(el('calibration-settings').attributes['aria-expanded'],'false');
  assert.match(page,/<dialog id="cal-setup-view" aria-labelledby="calibration-settings-title">/);
  assert.doesNotMatch(page,/<details id="cal-setup-view"/);
  assert.match(page,/id="calibration-settings"[^>]*aria-label="Calibration settings"[^>]*aria-haspopup="dialog"/);
});

test('Escape and backdrop dismiss; inner clicks and drags starting inside do not',()=>{
  const {el,settings}=fixture(),dialog=el('cal-setup-view');
  settings.open();
  let prevented=false;
  dialog.oncancel({preventDefault(){prevented=true;}});
  assert.equal(prevented,true);assert.equal(dialog.open,false);
  settings.open();
  const inside={target:dialog,clientX:700,clientY:100};
  const outside={target:dialog,clientX:250,clientY:100};
  dialog.onpointerdown(inside);dialog.onclick(inside);assert.equal(dialog.open,true);
  dialog.onpointerdown(inside);dialog.onclick(outside);assert.equal(dialog.open,true);
  dialog.onpointerdown(outside);dialog.onclick(outside);assert.equal(dialog.open,false);
});

test('manual setup and input errors use the same panel, preserving controls and focus owner',()=>{
  const {el,document,settings}=fixture();
  el('guided-load-mass').value='250';
  settings.open({trigger:el('wizard-setup'),focusId:'guided-use-load'});
  assert.equal(document.activeElement,el('guided-use-load'));
  settings.close();assert.equal(document.activeElement,el('wizard-setup'));
  assert.equal(el('guided-load-mass').value,'250');
  settings.open({trigger:el('guided-open'),error:'Confirm full-turn clearance.'});
  assert.equal(el('calibration-settings-error').hidden,false);
  assert.equal(el('calibration-settings-error').textContent,'Confirm full-turn clearance.');
  assert.equal(document.activeElement,el('calibration-settings-error'));
  settings.close();settings.open();
  assert.equal(el('calibration-settings-error').hidden,true);
});

test('starting calibration closes settings and prevents edits; leaving the tab also closes',()=>{
  const {el,document,settings,listeners}=fixture();
  settings.open();settings.setBusy(true);
  assert.equal(el('cal-setup-view').open,false);
  assert.equal(el('calibration-settings').disabled,true);
  assert.equal(document.activeElement,el('stop-run'));
  settings.open();assert.equal(el('cal-setup-view').open,false);
  settings.setBusy(false);settings.open();assert.equal(el('cal-setup-view').open,true);
  el('calibration').hidden=true;listeners['studio-view-changed']();
  assert.equal(el('cal-setup-view').open,false);
});

test('test preparation has a persistent explicit action; ordinary settings clear it',async()=>{
  const {el,settings}=fixture();let starts=0,finish;
  settings.open({testTitle:'Prepare clamped output',onConfirm:()=>{
    starts++;return new Promise(resolve=>{finish=resolve;});
  }});
  assert.equal(el('cal-setup-view').attributes['data-test-only'],'true');
  assert.equal(el('calibration-settings-title').textContent,'Prepare clamped output');
  assert.equal(el('calibration-settings-actions').hidden,false);
  assert.equal(starts,0);
  const pending=el('calibration-settings-confirm').onclick();
  await el('calibration-settings-confirm').onclick();assert.equal(starts,1);
  finish();await pending;
  settings.close();settings.open();
  assert.equal(el('cal-setup-view').attributes['data-test-only'],'false');
  assert.equal(el('calibration-settings-title').textContent,'Calibration settings');
  assert.equal(el('calibration-settings-actions').hidden,true);
  await el('calibration-settings-confirm').onclick();assert.equal(starts,1);
});

test('settings move as one copy; device forms retain their owners and run controls stay outside',()=>{
  const nodes=new Map(),stack=[],voids=new Set(['input','br','hr','img','meta','link']);
  for(const match of page.matchAll(/<(\/?)([a-z][a-z\d]*)\b([^>]*)>/gi)) {
    const [,close,tag,attrs]=match;
    if(close) {
      const index=stack.findLastIndex(n=>n.tag===tag);
      assert.ok(index>=0,'Matching opener for '+tag);
      stack.length=index;
      continue;
    }
    const id=attrs.match(/\bid="([^"]+)"/)?.[1];
    if(id) {
      assert.ok(!nodes.has(id),'Unique ID '+id);
      nodes.set(id,{parents:stack.map(n=>n.id).filter(Boolean),form:attrs.match(/\bform="([^"]+)"/)?.[1] || stack.findLast(n=>n.tag==='form')?.id});
    }
    if(tag==='form') assert.ok(!stack.some(n=>n.tag==='form'),'No nested forms');
    if(!voids.has(tag))stack.push({tag,id});
  }
  for(const id of ['guided-sequence-options','guided-options','guided-use-load','guided-load-fields',
    'setup-section','hardware-setup','joint-setup','profile-box','tuning-box','file-setup'])
    assert.ok(nodes.get(id).parents.includes('cal-setup-view'),id+' is in the same drawer');
  for(const id of ['wizard-rail','wizard-stage-details','wizard-rerun','wizard-setup','stop-run',
    'guided-open','guided-time','analysis-plots','live-plots','calibration-settings'])
    assert.ok(!nodes.get(id).parents.includes('cal-setup-view'),id+' remains outside');
  for(const [id,form] of [['native-value','native-coefficients'],['tune-position','tune-form'],
    ['joint-capture','joint-reference'],['joint-save','joint-settings'],['ov-target','ov-motion'],
    ['ov-setting-value','ov-setting-form'],['flash-start','flash-form']])
    assert.equal(nodes.get(id).form,form,id+' form owner');
  assert.equal(nodes.get('calibration-settings-close').form,undefined);
});
