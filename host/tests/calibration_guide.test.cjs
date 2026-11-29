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
