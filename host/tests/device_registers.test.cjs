const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');

const source=fs.readFileSync(path.join(__dirname,'../static/studio.js'),'utf8');
function fixture() {
  const nodes=new Map(),requests=[];
  function node() {
    return {children:[],hidden:false,disabled:false,value:'',textContent:'',
      append(...items){this.children.push(...items);},replaceChildren(...items){this.children=items;},
      insertRow(){const row=node();this.children.push(row);return row;},
      insertCell(){const cell=node();this.children.push(cell);return cell;},
      setAttribute(k,v){this[k]=v;},reportValidity(){return true;}};
  }
  function el(id) {
    if (!nodes.has(id)) {
      const item=node();if(id==='register-table')item.tBodies=[node()];nodes.set(id,item);
    }
    return nodes.get(id);
  }
  const storage={getItem(){return '';}};
  const ctx=vm.createContext({document:{querySelector:()=>null,getElementById:el,querySelectorAll:()=>[],createElement:node},
    location:{hash:''},window:{addEventListener(){}},sessionStorage:storage,localStorage:storage,
    CalibrationGuide:{onStageChange(){}},
    fetch(url,options){return new Promise((resolve,reject)=>requests.push({
      ...JSON.parse(options.body),resolve:value=>resolve({ok:true,json:async()=>value}),reject}));}});
  if (!ctx.ShaftChart) ctx.ShaftChart={calibrationFeed:()=>()=>null};
  vm.runInContext(source,ctx);
  vm.runInContext(`render=()=>{
    const next=registerDeviceKey();
    if(deviceKey!==next){deviceKey=next;registerKey='';registerDrafts.clear();}
    renderRegisters(next,canReadRegisters());
  };`,ctx);
  return {requests,el,run:code=>vm.runInContext(code,ctx),
    set:value=>vm.runInContext('state='+JSON.stringify(value)+';render()',ctx)};
}
const state=(extra={})=>({source:'live',view:'devices',port:'COM5',selected:1,
  devices:[{id:1,model:'9.3',uid:'unit-a'},{id:2,model:'9.3',uid:'unit-b'}],
  calibration:{state:'idle'},maintenance:{state:'idle'},...extra});
const registers=(id=1,value=9)=>({id,raw_hex:String(value).padStart(2,'0'),rows:[
  {address:21,name:'Position P gain',value,persistence:'EEPROM',bounds:[0,254]}]});
const flush=()=>new Promise(resolve=>setImmediate(resolve));

test('source settings say Apply in RAM and retain the explicit persistent-save notice',async()=>{
  const ui=fixture();ui.set(state());
  const source=registers();source.persistence='ram_until_explicit_save';
  source.rows[0].persistence='RAM; explicit profile save required';
  ui.requests[0].resolve(source);await flush();
  const row=ui.el('register-table').tBodies[0].children[0];
  assert.equal(row.children[3].textContent,'RAM; explicit profile save required');
  const button=row.children[4].children[1];
  assert.equal(button.textContent,'Apply in RAM');
  assert.match(button.title,/explicit profile save/);
  ui.run("state.registers.persistence='native';render()");
  assert.equal(ui.el('register-table').tBodies[0].children[0].children[4].children[1].textContent,'Save');
});

test('entering Devices loads once and status polls neither duplicate the read nor reset edits',async()=>{
  const ui=fixture();ui.set(state({view:'monitor'}));assert.equal(ui.requests.length,0);
  ui.run("state.view='devices';render();render();render()");assert.equal(ui.requests.length,1);
  assert.deepEqual(ui.requests[0].arguments,{id:1,keep_view:true});
  assert.equal(ui.el('read-registers').disabled,true);
  ui.requests[0].resolve(registers());await flush();
  const table=ui.el('register-table').tBodies[0];
  const input=table.children[0].children[4].children[0];input.value='12';input.oninput();
  ui.run('render();render()');assert.equal(ui.requests.length,1);
  assert.equal(table.children[0].children[4].children[0],input);assert.equal(input.value,'12');
  ui.run("state.view='monitor';render();state.view='devices';render()");
  assert.equal(ui.requests.length,2);
  ui.requests[1].resolve(registers(1,10));await flush();
  assert.equal(table.children[0].children[4].children[0].value,'12');
  assert.equal(ui.run('registerDrafts.get(21).expected'),9);
});

test('late responses cannot populate a different servo and the new selection loads after the pending read',async()=>{
  const ui=fixture();ui.set(state());ui.run('state.selected=2;render()');
  assert.equal(ui.requests.length,1);
  ui.requests[0].resolve(registers(1));await flush();
  assert.equal(ui.requests.length,2);assert.equal(ui.requests[1].arguments.id,2);
  assert.equal(ui.el('register-table').tBodies[0].children.length,0);
  ui.requests[1].resolve(registers(2,11));await flush();
  assert.equal(ui.el('register-table').tBodies[0].children[0].children[2].textContent,11);
});

test('calibration firmware discovery and disconnected sessions defer automatic reads',async()=>{
  for (const change of [{calibration:{state:'running'}},{calibration:{active:true}},
    {maintenance:{state:'running'}},{scanning:3},{source:'capture'}]) {
    const ui=fixture();ui.set(state(change));assert.equal(ui.requests.length,0);
    assert.equal(ui.el('read-registers').disabled,true);
    ui.set(state());assert.equal(ui.requests.length,1);
    ui.requests[0].resolve(registers());await flush();assert.equal(ui.requests.length,1);
  }
});

test('a failed automatic read waits for explicit refresh and a double click cannot duplicate it',async()=>{
  const ui=fixture();ui.set(state());ui.requests[0].reject(new Error('Disconnected'));await flush();
  ui.run('render();render()');assert.equal(ui.requests.length,1);
  assert.match(ui.el('notification').textContent,/Response lost for registers/);
  const pending=ui.el('read-registers').onclick();ui.el('read-registers').onclick();
  assert.equal(ui.requests.length,2);
  ui.requests[1].resolve(registers());await pending;await flush();assert.equal(ui.requests.length,2);
  assert.equal(ui.el('read-registers').disabled,false);
  assert.equal(ui.el('notification').textContent,'');
});

test('leaving and reentering during one request consumes that request without a second read',async()=>{
  const ui=fixture();ui.set(state());ui.run("state.view='monitor';render();state.view='devices';render()");
  ui.requests[0].resolve(registers());await flush();assert.equal(ui.requests.length,1);
  assert.equal(ui.run('state.view'),'devices');
});
