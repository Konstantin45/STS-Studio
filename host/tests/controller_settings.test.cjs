const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const source=fs.readFileSync(path.join(__dirname,'../static/controller-settings.js'),'utf8');

test('map contribution distinguishes full signed telemetry from ambiguous legacy byte',async()=>{
  for(const exact of [false,true]){
    const nodes=new Map(),values=new Map(),calls=[];
    function node(id){return {id,value:'21',getClientRects:()=>[{}],querySelectorAll:()=>[],
      setAttribute(){},closest(){return {};},addEventListener(){}};}
    const el=id=>{if(!nodes.has(id))nodes.set(id,node(id));return nodes.get(id);};
    const row={uid:'unit',torque:0,operating_mode:0,lock:1,alarm:0,saved:null,native:{},
      dual:{mode:1,map_percent:100,map_pwm:exact?-254:null,map_pwm_exact:exact,legacy_map_pwm:2,fault:0}};
    const context=vm.createContext({state:{view:'calibration',port:'test',selected:1,
      devices:[{id:1,uid:'unit',model:'9.3'}]},report:null,$:el,
      fields:(element,rows)=>values.set(element.id,rows),
      document:{addEventListener(){}},performance:{now:()=>0},
      api:async(command,args)=>{calls.push(command);return row;}});
    vm.runInContext(source+'\nControllerSettings.render()',context);
    await new Promise(resolve=>setImmediate(resolve));
    const text=values.get('controller-values').find(([label])=>label==='Rotor map contribution')[1];
    assert.equal(text,exact?'-254 PWM':'Full range unavailable · legacy 8-bit value 2');
    assert.deepEqual(calls,['controller_status']);
  }
});
