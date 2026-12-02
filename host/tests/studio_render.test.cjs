const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const source=fs.readFileSync(path.join(__dirname,'../static/studio.js'),'utf8');

test('live measurements shell is visible only for selected plots, including source artifacts',()=>{
  const nodes=new Map(),drawn=[];let selected=null;
  const el=id=>{if(!nodes.has(id))nodes.set(id,{hidden:false});return nodes.get(id);};
  const ctx=vm.createContext({$:el,StudioLayout:{stageLabel:x=>x},renderPlots:(_,plots)=>drawn.push(plots),
    CalibrationGuide:{inspectedStage:()=> 'range',activeStage:()=> 'range',stagePlots:plots=>selected ?? plots}});
  vm.runInContext(source.slice(source.indexOf('function renderLive('),source.indexOf('function renderAnalysis(')),ctx);
  const render=(cal,active=true)=>{ctx.cal=cal;ctx.active=active;vm.runInContext('renderLive(cal,active)',ctx);};
  render({run_id:'source-range',progress:.43});
  assert.equal(el('cal-run-view').hidden,true);assert.equal(el('run-live').hidden,true);assert.equal(drawn.length,0);
  selected=[{title:'Recorded range',series:[]}];render({run_id:'source-range'});
  assert.equal(el('cal-run-view').hidden,false);assert.equal(drawn.at(-1),selected);
  selected=[];render({run_id:'source-range'});assert.equal(el('cal-run-view').hidden,true);
  selected=null;render({live_plot:{points:[[0,0,0,0,0]],label:'range',stage:'range'}});
  assert.equal(el('cal-run-view').hidden,false);assert.equal(drawn.at(-1).length,3);
  render({},false);assert.equal(el('cal-run-view').hidden,true);
});

test('full Studio render keeps shared device controls valid in idle calibration and firmware states',()=>{
  const nodes=new Map();
  function node(){return {value:'',children:[],hidden:true,dataset:{},style:{},classList:{toggle(){}},
    setAttribute(){},addEventListener(){},append(...v){this.children.push(...v);},replaceChildren(...v){this.children=v;},
    querySelector(){return node();},querySelectorAll(){return [];},tBodies:[{replaceChildren(){}}]};}
  const el=id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);};
  const storage={getItem(){return '';}};
  const renders=[];
  const ctx=vm.createContext({document:{getElementById:el,createElement:node,querySelectorAll:()=>[]},
    location:{hash:''},window:{addEventListener(){}},sessionStorage:storage,localStorage:storage,queueMicrotask,
    Overview:{render:(...args)=>renders.push(args)},ControllerSettings:{render(){}},
    ShaftChart:{draw:()=>null},StudioLayout:{viewChanged(){},update(){},stageLabel:x=>x},
    CalibrationGuide:{onStageChange(){},render(){},isReset:()=>false}});
  vm.runInContext(source,ctx);
  const base={view:'monitor',source:'live',port:'test',selected:1,devices:[{id:1,uid:'test-unit',model:'9.3',caps:63,
    board:1,motor:1,output:2,timed:2,clock:6000000}],trace:{points:[],seconds:30,count:0},details:{},analysis:{}};
  for(const [calibration,maintenance,disabled] of [[{state:'idle'},{state:'idle'},false],
    [{state:'running'},{state:'idle'},true],[{state:'idle'},{state:'running'},true]]){
    vm.runInContext('state='+JSON.stringify({...base,calibration,maintenance})+';render()',ctx);
    assert.equal(el('apply-bus-id').disabled,disabled);
    assert.equal(el('read-registers').disabled,disabled);
    assert.equal(el('connection').disabled,disabled);
  }
  assert.equal(renders.length,3);
});


test('history listing never opens the newest report in place of the selected or reset view',async()=>{
  const nodes=new Map(),calls=[];
  function node(){return {value:'',children:[],hidden:true,dataset:{},style:{},classList:{toggle(){}},
    setAttribute(){},addEventListener(){},append(...v){this.children.push(...v);},replaceChildren(...v){this.children=v;this.value=v[0]?.value || '';},
    querySelector(){return node();},querySelectorAll(){return [];},tBodies:[{replaceChildren(){}}]};}
  const el=id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);};
  const storage={getItem(){return '';}};
  const ctx=vm.createContext({document:{getElementById:el,createElement:node,querySelectorAll:()=>[]},
    location:{hash:''},window:{addEventListener(){}},sessionStorage:storage,localStorage:storage,
    Option:function(text,value){this.text=text;this.value=value;},
    StudioLayout:{stageLabel:x=>x},CalibrationGuide:{onStageChange(){},loadHistory(){},isReset:()=>false},
    fetch:async(_,options)=>{const {command}=JSON.parse(options.body);calls.push(command);
      return {ok:true,json:async()=>({runs:[{uid:'unit',id:1,run_id:'newest',stage:'rotor',completed_at:'2026-01-01T12:00:00Z'}]})};}});
  vm.runInContext(source,ctx);
  for(const analysis of [{},{state:'running',archive:{uid:'unit',run_id:'older-selected'}}]){
    vm.runInContext('archiveScope="";state={analysis:'+JSON.stringify(analysis)+'}',ctx);
    await vm.runInContext("updateHistory({id:1,uid:'unit'},{state:'idle'},false)",ctx);
    assert.equal(el('archive-run').value,'');
  }
  assert.deepEqual(calls,['archive_list','archive_list']);
});
