const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const source=fs.readFileSync(path.join(__dirname,'../static/studio.js'),'utf8');
const units=fs.readFileSync(path.join(__dirname,'../static/angle-units.js'),'utf8');
const html=fs.readFileSync(path.join(__dirname,'../static/index.html'),'utf8');
function chartElements(el,node) {
  el('chart-motor').parentElement=node();
  const roles=[...html.match(/<template id="monitor-chart-template">([\s\S]+?)<\/template>/)[1].matchAll(/data-chart="(\w+)"/g)].map(m=>m[1]);
  el('monitor-chart-template').content={firstElementChild:{cloneNode(){
    const article=node(), actions=node();
    const fields=roles.map(role=>{const field=node();field.dataset.chart=role;field.parentElement=actions;return field;});
    actions.append=(child)=>{child.parentElement=actions;};
    article.querySelectorAll=()=>fields;article.contains=child=>child.parentElement===actions;
    article.remove=()=>{const cards=el('monitor-charts').children;cards.splice(cards.indexOf(article),1);};
    return article;
  }}};
  const stack=el('monitor-charts');
  stack.insertBefore=function(child,next) {
    if (this.children.includes(child)) this.children.splice(this.children.indexOf(child),1);
    this.children.splice(next?this.children.indexOf(next):this.children.length,0,child);
  };
}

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
  chartElements(el,node);
  const ctx=vm.createContext({document:{querySelector:()=>null,getElementById:el,createElement:node,querySelectorAll:()=>[]},
    location:{hash:''},window:{addEventListener(){}},sessionStorage:storage,localStorage:storage,queueMicrotask,
    Overview:{render:(...args)=>renders.push(args)},ControllerSettings:{render(){}},
    ShaftChart:{calibrationFeed:()=>()=>null,draw:()=>null},StudioLayout:{viewChanged(){},update(){},stageLabel:x=>x},
    CalibrationGuide:{onStageChange(){},render(){},isReset:()=>false}});
  if (!ctx.ShaftChart) ctx.ShaftChart={calibrationFeed:()=>()=>null};
  vm.runInContext(units+'\n'+source,ctx);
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

test('Overview charts keep ID order, device clocks, output-only provenance and independent pauses',()=>{
  const nodes=new Map(),draws=[];
  const node=()=>({dataset:{},children:[],setAttribute(k,v){this[k]=v;},append(){},});
  const el=id=>{if (!nodes.has(id)) nodes.set(id,node());return nodes.get(id);};
  chartElements(el,node);
  const ctx=vm.createContext({$:el,angleMode:'fit',fmt:v=>String(v),ShaftChart:{draw(canvas,points,hover,mode,end) {
    draws.push({canvas,points,hover,end});return {latest:[points.at(-1)?.[1],points.at(-1)?.[3]]};
  }}});
  vm.runInContext(units+'\n'+source.slice(source.indexOf('const monitorCards='),source.indexOf('function rememberSelectedId')),ctx);
  const a={points:[[2,20,2,10,0]],seconds:2,count:1,capture_id:'a'},b={points:[[null,null,60,270,0]],seconds:60,count:1,
    capture_id:'b',time_basis:'host_receipt',output_frame:'servo'};
  ctx.state={source:'live',port:'test',selected:2,devices:[{id:2,model:'9.3',timed:0},{id:1,model:'9.3',source_firmware:{}}],monitor_nodes:[
    {id:2,trace:{points:[]},output_preview:b,telemetry_fresh:true},{id:1,trace:a,telemetry_fresh:true}]};
  const draw=()=>vm.runInContext('renderMonitorCharts()',ctx);
  const card=id=>vm.runInContext('monitorCards.get('+id+')',ctx);
  draw();
  assert.deepEqual(el('monitor-charts').children.map(c=>c.querySelectorAll()[0].textContent),['ID 1 · Shaft angles','ID 2 · Shaft angles']);
  assert.deepEqual(draws.map(d=>[d.points,d.end]),[[a.points,2],[b.points,60]]);
  assert.equal(card(2).ui.motorLegend.hidden,true);assert.equal(card(1).ui.motorLegend.hidden,false);
  assert.equal(card(2).ui.status.textContent,'Host receipt time');
  card(2).ui.pause.onclick();
  ctx.state.selected=1;
  ctx.state.monitor_nodes[0].output_preview={...b,seconds:61,points:[[null,null,61,271,0]]};
  ctx.state.monitor_nodes[1].trace={...a,seconds:3,points:[[3,30,3,12,0]]};
  draw();
  assert.equal(card(2).ui.output.textContent,'270°');assert.equal(card(1).ui.output.textContent,'12°');
  ctx.state.monitor_nodes[0].output_preview.capture_id='replacement';draw();
  assert.equal(card(2).ui.output.textContent,'271°');assert.equal(card(2).frozen,null);
  ctx.state.monitor_nodes[0].output_preview=null;draw();
  assert.equal(card(2).ui.motorLegend.hidden,true);assert.equal(card(2).ui.output.textContent,'—');
  vm.runInContext('AngleUnits.toggle()',ctx);draw();
  assert.equal(card(1).ui.motor.textContent,'1365 counts');
  assert.equal(card(1).ui.output.textContent,'137 counts');
  ctx.state.devices=[{id:1}];draw();assert.equal(el('monitor-charts').children.length,1);
  ctx.state={source:'file',name:'Imported file',trace:b,devices:[]};draw();
  assert.equal(el('monitor-charts').children.length,1);
  assert.equal(vm.runInContext("monitorCards.has('recording')",ctx),true);
});


test('history listing never opens the newest report in place of the selected or reset view',async()=>{
  const nodes=new Map(),calls=[];
  function node(){return {value:'',children:[],hidden:true,dataset:{},style:{},classList:{toggle(){}},
    setAttribute(){},addEventListener(){},add(v){this.children.push(v);},append(...v){this.children.push(...v);},replaceChildren(...v){this.children=v;this.value=v[0]?.value || '';},
    querySelector(){return node();},querySelectorAll(){return [];},tBodies:[{replaceChildren(){}}]};}
  const el=id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);};
  const storage={getItem(){return '';}};
  const ctx=vm.createContext({document:{querySelector:()=>null,getElementById:el,createElement:node,querySelectorAll:()=>[]},
    location:{hash:''},window:{addEventListener(){}},sessionStorage:storage,localStorage:storage,
    Option:function(text,value){this.text=text;this.value=value;},
    StudioLayout:{stageLabel:x=>x},CalibrationGuide:{onStageChange(){},loadHistory(){},isReset:()=>false},
    fetch:async(_,options)=>{const {command}=JSON.parse(options.body);calls.push(command);
      return {ok:true,json:async()=>({runs:[{uid:'unit',id:1,run_id:'newest',stage:'rotor',completed_at:'2026-01-01T12:00:00Z'}]})};}});
  if (!ctx.ShaftChart) ctx.ShaftChart={calibrationFeed:()=>()=>null};
  vm.runInContext(units+'\n'+source,ctx);
  for(const analysis of [{},{state:'running',archive:{uid:'unit',run_id:'older-selected'}}]){
    vm.runInContext('archiveScope="";state={analysis:'+JSON.stringify(analysis)+'}',ctx);
    await vm.runInContext("updateHistory({id:1,uid:'unit'},{state:'idle'},false)",ctx);
    assert.equal(el('archive-run').value,'');
  }
  assert.deepEqual(calls,['archive_list','archive_list']);
});

test('Recorded run menu follows the selected test both ways and excludes other devices',()=>{
  const nodes=new Map();let stage='fixed_output',seen='clamp-2';
  const el=id=>{if(!nodes.has(id))nodes.set(id,{dataset:{},children:[],replaceChildren(...v){this.children=v;},add(v){this.children.push(v);}});return nodes.get(id);};
  const records=[['clamp-1',['fixed_output']],['clamp-2',['fixed_output']],['stops',['stop_contact']],
    ['lever',['lever_load']],['sequence',['drive','controller']]].map(([run_id,recorded_stages])=>({id:1,uid:'unit',stage:'sequence',run_id,recorded_stages,completed_at:'2026-12-04T12:00:00Z',outcome:'recorded'}));
  records.push({...records[0],uid:'another',run_id:'foreign'});
  const ctx=vm.createContext({$:el,archiveData:records,state:{devices:[{id:1,uid:'unit'}],selected:1,analysis:{archive:{run_id:'lever'}}},
    CalibrationGuide:{inspectedStage:()=>stage,inspectedRun:()=>seen},StudioLayout:{stageLabel:x=>x},Option:function(text,value){this.text=text;this.value=value;}});
  vm.runInContext(source.slice(source.indexOf('function renderArchiveMenu('),source.indexOf('const observeCalibration=')),ctx);
  const values=()=>el('archive-run').children.map(o=>o.value).filter(Boolean);
  for(let i=0;i<2;i++){
    stage='fixed_output';seen='clamp-2';vm.runInContext('renderArchiveMenu()',ctx);
    assert.deepEqual(values(),['clamp-1','clamp-2']);assert.equal(el('archive-run').value,'clamp-2');
    stage='stop_contact';seen='stops';vm.runInContext('renderArchiveMenu()',ctx);
    assert.deepEqual(values(),['stops']);assert.equal(el('archive-run').value,'stops');
    stage='drive';seen='sequence';vm.runInContext('renderArchiveMenu()',ctx);assert.deepEqual(values(),['sequence']);
  }
  stage='rotor';seen=null;vm.runInContext('renderArchiveMenu()',ctx);
  assert.equal(el('archive-run').disabled,true);assert.equal(el('archive-run').value,'');
});
