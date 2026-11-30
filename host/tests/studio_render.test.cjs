const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const source=fs.readFileSync(path.join(__dirname,'../static/studio.js'),'utf8');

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
