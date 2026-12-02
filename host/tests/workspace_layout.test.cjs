const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const source=fs.readFileSync(path.join(__dirname,'../static/workspace.js'),'utf8');
const css=fs.readFileSync(path.join(__dirname,'../static/workspace.css'),'utf8');

function fixture(){
  const nodes=new Map();
  const el=id=>{
    if(!nodes.has(id))nodes.set(id,{id,hidden:true,dataset:{},options:[],selectedOptions:[],value:''});
    return nodes.get(id);
  };
  el('calibration').hidden=false;
  const layout=vm.runInNewContext(source+'\nStudioLayout',{
    document:{getElementById:el,addEventListener(){}},CalibrationGuide:{inspectedStage:()=> 'rotor'}});
  return {el,layout};
}

test('guided status card disappears only when all its useful live content is absent',()=>{
  const {el,layout}=fixture();
  el('guided-live').hidden=false;
  el('guided-error').hidden=false;
  el('wizard-interruption').hidden=false;
  layout.update({guided:true},{},true);
  assert.equal(el('run-controls').hidden,true);
  assert.equal(el('guided-error').hidden,false);
  assert.equal(el('wizard-interruption').hidden,false);
  for(const content of ['guided-live-models','guided-live-encoders']){
    el(content).hidden=false;
    layout.update({guided:true},{},true);
    assert.equal(el('run-controls').hidden,false);
    el(content).hidden=true;
  }
  layout.update({guided:false},{},true);
  assert.equal(el('run-controls').hidden,false);
  layout.update({guided:true},{},false);
  assert.equal(el('run-controls').hidden,true);
});

test('selected tests retain every graph and convert raw PWM only in their display copies',()=>{
  const {el,layout}=fixture();
  const plots=[{title:'Drive',x_unit:'s',y_unit:'signed PWM',series:[{name:'PWM',x:[0,1,2],y:[-60,null,50]}]},
    {title:'Rotor',x_unit:'fold',y_unit:'RMSE (PWM counts)',series:[{name:'Error',x:[1,2],y:[12,10]}]},
    {title:'Percent',x_unit:'PWM (%)',y_unit:'PWM RMS (%)',series:[{name:'RMS',x:[5,6],y:[1.2,1]}]}];
  const original=JSON.stringify(plots);
  for(const id of ['live-plots','analysis-plots']){
    const shown=layout.plot(el(id),plots);
    assert.equal(shown.length,3);
    assert.equal(shown[0].y_unit,'PWM (%)');
    assert.deepEqual(Array.from(shown[0].series[0].y),[-6,null,5]);
    assert.deepEqual(Array.from(shown[1].series[0].y),[1.2,1]);
    assert.equal(shown[2],plots[2]);
    assert.equal(JSON.stringify(plots),original);
  }
  assert.equal(layout.stageLabel('drive-1-50'),'Motor response · 5% PWM · repeat 1');
});

test('chart grid has two desktop columns and one narrow column; elapsed time is aligned right',()=>{
  assert.match(css,/#calibration \.result-plots\s*\{[^}]*grid-template-columns:repeat\(2,minmax\(0,1fr\)\)/);
  assert.match(css,/@media\(max-width:979px\)\s*\{\s*#calibration \.result-plots\s*\{[^}]*grid-template-columns:minmax\(0,1fr\)/);
  assert.match(css,/#guided-time\s*\{[^}]*margin-inline-start:auto[^}]*font-size:16px[^}]*font-variant-numeric:tabular-nums/);
});

test('narrow calibration rail wraps later groups instead of hiding manual checks offscreen',()=>{
  const tablet=css.match(/@media\(max-width:979px\)\s*\{\s*#wizard-rail\s*\{([^}]+)\}/)?.[1];
  assert.match(tablet,/grid-auto-flow:row/);
  assert.match(tablet,/grid-template-columns:repeat\(auto-fit,minmax\(min\(135px,100%\),1fr\)\)/);
  assert.match(tablet,/overflow-x:visible/);
  const phone=css.match(/@media\(max-width:640px\)\s*\{\s*#wizard-rail\s*\{([^}]+)\}/)?.[1];
  assert.match(phone,/grid-template-columns:repeat\(2,minmax\(0,1fr\)\)/);
  assert.doesNotMatch(tablet+phone,/grid-auto-columns/);
});
