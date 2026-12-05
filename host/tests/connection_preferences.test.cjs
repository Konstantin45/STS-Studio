const test=require('node:test'),assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const source=fs.readFileSync(path.join(__dirname,'../static/studio.js'),'utf8');
function page(saved=new Map(), version='0.1.55') {
  const nodes=new Map(),calls=[];
  const el=id=>{
    if(!nodes.has(id)) nodes.set(id,{value:id==='node'?'1':'',textContent:'',hidden:true});
    return nodes.get(id);
  };
  const storage={getItem:k=>saved.get(k)??null,setItem:(k,v)=>saved.set(k,v)};
  const ctx=vm.createContext({document:{getElementById:el,querySelector:()=>({textContent:version}),querySelectorAll:()=>[]},
    location:{hash:'',reload:()=>calls.push('reload')},window:{addEventListener(){}},
    sessionStorage:storage,localStorage:storage,CalibrationGuide:{onStageChange(){}},
    ShaftChart:{calibrationFeed:()=>()=>null,recentPoints:p=>p},fetch:async()=>({ok:true,json:async()=>ctx.reply})});
  if (!ctx.ShaftChart) ctx.ShaftChart={calibrationFeed:()=>()=>null};
  vm.runInContext(source,ctx);
  return {el,calls,ctx,run:s=>vm.runInContext(s,ctx)};
}
test('selected ID survives page reload and disconnect without replacing an offline draft',()=>{
  const saved=new Map(),first=page(saved);
  first.run("state={source:'live',selected:2};rememberSelectedId()");
  assert.equal(first.el('node').value,'2');
  const reopened=page(saved);
  assert.equal(reopened.el('node').value,'2');
  reopened.el('node').value='3';
  reopened.run("state={source:'empty',selected:null};rememberSelectedId()");
  assert.equal(reopened.el('node').value,'3');
  reopened.run("state={source:'live',selected:7};rememberSelectedId()");
  assert.equal(page(saved).el('node').value,'7');
});
test('ID zero persists and unavailable or invalid storage retains the default',()=>{
  assert.equal(page(new Map([['sts-last-id','0']])).el('node').value,'0');
  for(const value of ['','-1','254','NaN','2.5'])
    assert.equal(page(new Map([['sts-last-id',value]])).el('node').value,'1');
});
test('a changed host version reloads assets before rendering new state; no device command is resent',async()=>{
  const ui=page();
  ui.ctx.reply={studio_version:'0.1.56',trace:{points:[]}};
  ui.run("render=()=>{throw Error('old renderer must not run')}");
  await ui.run('refresh()');
  assert.deepEqual(ui.calls,['reload']);
});
