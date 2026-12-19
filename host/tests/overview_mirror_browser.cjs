// Offline DOM/layout proof. All requests are fulfilled from local static files or rejected.
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const {chromium}=require(process.argv[2] || 'playwright');
const root=path.resolve(__dirname,'../..'),assets=path.join(root,'host/static');
const output=path.join(root,'build/group-mirror-preview');
fs.mkdirSync(output,{recursive:true});
(async()=>{
  const browser=await chromium.launch({headless:true});
  try {
    const page=await browser.newPage({viewport:{width:1280,height:900}}), errors=[];
    page.on('pageerror',error=>errors.push(error.message));
    await page.route('**/*',route=>{
      const url=new URL(route.request().url());
      if(url.origin!=='http://mirror-preview.test') return route.abort();
      if(url.pathname==='/') {
        const html=fs.readFileSync(path.join(assets,'index.html'),'utf8').replace(/<script\b[^>]*>[\s\S]*?<\/script>/g,'')
          .replace('{{STUDIO_BUILD}}','0.1.94 · Offline preview');
        return route.fulfill({body:html,contentType:'text/html'});
      }
      const name=url.pathname.slice(1);
      if(!/^[\w-]+\.css$/.test(name)) return route.abort();
      return route.fulfill({body:fs.readFileSync(path.join(assets,name)),contentType:'text/css'});
    });
    await page.goto('http://mirror-preview.test/');
    await page.evaluate(()=>{
      const feedback={updated:Date.now()/1000,mode:0,mode_options:[0],torque:1,lock:1,alarm:0,pending:0,
        loop:0,current:1,limit:120,acceleration:35,resolution:1,config:4,min_position:0,max_position:4095,
        position:1024,goal_position:1024,goal_speed:683,voltage:12,temperature:25,speed_divisor:50,
        max_profile_speed:3250,current_limit:500,max_acceleration:50,default_acceleration:50};
      const devices=[{id:1,uid:'one',model:'9.3',source_firmware:{version:'0.5.27'}},{id:2,model:'9.3'}];
      window.state={source:'live',port:'offline-fixture',view:'monitor',selected:1,devices,
        group_mirror_control:3,telemetry_fresh:true,angle_references:{},details:{},
        overview:{...feedback,id:1},monitor_nodes:devices.map(d=>({id:d.id,overview:{...feedback,id:d.id,
          position:d.id*1024,goal_position:d.id*1024},
          telemetry_fresh:true,control:{mode_options:[0],position_min_deg:0,position_max_deg:4095*360/4096,
            speed_min_deg_s:4.4,speed_max_deg_s:285.64}}))};
      window.calls=[];window.api=async(name,args)=>{
        calls.push({name,args});
        if(name==='set_reference') for(const n of state.monitor_nodes) if(args.ids.includes(n.id))
          state.angle_references[n.id]={counts:n.overview.position,angle_degrees:args.degrees,token:'zero-'+n.id};
        if(name==='group_stop') for(const n of state.monitor_nodes) if(args.ids.includes(n.id)) n.overview.torque=0;
        return {};
      };
      window.notice=()=>{};window.fmt=(value,digits=2)=>Number(value).toFixed(digits);
      window.refresh=async()=>window.render();
    });
    await page.addScriptTag({path:path.join(assets,'angle-units.js')});
    await page.addScriptTag({path:path.join(assets,'overview.js')});
    await page.evaluate(()=>{
      window.render=()=>{for(const n of state.monitor_nodes)n.overview.updated=Date.now()/1000;
        state.overview=state.monitor_nodes[0].overview;Overview.render(state,state.devices[0],false,false);};
      render();
    });
    await page.locator('#ov-reference-value').fill('0');await page.locator('#ov-reference').click();
    await page.evaluate(()=>{Object.assign(state.monitor_nodes[0].overview,{position:1081,goal_position:1082});render();});
    await page.getByRole('checkbox',{name:'Control ID 1',exact:true}).uncheck();
    await page.getByRole('checkbox',{name:'Control ID 2',exact:true}).check();
    await page.locator('#ov-reference-value').fill('0');await page.locator('#ov-reference').click();
    await page.getByRole('checkbox',{name:'Control ID 1',exact:true}).check();
    await page.locator('#ov-target').fill('176');
    await page.locator('#ov-mirror-toggle').click();
    assert.equal(await page.locator('#ov-target').inputValue(),'0.00');
    assert.equal(await page.getByRole('spinbutton',{name:'Center for ID 1',exact:true,includeHidden:true}).inputValue(),'90.00');
    assert.equal(await page.getByRole('spinbutton',{name:'Center for ID 2',exact:true,includeHidden:true}).inputValue(),'180.00');
    assert.deepEqual(await page.locator('[data-reading=actual]').allTextContents(),['+5.01°','0.00°']);
    assert.equal(await page.locator('[data-reading=error]').first().textContent(),'−0.088°');
    await page.locator('#ov-target').fill('5');
    await page.locator('#ov-speed').fill('60');
    assert.deepEqual(await page.evaluate(()=>calls.map(c=>[c.name,c.args.ids])),[['set_reference',[1]],['set_reference',[2]]]);
    assert.deepEqual(await page.locator('#ov-mirror-members td:last-child').allTextContents(),['95.00°','175.00°']);
    assert.deepEqual(await page.locator('[data-reading=draft]').allTextContents(),['+5.00°','+5.00°']);
    await page.locator('#overview-console').screenshot({path:path.join(output,'desktop.png')});
    await page.locator('#ov-mirror-move').click();
    assert.equal(await page.evaluate(()=>calls.at(-1).name),'group_mirror_move_v3');
    assert.equal(await page.evaluate(()=>calls.at(-1).args.offset_deg),5);
    assert.equal(await page.evaluate(()=>calls.at(-1).args.shortest),true);
    await page.locator('#ov-target').fill('-5');
    await page.locator('#ov-target').press('Enter');
    assert.equal(await page.evaluate(()=>calls.at(-1).args.offset_deg),-5);
    await page.locator('#ov-mirror-zero').click();
    assert.equal(await page.evaluate(()=>calls.at(-1).args.offset_deg),0);
    await page.locator('#ov-mirror-shortest').uncheck();
    await page.locator('#ov-target').fill('-100');
    assert.equal(await page.locator('#ov-mirror-move').isDisabled(),true);
    await page.locator('#ov-mirror-shortest').check();await page.locator('#ov-target').fill('360');
    assert.deepEqual(await page.locator('[data-reading=draft]').allTextContents(),['0.00°','0.00°']);
    await page.locator('#ov-target').fill('5');
    await page.setViewportSize({width:390,height:900});
    await page.locator('#overview-console').screenshot({path:path.join(output,'mobile.png')});
    assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),true);
    await page.locator('#ov-stop').click();
    assert.equal(await page.evaluate(()=>calls.at(-1).name),'group_stop');
    assert.deepEqual(errors,[]);
    fs.writeFileSync(path.join(output,'result.json'),JSON.stringify({passed:true,errors,calls:await page.evaluate(()=>calls)},null,2));
    console.log('Offline mirror UI passed; screenshots and mock requests: '+output);
  } finally {await browser.close();}
})().catch(error=>{console.error(error);process.exitCode=1;});
