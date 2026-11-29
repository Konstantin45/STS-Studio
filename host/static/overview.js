'use strict';
const Overview = (() => {
  const el=id=>document.getElementById(id);
  const names=['Position','Speed','PWM','Multi-turn','Current'];
  let current=null, device=null, scope='', lastMode='', lastLoop='', lastSetting='', sending=false, queuedRelease=false;
  const text=(id,value)=>{el(id).textContent=value;};
  const number=(id)=>Number(el(id).value);
  const modeNumber=()=>current?.mode ?? 0;
  const settingAddress=()=>number('ov-setting');
  const speedScale=()=>current && current.loop===1 && current.mode===0 ? 360/4096*((current.config&4)?1:50):1;
  const rawSpeed=()=>Math.round(number('ov-speed')/speedScale());
  const dial=el('ov-angle'), fader=el('ov-fader'), target=el('ov-target'), speed=el('ov-speed');
  let dragging=null, draftUntil=0;
  function paintDraft() {
    const valid=target.value!=='' && target.validity.valid && !!current && modeNumber()===0;
    const degrees=valid?Number(target.value):0;
    const live=current && modeNumber()===0 && Date.now()/1000-current.updated<4;
    const actual=live?(current.position*360/4096).toFixed(2)+'°':'—';
    const draft=valid?degrees.toFixed(2)+'°':'—';
    const editing=!!live && (dragging!==null || performance.now()<draftUntil || document.activeElement===target);
    dial.classList.toggle('editing',editing);
    dial.style.setProperty('--draft-angle',degrees+'deg');
    dial.setAttribute('aria-valuenow',String(degrees));
    dial.setAttribute('aria-valuetext',valid?degrees.toFixed(2)+' degrees':'No target');
    text('ov-dial-caption',editing?'Target':'Actual position');
    text('ov-angle-value',editing?draft:actual);
    text('ov-angle-actual',editing?'Actual '+actual:'Target '+draft);
    fader.min=1;
    fader.max=Math.max(1,Math.floor((Number(speed.max)||4095)/speedScale()));
    fader.value=rawSpeed();
    fader.setAttribute('aria-valuetext',speed.value+(speedScale()===1?' native speed units':' degrees per second'));
  }
  function draftAngle(value) {
    draftUntil=performance.now()+1400;
    const step=360/4096;
    const next=Number((Math.round(value/step)*step).toFixed(3));
    target.value=String(Math.max(Number(target.min),Math.min(Number(target.max),next)));
    paintDraft();
  }
  function pointerAngle(event) {
    const b=dial.getBoundingClientRect();
    const x=event.clientX-b.left-b.width/2, y=event.clientY-b.top-b.height/2;
    if (Math.hypot(x,y)<b.width*.24) return false;
    draftAngle((Math.atan2(x,-y)*180/Math.PI+360)%360);
    return true;
  }
  dial.onpointerdown=event=>{
    if (dial.getAttribute('aria-disabled')==='true' || !event.isPrimary || event.button!==0 || !pointerAngle(event)) return;
    event.preventDefault();dial.focus();dial.setPointerCapture(event.pointerId);dragging=event.pointerId;
  };
  dial.onpointermove=event=>{if(dragging===event.pointerId && dial.getAttribute('aria-disabled')==='false') pointerAngle(event);};
  dial.onpointerup=dial.onpointercancel=dial.onlostpointercapture=()=>{dragging=null;};
  dial.onkeydown=event=>{
    if (dial.getAttribute('aria-disabled')==='true') return;
    const lo=Number(target.min), hi=Number(target.max);
    let angle=Number(target.value)||0;
    if (event.key==='Home') angle=lo;
    else if (event.key==='End') angle=hi;
    else {
      const dir={ArrowRight:1,ArrowUp:1,ArrowLeft:-1,ArrowDown:-1}[event.key];
      if (!dir) return;
      angle+=dir*(event.shiftKey?10:1);
      if (lo===0 && hi===4095*360/4096) angle=(angle+360)%360;
    }
    event.preventDefault();draftAngle(angle);
  };
  function displaySpeed(value) {
    return String(Math.max(Number(speed.min),Math.min(Number(speed.max),Number(value.toFixed(3)))));
  }
  fader.oninput=()=>{if(!fader.disabled){speed.value=displaySpeed(Number(fader.value)*speedScale());paintDraft();}};
  target.oninput=()=>{draftUntil=performance.now()+1400;paintDraft();};
  target.onfocus=target.onblur=speed.oninput=paintDraft;
  function render(s, selected, calActive, maintaining) {
    device=selected;
    current=s.source==='live' && s.overview?.id===selected?.id && !s.overview?.error && s.overview?.updated ? s.overview : null;
    const online=s.source==='live' && selected?.model==='9.3';
    const fresh=current && Date.now()/1000-current.updated<4 && !s.scanning;
    const allow=Boolean(fresh && !calActive && !maintaining && !sending);
    const mode=modeNumber(), position=mode===0, step=mode===3;
    const supported=Boolean(current?.mode_options?.length);
    const released=allow && current.torque===0 && current.lock===1 && !current.alarm && !current.pending;
    const held=allow && current.torque===1 && !current.alarm && !current.pending && current.lock===1;
    const stamp=[s.port,selected?.uid,selected?.id,mode].join('/');
    text('ov-device',fresh?(position?'Position command':names[mode]+' command'):'Servo controls');
    const diagnostic=s.overview?.error || s.error;
    text('ov-status',calActive?'Calibration owns the drive':maintaining?'Firmware update in progress':!online?
      'Select a connected servo':!fresh?diagnostic || 'Waiting for servo feedback':
      ['Servo ID '+selected.id, step?'Remaining '+current.position+' counts':'Last read '+(current.position*360/4096).toFixed(2)+'°',current.torque===0?'Torque released':current.torque===1?'Torque enabled':'Torque register '+current.torque,
        current.alarm?'Alarm 0x'+current.alarm.toString(16):null,current.loop_fault?'Loop fault '+current.loop_fault:null].filter(Boolean).join(' · '));
    const currentSense=mode===4?current?.current_peak:current?.current;
    text('ov-current',fresh && currentSense!=null?currentSense+(mode===4?' peak ADC':supported?' ADC':' counts'):'—');
    el('ov-current').parentElement.title=mode===4?'ON-phase current peak, register 73. Used by the current controller.':
      'Current-sense register 69. On the modified board this is a baseline-relative ADC reading.';
    text('ov-voltage',fresh?current.voltage.toFixed(1)+' V':'—');
    text('ov-temp',fresh?current.temperature+' °C':'—');
    const duty=s.details?.applied_pwm;
    text('ov-output',fresh?(Number.isFinite(duty)?duty+' PWM':current.load+' load units'):'—');
    text('ov-speed-feedback',fresh?current.speed+' STS':'—');
    text('ov-limit-value',fresh?(current.limit/10).toFixed(1)+'%':'—');
    const safeMode=position || supported && mode>=1 && mode<=4;
    el('ov-release').disabled=!online || calActive || maintaining || Boolean(s.scanning);
    el('ov-arm').disabled=!released || !safeMode || (!position && (current.limit<=0 || (mode===4 && current.current==null)));
    el('ov-go').disabled=!held || !safeMode;
    text('ov-arm',position?'Hold current position':'Enable at zero');
    text('ov-go',position?'Move to target':step?'Move by step':'Set drive');
    const unit= ['Target (°)','Signed speed (STS)','Signed PWM','Relative step (counts)','Signed current (ADC)'][mode] || 'Setpoint';
    text('ov-target-label',unit);
    el('ov-speed-field').hidden=!(position || step);
    const scale=speedScale();
    el('ov-speed-field').firstChild.textContent='Speed limit ('+(scale===1?'STS':'°/s')+')';
    const speed=el('ov-speed'), target=el('ov-target');
    target.disabled=!allow; speed.disabled=!allow || !(position||step);
    if (scope!==stamp+'/'+scale && fresh) {
      scope=stamp+'/'+scale;
      target.step=position?'any':'1';
      let bound=[0,32767,Math.min(1000,current.limit),32766,Math.min(1023,current.current_limit)][mode] || 0;
      target.min=position?current.min_position*360/4096:-bound;
      target.max=position?current.max_position*360/4096:bound;
      target.value=position?String(current.position*360/4096):'0';
      speed.min=scale;speed.max=scale===1?4095:4095*360/4096;speed.step=scale===1?'1':'any';
      speed.value=displaySpeed(scale*Math.max(1,Math.min(4095,Math.abs(current.goal_speed)||64)));
    }
    if (!online) scope='';
    el('ov-dials').hidden=!position;
    const dialEnabled=allow && position && Number(target.max)>Number(target.min);
    dial.setAttribute('aria-disabled',String(!dialEnabled));
    dial.tabIndex=dialEnabled?0:-1;
    dial.setAttribute('aria-valuemin',target.min||'0');
    dial.setAttribute('aria-valuemax',target.max||String(4095*360/4096));
    dial.style.setProperty('--actual-angle',fresh&&position?current.position*360/4096+'deg':'0deg');
    fader.disabled=!dialEnabled;
    paintDraft();
    const mk=stamp+'/'+mode, lk=stamp+'/'+current?.loop;
    if (current && mk!==lastMode) {el('ov-mode').value=mode;lastMode=mk;}
    if (current && lk!==lastLoop) {el('ov-loop').value=current.loop ?? 0;lastLoop=lk;}
    el('ov-mode').disabled=!(released && supported);
    el('ov-mode-apply').disabled=el('ov-mode').disabled || number('ov-mode')===mode;
    el('ov-loop').disabled=!(released && supported && position && current.loop!=null && !current.loop_fault);
    el('ov-loop-apply').disabled=el('ov-loop').disabled || number('ov-loop')===current?.loop;
    const address=settingAddress();
    const setting=address===48?(current?.limit ?? 0)/10:current?.acceleration ?? 0;
    const id=stamp+'/'+address+'/'+setting;
    const input=el('ov-setting-value');
    if (id!==lastSetting) {input.value=fresh?setting:'';input.max=address===48?100:254;input.step=address===48?.1:1;lastSetting=id;}
    el('ov-setting').disabled=!released;input.disabled=!released;
    el('ov-setting-apply').disabled=!released || !input.value || number('ov-setting-value')===setting;
    text('ov-hint',!fresh?'':position?'Device goal '+(current.goal_position*360/4096).toFixed(2)+'°':
      step?'Each command adds a relative step.':mode===4?'Peak-current ADC goal persists until Release.':'Setpoint persists until Release.');
  }
  async function command(name,args) {
    if (!device) return;
    if (sending) { if (name==='release') queuedRelease=true; return; }
    const addressed={id:device.id,uid:device.uid};
    sending=true;
    try {
      await api(name,{...addressed,...args});
      notice('');
    } catch (error) { notice(error.message); }
    finally {
      if (queuedRelease) {
        queuedRelease=false;
        try { await api('release',{...addressed,keep_view:true}); } catch (error) { notice(error.message); }
      }
      sending=false;await refresh();
    }
  }
  el('ov-mode-form').onsubmit=e=>{e.preventDefault();if(current)command('operating_mode_set',{expected:current.mode,value:number('ov-mode')});};
  el('ov-loop-form').onsubmit=e=>{e.preventDefault();if(current)command('control_loop_set',{expected:current.loop,value:number('ov-loop')});};
  el('ov-mode').onchange=el('ov-loop').onchange=el('ov-setting').onchange=el('ov-setting-value').oninput=()=>{if(state)window.render();};
  el('ov-release').onclick=()=>command('release',{keep_view:true});
  el('ov-arm').onclick=()=>modeNumber()===0?command('hold',{speed:rawSpeed(),keep_view:true}):command('drive_arm',{mode:modeNumber()});
  el('ov-motion').onsubmit=e=>{
    e.preventDefault();
    if (modeNumber()===0) command('move',{position:Math.round(number('ov-target')*4096/360),speed:rawSpeed(),keep_view:true});
    else command('drive_set',{mode:modeNumber(),value:number('ov-target'),speed:rawSpeed(),request_id:crypto.randomUUID()});
  };
  el('ov-setting-form').onsubmit=e=>{
    e.preventDefault();if(!current)return;
    const address=settingAddress(), value=number('ov-setting-value');
    command('register_set',{address,expected:address===48?current.limit:current.acceleration,value:address===48?Math.round(value*10):value,keep_view:true});
  };
  return {render};
})();
