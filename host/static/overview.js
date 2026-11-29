'use strict';
const Overview = (() => {
  const el=id=>document.getElementById(id);
  let current=null, device=null, scope='', lastMode='', lastLoop='', lastSetting='', sending=false, queuedRelease=false;
  const text=(id,value)=>{el(id).textContent=value;};
  const number=(id)=>Number(el(id).value);
  const modeNumber=()=>current?.mode ?? 0;
  const settingAddress=()=>number('ov-setting');
  const degreesPerCount=360/4096;
  function speedScale() {
    if (modeNumber()!==0) return 1;
    if (!current || current.config&4) return degreesPerCount;
    return current.loop===1?50*degreesPerCount:1;
  }
  const rawSpeed=()=>Math.round(number('ov-speed')/speedScale());
  const dial=el('ov-angle'), fader=el('ov-fader'), target=el('ov-target'), speed=el('ov-speed');
  let dragging=null, gestureScope=null;
  function clearGesture() {
    dragging=null;
    gestureScope=null;
  }
  function commitDial() {
    const submit=gestureScope!==null && gestureScope===scope && !el('ov-go').disabled &&
      !sending && modeNumber()===0 && state?.view==='monitor' && Date.now()/1000-current.updated<4;
    clearGesture();
    if (submit) el('ov-motion').requestSubmit(el('ov-go'));
  }
  function paintDraft() {
    const valid=target.value!=='' && target.validity.valid && !!current && modeNumber()===0;
    const degrees=valid?Number(target.value):0;
    const live=current && modeNumber()===0 && Date.now()/1000-current.updated<4;
    const actual=live?(current.position*360/4096).toFixed(2)+'°':'—';
    const draft=valid?degrees+'°':'—';
    dial.style.setProperty('--draft-angle',degrees+'deg');
    dial.setAttribute('aria-valuenow',String(degrees));
    dial.setAttribute('aria-valuetext',valid?degrees+' degrees':'No target');
    text('ov-angle-value',draft);
    text('ov-angle-actual','Actual '+actual);
    fader.min=speed.min;
    fader.max=speed.max;
    if (speed.value && speed.validity.valid) fader.value=speed.value;
    fader.setAttribute('aria-valuetext',fader.value+(speedScale()===1?' native speed units':' degrees per second'));
  }
  function draftAngle(value) {
    target.value=String(Math.max(Number(target.min),Math.min(Number(target.max),Math.round(value))));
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
    gestureScope=el('ov-go').disabled?null:scope;
  };
  dial.onpointermove=event=>{if(dragging===event.pointerId && dial.getAttribute('aria-disabled')==='false') pointerAngle(event);};
  dial.onpointerup=event=>{
    if (event.pointerId!==dragging) return;
    pointerAngle(event);
    commitDial();
  };
  dial.onpointercancel=dial.onlostpointercapture=dial.onblur=clearGesture;
  document.addEventListener('studio-view-changed',clearGesture);
  window.addEventListener('blur',clearGesture);
  const angleKeys={ArrowRight:1,ArrowUp:1,ArrowLeft:-1,ArrowDown:-1};
  dial.onkeydown=event=>{
    if (dial.getAttribute('aria-disabled')==='true' || dragging!==null) return;
    const lo=Number(target.min), hi=Number(target.max);
    let angle=Number(target.value)||0;
    if (event.key==='Home') angle=lo;
    else if (event.key==='End') angle=hi;
    else {
      const dir=angleKeys[event.key];
      if (!dir) return;
      angle+=dir*(event.shiftKey?10:1);
      if (current.min_position===0 && current.max_position===4095) angle=(angle+360)%360;
    }
    if (!event.repeat) gestureScope=el('ov-go').disabled?null:scope;
    event.preventDefault();draftAngle(angle);
  };
  dial.onkeyup=event=>{
    if (dragging===null && (event.key in angleKeys || event.key==='Home' || event.key==='End')) commitDial();
  };
  function displaySpeed(value) {
    return String(Math.max(Number(speed.min),Math.min(Number(speed.max),Math.round(value))));
  }
  fader.oninput=()=>{if(!fader.disabled){speed.value=fader.value;paintDraft();}};
  target.oninput=speed.oninput=paintDraft;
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
    if (!held) gestureScope=null;
    const stamp=[s.port,selected?.uid,selected?.id,mode].join('/');
    const diagnostic=s.overview?.error || s.error;
    const status=calActive?'Calibration in progress':maintaining?'Firmware update in progress':
      online && !fresh ? diagnostic || 'Waiting for servo feedback' : fresh ?
      [current.alarm?'Alarm 0x'+current.alarm.toString(16):null,current.loop_fault?'Loop fault '+current.loop_fault:null].filter(Boolean).join(' · ') : '';
    text('ov-status',status);
    el('ov-status').hidden=!status;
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
    text('ov-speed-label',scale===1?'Speed limit (STS)':'Speed (°/s)');
    target.disabled=!allow; speed.disabled=!allow || !(position||step);
    if (fresh) {
      const bound=[0,32767,Math.min(1000,current.limit),32766,Math.min(1023,current.current_limit)][mode] || 0;
      target.min=position?Math.ceil(current.min_position*degreesPerCount):-bound;
      target.max=position?Math.floor(current.max_position*degreesPerCount):bound;
      speed.min=Math.max(1,Math.ceil(scale));
      speed.max=scale===1?4095:Math.floor(4095*degreesPerCount);
      if (scope!==stamp+'/'+scale) {
        clearGesture();
        scope=stamp+'/'+scale;
        target.value=position?String(Math.max(Number(target.min),Math.min(Number(target.max),Math.round(current.position*degreesPerCount)))):'0';
        speed.value=displaySpeed(scale*(Math.abs(current.goal_speed)||64));
      }
    }
    if (!online) scope='';
    dial.hidden=!position;
    fader.parentElement.hidden=!position;
    el('ov-dials').classList.toggle('numeric-only',!position);
    if (position && Number(target.max)<Number(target.min)) {
      target.disabled=true;
      el('ov-go').disabled=true;
    }
    const dialEnabled=allow && position && Number(target.max)>Number(target.min);
    dial.setAttribute('aria-disabled',String(!dialEnabled));
    dial.tabIndex=dialEnabled?0:-1;
    dial.setAttribute('aria-valuemin',target.min||'0');
    dial.setAttribute('aria-valuemax',target.max||'359');
    dial.style.setProperty('--actual-angle',fresh&&position?current.position*360/4096+'deg':'0deg');
    fader.disabled=!allow || !position;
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
    text('ov-hint',!fresh?'':position?(current.torque===0?'Torque released':'Device goal '+(current.goal_position*360/4096).toFixed(2)+'°'):
      step?'Remaining '+current.position+' counts':mode===4?'Peak-current ADC goal persists until Release.':'Setpoint persists until Release.');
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
  el('ov-arm').onclick=()=>{
    if (modeNumber()!==0) command('drive_arm',{mode:modeNumber()});
    else if (speed.reportValidity()) command('hold',{speed:rawSpeed(),keep_view:true});
  };
  el('ov-motion').onsubmit=e=>{
    e.preventDefault();
    if (el('ov-go').disabled || !el('ov-motion').reportValidity()) return;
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
