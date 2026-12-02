'use strict';
const Overview = (() => {
  const el=id=>document.getElementById(id);
  let current=null, device=null, scope='', settingScope='', settingExpected=null, settingEdited=false;
  let sending='', queuedRelease=null, moveFeedbackUntil=0, feedbackPort='';
  let calibrationRunning=false, calibrationStopRequested=false;
  let feedbackFresh=false;
  const queuedMoves=[];
  let routePreference=null, activeRoute=null;
  const text=(id,value)=>{el(id).textContent=value;};
  const number=(id)=>Number(el(id).value);
  const modeNumber=()=>current?.mode ?? 0;
  const settingAddress=()=>number('ov-setting');
  const degreesPerCount=360/4096;
  const accelerationUnit=100*degreesPerCount;
  let originalSpeed=null;
  const speedDivisor=()=>current?.speed_divisor ?? 50;
  const rawVelocityFactor=()=>current?.config&4 ? 1 : speedDivisor();
  function speedScale() {
    const factor=rawVelocityFactor();
    const dual=modeNumber()===0 && current?.loop===1;
    return degreesPerCount*(dual && !(current.config&4)?Math.min(50,factor):factor);
  }
  function maxRawSpeed() {
    const limit=modeNumber()===1?32767:4095;
    const profile=current?.max_profile_speed;
    const top=profile==null ? limit : Math.min(limit,Math.floor(profile/rawVelocityFactor()));
    return modeNumber()===0 && current?.loop===1 ? Math.min(top,Math.ceil(4095/(current.config&4?1:50))) : top;
  }
  const rawSpeed=()=>originalSpeed ?? Math.max(1, Math.min(maxRawSpeed(),Math.round(number('ov-speed')/speedScale())));
  function speedTargetUnit() {
    // Native speed PID compares integer output counts per encoder window.
    const windowTicks=Math.floor(1000/speedDivisor());
    return windowTicks>=1 && windowTicks<=127 ? degreesPerCount*1000/windowTicks : null;
  }
  const speedStride=()=>current?.config&4 ? speedDivisor() : 1;
  const currentRange=()=>Math.min(1023,current?.current_limit || 0);
  const signedRound=(n)=>Math.sign(n)*Math.round(Math.abs(n));
  function nativeSetpoint(value) {
    switch (modeNumber()) {
      case 1: {
        const unit=speedTargetUnit();
        return unit==null ? value : signedRound(value/unit)*speedStride();
      }
      case 2: return signedRound(value*10);
      case 3: return signedRound(value/(current.resolution*degreesPerCount));
      case 4: return signedRound(value*currentRange()/100);
    }
  }
  const dial=el('ov-angle'), fader=el('ov-fader'), target=el('ov-target'), turns=el('ov-turns'), speed=el('ov-speed');
  const settingInput=el('ov-setting-value');
  const extraTurns=()=>turns.disabled ? 0 : Number(turns.value);
  let dragging=null, gestureScope=null;
  function clearGesture() {
    dragging=null;
    gestureScope=null;
  }
  function cancelDialCommands() {
    clearGesture();
    queuedMoves.length=0;
    moveFeedbackUntil=0;
  }
  function canMove() {
    return current && Date.now()/1000-current.updated<4 && modeNumber()===0 && !queuedRelease &&
      state?.view==='monitor' && !el('ov-go').disabled && (!sending || sending==='move');
  }
  function commitDial() {
    const submit=gestureScope!==null && gestureScope===scope && canMove();
    clearGesture();
    if (submit && !extraTurns()) el('ov-motion').requestSubmit();
  }
  function paintDraft() {
    const valid=target.value!=='' && target.validity.valid && !!current && modeNumber()===0;
    const degrees=valid?Number(target.value):0;
    const live=feedbackFresh && current && modeNumber()===0 && Date.now()/1000-current.updated<4;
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
    fader.setAttribute('aria-valuetext',fader.value+' degrees per second');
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
  document.addEventListener('studio-view-changed',cancelDialCommands);
  window.addEventListener('blur',cancelDialCommands);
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
  fader.oninput=()=>{if(!fader.disabled){originalSpeed=null;speed.value=fader.value;paintDraft();}};
  speed.oninput=()=>{originalSpeed=null;paintDraft();};
  target.oninput=paintDraft;
  turns.oninput=()=>{ if (state) window.render(); };
  for (const input of [target, turns, speed]) {
    input.addEventListener('keydown', event=>{
      if (event.key==='Enter' && extraTurns() && (event.repeat || input===speed)) event.preventDefault();
    });
  }
  function render(s, selected, calActive, maintaining) {
    calibrationRunning=calActive;
    if (!calActive) calibrationStopRequested=false;
    const online=s.source==='live' && Boolean(s.port) && selected?.model==='9.3';
    const sameDevice=online && s.port===feedbackPort && selected.id===device?.id && selected.uid===device?.uid;
    if (!sameDevice) {
      cancelDialCommands();
      routePreference=null;
    }
    // Older running hosts briefly return an empty overview after an absolute move.
    const feedback=s.overview;
    const awaitingSample=sameDevice && !s.error && feedback?.id==null && !feedback?.error &&
      (sending==='move' || performance.now()<moveFeedbackUntil);
    if (online && feedback?.id===selected.id && !feedback.error && feedback.updated) current=feedback;
    else if (!awaitingSample) current=null;
    device=selected;
    feedbackPort=s.port;
    const fresh=online && s.telemetry_fresh && current && Date.now()/1000-current.updated<4 && !s.scanning && !s.error;
    feedbackFresh=Boolean(fresh);
    const allow=Boolean(fresh && !calActive && !maintaining && !queuedRelease && (!sending || sending==='move'));
    const mode=modeNumber(), position=mode===0, step=mode===3;
    const supported=Boolean(current?.mode_options?.length);
    const released=allow && current.torque===0 && current.lock===1 && !current.alarm && !current.pending;
    const held=allow && current.torque===1 && !current.alarm && !current.pending && current.lock===1;
    if (!held) {
      gestureScope=null;
      queuedMoves.length=0;
    }
    const stamp=[s.port,selected?.uid,selected?.id,mode].join('/');
    const diagnostic=s.overview?.error || s.error;
    const status=calActive?'Calibration in progress':maintaining?'Firmware update in progress':
      online && !fresh ? diagnostic || 'Waiting for fresh servo feedback' : fresh ?
      [current.alarm?'Alarm 0x'+current.alarm.toString(16):null,current.loop_fault?'Loop fault '+current.loop_fault:null].filter(Boolean).join(' · ') : 'Disconnected; live servo state is unavailable.';
    text('ov-status',status);
    el('ov-status').hidden=!status;
    const milliamps=fresh && Number.isFinite(current.current) ? current.current*6.5 : null;
    const nominal=selected?.board===1;
    text('ov-current',milliamps==null?'—':(nominal?'≈':'')+milliamps.toLocaleString('en-US')+' mA');
    el('ov-current').parentElement.title=nominal?
      'Estimated motor phase current. Register 69 uses the Feetech nominal scale of 6.5 mA per step after zeroing.':
      'Motor phase current from register 69 at 6.5 mA per step.';
    text('ov-voltage',fresh?current.voltage.toFixed(1)+' V':'—');
    text('ov-temp',fresh?current.temperature+' °C':'—');
    const duty=s.details?.applied_pwm;
    const drive=Number.isFinite(duty)?duty:current?.load;
    text('ov-output',fresh && Number.isFinite(drive)?fmt(drive/10,1)+'%':'—');
    el('ov-output').parentElement.title='Magnitude is PWM duty from 0 to 100%. The sign indicates motor direction: -2% means 2% duty in the reverse direction. This is not torque.';
    const registerSpeedUnit=nominal?speedTargetUnit():50*degreesPerCount;
    const outputRate=selected?.kinematics?s.details?.kinematics?.output?.speed_deg_s:
      registerSpeedUnit!=null && Number.isFinite(current?.speed)?current.speed*registerSpeedUnit/(current.config&4?50:1):null;
    text('ov-speed-feedback',fresh && Number.isFinite(outputRate)?fmt(outputRate,1)+' °/s':'—');
    text('ov-limit-value',fresh?(current.limit/10).toFixed(1)+'%':'—');
    text('ov-goal-feedback',fresh && position && Number.isFinite(current.goal_position)?fmt(current.goal_position*degreesPerCount,2)+'°':'—');
    const singleTurn=position && (!supported || current.resolution===1 && !(current.config&16));
    const usableSpeed=maxRawSpeed()>0;
    const safeMode=singleTurn && usableSpeed || supported && mode>=1 && mode<=4 &&
      (mode!==3 || usableSpeed) && (mode!==4 || current.current_limit>0);
    const enable=el('ov-enable'), stop=el('ov-stop');
    const torqueKnown=Boolean(fresh && [0,1].includes(current.torque));
    const off=torqueKnown && current.torque===0;
    const arming=sending==='hold' || sending==='drive_arm';
    const releasing=sending==='release' || !!queuedRelease || calibrationStopRequested;
    const canArm=released && safeMode && (position || (current.limit>0 && (mode!==4 || current.current!=null)));
    enable.disabled=!canArm || !!sending;
    enable.dataset.held=String(torqueKnown && !off && !releasing);
    enable.textContent=arming?'Enabling…':!torqueKnown?'Enable (unknown)':enable.dataset.held==='true'?'Enabled':'Enable';
    enable.title=position?'Hold current position':'Enable at zero';
    stop.disabled=!online || maintaining || Boolean(s.scanning) || releasing || (!calActive && off && !sending);
    stop.textContent=releasing?'Stopping…':'Stop';
    stop.title=calActive?'Stop calibration and release torque':'Stop and release torque';
    const sourceNative=Boolean(selected?.source_firmware);
    const canRoute=!sourceNative && position && s.routed_moves && (selected?.caps & 128) &&
      current?.resolution===1 && !(current.config & 16);
    const fullCircle=canRoute && current.min_position===0 && current.max_position===4095;
    const supportsTurns=Boolean(fullCircle && s.relative_turn_moves && selected?.relative_turns);
    el('ov-turns-field').hidden=!position;
    if (!sameDevice || !position || (fresh && !supportsTurns)) turns.value='0';
    turns.disabled=!allow || !supportsTurns;
    const measured=fresh ? s.actual_output_turns : null;
    text('ov-actual-turns', Number.isFinite(measured) ? measured.toLocaleString('en-US',
      {minimumFractionDigits:1, maximumFractionDigits:1, signDisplay:'exceptZero'}) : '—');
    const directional=extraTurns()!==0;
    activeRoute=canRoute ? (routePreference ?? (fullCircle?'shortest':'scale')) : null;
    const nativeShortest=sourceNative && position && current?.min_position===0 && current?.max_position===4095;
    const shortest=activeRoute==='shortest' || nativeShortest;
    const route=el('ov-route');
    route.hidden=!position;
    route.disabled=!allow || !canRoute || directional;
    route.setAttribute('aria-pressed',String(shortest));
    text('ov-route-icon',directional?(extraTurns()>0?'+':'−'):shortest?'↻':'↔');
    text('ov-route-name',directional?'Turns':shortest?'Shortest':'Scale');
    route.title=nativeShortest?'The native servo chooses the shortest arc. Extra turns are not supported by this control.':directional?'The sign of Turns selects the direction.':canRoute?'Choose the shortest arc or follow the 0–359° scale.':
      'Scale path. Shortest path requires circular routing support from Studio and the servo.';
    el('ov-go').disabled=!held || !safeMode;
    el('ov-go').hidden=position;
    if (!position) text('ov-go',step?'Move by step':'Set drive');
    const velocityUnit=speedTargetUnit();
    const unit= ['Draft target (°)',velocityUnit==null?'Speed (register units)':'Speed (°/s)',
      'Drive command (%)','Relative angle (°)','Current command (%)'][mode] || 'Setpoint';
    text('ov-target-label',unit);
    target.title=['Output shaft angle','Signed output-shaft speed, rounded to the nearest encoder-window increment.',
      'Signed PWM command. 100% is a request of 1000 controller units.',
      'Signed output angle relative to the previous settled target.',
      'Signed percentage of the permitted peak sensor command. 100% requests '+currentRange()+' ADC counts.'][mode] || '';
    if (mode===1 && velocityUnit!=null) target.title='Signed output speed in steps of '+velocityUnit.toFixed(2)+' °/s.';
    el('ov-speed-field').hidden=!(position || step);
    const scale=speedScale();
    text('ov-speed-label','Speed (°/s)');
    target.disabled=!allow || !safeMode; speed.disabled=!allow || !safeMode || !(position||step);
    if (fresh) {
      const stepDegrees=current.resolution*degreesPerCount;
      const velocityBound=velocityUnit==null ? maxRawSpeed() : Math.floor(maxRawSpeed()/speedStride())*velocityUnit;
      const bound=[0,Math.floor(velocityBound),Math.min(1000,current.limit)/10,
        Math.floor(32766*stepDegrees*100)/100,currentRange()?100:0][mode] || 0;
      target.step=[1,1,.1,.01,.01][mode] ?? 1;
      target.min=position?Math.ceil(current.min_position*degreesPerCount):-bound;
      target.max=position?Math.floor(current.max_position*degreesPerCount):bound;
      speed.min=Math.max(1,Math.round(scale));
      speed.max=Math.round(maxRawSpeed()*scale);
      if (position && current.loop===1) speed.max=Math.min(Number(speed.max),Math.round(4095*degreesPerCount));
      const nextScope=[stamp,scale,maxRawSpeed(),stepDegrees,current.current_limit].join('/');
      if (scope!==nextScope) {
        clearGesture();
        scope=nextScope;
        target.value=position?String(Math.max(Number(target.min),Math.min(Number(target.max),Math.round(current.position*degreesPerCount)))):'0';
        originalSpeed=Math.max(1,Math.min(maxRawSpeed(),Math.abs(current.goal_speed)||64));
        speed.value=displaySpeed(scale*originalSpeed);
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
    const dialEnabled=allow && singleTurn && usableSpeed && Number(target.max)>Number(target.min);
    dial.setAttribute('aria-disabled',String(!dialEnabled));
    dial.tabIndex=dialEnabled?0:-1;
    dial.setAttribute('aria-valuemin',target.min||'0');
    dial.setAttribute('aria-valuemax',target.max||'359');
    dial.style.setProperty('--actual-angle',fresh&&position?current.position*360/4096+'deg':'0deg');
    fader.disabled=!allow || !singleTurn || !usableSpeed;
    paintDraft();
    if (sending!=='operating_mode_set') el('ov-mode').value=current?.mode ?? '';
    if (sending!=='control_loop_set') el('ov-loop').value=current?.loop ?? '';
    el('ov-mode').disabled=!(released && supported);
    el('ov-loop').disabled=!(released && supported && position && current.loop!=null && !current.loop_fault);
    const address=settingAddress();
    const accelerationMax=Math.min(254,current?.max_acceleration || 254);
    const nextScope=stamp+'/'+address+'/'+accelerationMax;
    if (settingScope!==nextScope || !sameDevice) {
      settingScope=nextScope;
      settingEdited=false;
      settingInput.max=address===48?100:Number((accelerationMax*accelerationUnit).toFixed(1));
      settingInput.step=.1;
    }
    if (!settingEdited && sending!=='register_set') {
      settingExpected=fresh?(address===48?current.limit:current.acceleration):null;
      settingInput.value=settingExpected==null?'':address===48?settingExpected/10:Number((settingExpected*accelerationUnit).toFixed(1));
    }
    settingInput.title=address===48?'Maximum drive command as a percentage of full scale.':
      'Nominal position and speed ramp, rounded to 8.79 °/s² steps. Zero uses the servo default'+
      (current?.default_acceleration==null?'.':current.default_acceleration?' ('+
        (current.default_acceleration*accelerationUnit).toFixed(1)+' °/s²).':' (no ramp).');
    el('ov-setting').disabled=settingInput.disabled=!released;
    text('ov-hint',!fresh || position?'':
      step?'Remaining '+(current.position*current.resolution*degreesPerCount).toFixed(2)+'°':'Setpoint persists until Stop.');
    el('ov-hint').hidden=!fresh || position;
  }
  async function command(name,args) {
    if (!device) return;
    const addressed={id:device.id,uid:device.uid};
    const initialScope=scope;
    if (name==='release') {
      cancelDialCommands();
      if (sending) { queuedRelease=addressed; return; }
    }
    if (name==='move' && !canMove()) return;
    if (sending) {
      if (name==='move' && sending==='move') {
        // A dial update can replace a pending angle. Each explicit Turns submission has its own start.
        if (args.route!=='turns' && queuedMoves.length && queuedMoves.at(-1).args.route!=='turns') queuedMoves.pop();
        queuedMoves.push({scope,args});
      }
      return;
    }
    sending=name;
    try {
      while (true) {
        await api(name==='move' && args.route?'move_routed':name,{...addressed,...args});
        if (name!=='move') break;
        if (scope===initialScope) moveFeedbackUntil=performance.now()+1500;
        const next=queuedMoves.shift();
        if (!next) break;
        if (scope!==initialScope || next.scope!==scope || !canMove()) {
          queuedMoves.length=0;
          break;
        }
        args=next.args;
      }
      notice('');
    } catch (error) {
      if (name==='calibration_stop') calibrationStopRequested=false;
      cancelDialCommands();
      notice(error.message);
    }
    finally {
      if (queuedRelease) {
        const release=queuedRelease;
        queuedRelease=null;
        sending='release';
        moveFeedbackUntil=0;
        try { await api('release',{...release,keep_view:true}); } catch (error) { notice(error.message); }
      }
      const refreshNow=sending!=='move' || !moveFeedbackUntil;
      queuedRelease=null;
      sending='';
      if (refreshNow) await refresh();
    }
  }
  function selectSetting(input, name, expected) {
    const value=Number(input.value);
    if (input.disabled || sending || expected==null || value===expected) return;
    command(name,{expected,value});
    if (state) window.render();
  }
  el('ov-mode').onchange=e=>selectSetting(e.target,'operating_mode_set',current?.mode);
  el('ov-loop').onchange=e=>selectSetting(e.target,'control_loop_set',current?.loop);
  el('ov-setting').onchange=()=>{if (state) window.render();};
  settingInput.oninput=()=>{settingEdited=true;};
  function commitSetting() {
    if (!settingEdited || settingInput.disabled || sending || settingExpected==null || !settingInput.reportValidity()) return;
    const address=settingAddress();
    const value=Math.round(address===48?settingInput.valueAsNumber*10:settingInput.valueAsNumber/accelerationUnit);
    settingEdited=false;
    if (value!==settingExpected) command('register_set',{address,expected:settingExpected,value,keep_view:true});
    if (state) window.render();
  }
  settingInput.onchange=commitSetting;
  el('ov-setting-form').onsubmit=e=>{e.preventDefault();commitSetting();};
  el('ov-enable').onclick=()=>{
    if (el('ov-enable').disabled || sending) return;
    if (modeNumber()!==0) command('drive_arm',{mode:modeNumber()});
    else if (speed.reportValidity()) command('hold',{speed:rawSpeed(),keep_view:true});
    if (state) window.render();
  };
  el('ov-stop').onclick=()=>{
    if (el('ov-stop').disabled) return;
    if (calibrationRunning) {
      calibrationStopRequested=true;
      command('calibration_stop',{});
    } else command('release',{keep_view:true});
    if (state) window.render();
  };
  el('ov-route').onclick=()=>{
    if (el('ov-route').disabled) return;
    routePreference=activeRoute==='shortest'?'scale':'shortest';
    if (state) window.render();
  };
  el('ov-motion').onsubmit=e=>{
    e.preventDefault();
    if (el('ov-go').disabled || !el('ov-motion').reportValidity()) return;
    if (modeNumber()===0) {
      const args={position:Math.round(number('ov-target')*4096/360),speed:rawSpeed(),keep_view:true};
      if (extraTurns()) {
        args.route='turns';
        args.turns=extraTurns();
        args.request_id=crypto.randomUUID();
      } else if (activeRoute) args.route=activeRoute;
      command('move',args);
    }
    else command('drive_set',{mode:modeNumber(),value:nativeSetpoint(number('ov-target')),speed:rawSpeed(),request_id:crypto.randomUUID()});
  };
  return {render};
})();
