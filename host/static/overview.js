'use strict';
const Overview = (() => {
  const el=id=>document.getElementById(id);
  let current=null, device=null, scope='', settingScope='', settingExpected=null, settingEdited=false;
  let sending='', queuedRelease=null, moveFeedbackUntil=0, feedbackPort='';
  let calibrationRunning=false, calibrationStopRequested=false;
  let feedbackFresh=false;
  let group=null, pickPort='', pickInventory='', lastSelected=null, customPicks=false;
  const picked=new Set(), pickInputs=new Map();
  let mirrored=false, normalDraft=null, mirrorInventory='', mirrorScope='';
  let mirrorShortest=true;
  const mirrorMembers=new Map(), mirrorRows=new Map();
  const queuedMoves=[];
  let routePreference=null, activeRoute=null;
  const text=(id,value)=>{el(id).textContent=value;};
  const number=(id)=>Number(el(id).value);
  const modeNumber=()=>current?.mode ?? 0;
  const settingAddress=()=>number('ov-setting');
  const degreesPerCount=360/4096;
  const display=value=>AngleUnits.toDisplay(value);
  const degrees=value=>AngleUnits.toDegrees(value);
  const angleText=value=>AngleUnits.format(display(value))+(AngleUnits.counts?' ':'')+AngleUnits.suffix();
  const reference=id=>state?.angle_references?.[id];
  const measuredPosition=feedback=>feedback.output_position ?? feedback.position;
  const commandOrigin=ref=>Number.isInteger(ref?.command_counts) && ref.command_counts>=0 && ref.command_counts<4096?
    ref.command_counts:ref?.counts;
  function angle(counts,id=device?.id,feedback=current,command=false) {
    const zero=reference(id);
    if (!zero) return counts*degreesPerCount;
    const relative=(counts-(command?commandOrigin(zero):zero.counts))*degreesPerCount+(zero.angle_degrees || 0);
    return feedback?.min_position===0 && feedback?.max_position===4095 ?
      ((relative%360)+360)%360 : relative;
  }
  function positionBounds(feedback,id) {
    const ref=reference(id);
    const shift=ref && !(feedback.min_position===0 && feedback.max_position===4095)?
      commandOrigin(ref)*degreesPerCount-(ref.angle_degrees || 0):0;
    return [feedback.min_position*degreesPerCount-shift,feedback.max_position*degreesPerCount-shift];
  }
  const accelerationUnit=100*degreesPerCount;
  let originalSpeed=null;
  const speedDivisor=()=>current?.speed_divisor ?? 50;
  const rawVelocityFactor=()=>device?.source_firmware || (current?.config&4) ? 1 : speedDivisor();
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
  const rawSpeed=()=>originalSpeed ?? Math.max(1, Math.min(maxRawSpeed(),Math.round(degrees(number('ov-speed'))/speedScale())));
  function speedTargetUnit() {
    // Native speed PID compares integer output counts per encoder window.
    const windowTicks=Math.floor(1000/speedDivisor());
    return windowTicks>=1 && windowTicks<=127 ? degreesPerCount*1000/windowTicks : null;
  }
  const speedStride=()=>current?.config&4 ? speedDivisor() : 1;
  const currentRange=()=>Math.min(1023,current?.current_limit || 0);
  const signedRound=(n)=>Math.sign(n)*Math.round(Math.abs(n));
  function nativeSetpoint(value) {
    if (modeNumber()===3 || modeNumber()===1 && speedTargetUnit()!=null) value=degrees(value);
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
  const referenceInput=el('ov-reference-value');
  el('ov-mirror-shortest').checked=true;
  referenceInput.value=AngleUnits.input(display(90));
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
    if (group) return group.length>0 && group.every(freshNode) && !queuedRelease &&
      state?.view==='monitor' && !el('ov-go').disabled && (!sending || sending==='move');
    return current && Date.now()/1000-current.updated<4 && modeNumber()===0 && !queuedRelease &&
      state?.view==='monitor' && !el('ov-go').disabled && (!sending || sending==='move');
  }
  function commitDial() {
    const submit=gestureScope!==null && gestureScope===scope && canMove();
    clearGesture();
    if (submit && !extraTurns()) el('ov-motion').requestSubmit();
  }
  function paintDraft() {
    const valid=target.value!=='' && target.validity.valid && (group?group.length>0:!!current && modeNumber()===0);
    const value=valid?Number(target.value):0, draftDegrees=degrees(value);
    const live=feedbackFresh && current && modeNumber()===0 && Date.now()/1000-current.updated<4;
    const actual=live?angleText(angle(measuredPosition(current))):'—';
    const draft=valid?AngleUnits.format(value)+(AngleUnits.counts?'':'°'):'—';
    dial.style.setProperty('--draft-angle',draftDegrees+'deg');
    dial.setAttribute('aria-valuenow',String(value));
    dial.setAttribute('aria-valuetext',valid?value+(AngleUnits.counts?' counts':' degrees'):'No target');
    text('ov-angle-value',draft);
    const member=group?.length===1 && freshNode(group[0])?group[0].overview:null;
    text('ov-angle-actual',group ? group.length===1?'Actual '+(member?angleText(angle(measuredPosition(member),member.id,member)):'—'):
      group.length+' selected' : 'Actual '+actual);
    fader.min=speed.min;
    fader.max=speed.max;
    if (speed.value && speed.validity.valid) fader.value=speed.value;
    fader.setAttribute('aria-valuetext',fader.value+' '+AngleUnits.suffix(1));
  }
  function draftAngle(value) {
    target.value=AngleUnits.input(Math.max(Number(target.min),Math.min(Number(target.max),value)));
    paintDraft();
  }
  function pointerAngle(event) {
    const b=dial.getBoundingClientRect();
    const x=event.clientX-b.left-b.width/2, y=event.clientY-b.top-b.height/2;
    if (Math.hypot(x,y)<b.width*.24) return false;
    draftAngle(display((Math.atan2(x,-y)*180/Math.PI+360)%360));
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
      if (group?group.every(n=>n.overview.min_position===0 && n.overview.max_position===4095):current.min_position===0 && current.max_position===4095)
        angle=(angle+display(360))%display(360);
    }
    if (!event.repeat) gestureScope=el('ov-go').disabled?null:scope;
    event.preventDefault();draftAngle(angle);
  };
  dial.onkeyup=event=>{
    if (dragging===null && (event.key in angleKeys || event.key==='Home' || event.key==='End')) commitDial();
  };
  function displaySpeed(value) {
    return AngleUnits.input(Math.max(Number(speed.min),Math.min(Number(speed.max),Math.round(value))));
  }
  fader.oninput=()=>{if(!fader.disabled){originalSpeed=null;speed.value=fader.value;paintDraft();}};
  speed.oninput=()=>{originalSpeed=null;paintDraft();};
  target.oninput=()=>{if(mirrored && group) window.render();else paintDraft();};
  target.onkeydown=event=>{
    if(event.key!=='Enter' || event.isComposing)return;
    event.preventDefault();
    if(!event.repeat && !target.disabled && !el('ov-go').disabled) el('ov-motion').requestSubmit();
  };
  target.onblur=()=>{
    if (target.value!=='' && target.validity.valid && (!!group || [0,3].includes(modeNumber()) ||
        modeNumber()===1 && speedTargetUnit()!=null)) target.value=AngleUnits.input(Number(target.value));
    paintDraft();
  };
  turns.oninput=()=>{ if (state) window.render(); };
  for (const input of [target, turns, speed]) {
    input.addEventListener('keydown', event=>{
      if (event.key==='Enter' && extraTurns() && (event.repeat || input===speed)) event.preventDefault();
    });
  }
  function freshNode(node) {
    return node.telemetry_fresh && !node.error && node.overview?.id===node.id && !node.overview.error &&
      Date.now()/1000-node.overview.updated<4;
  }
  function chooseNodes(s,selected) {
    const enabled=s.source==='live' && Array.isArray(s.monitor_nodes);
    const devices=enabled?[...s.devices].sort((a,b)=>a.id-b.id):[];
    const byId=new Map((s.monitor_nodes || []).map(node=>[node.id,node]));
    if (!enabled || s.port!==pickPort) {
      picked.clear();customPicks=false;lastSelected=null;pickInventory='';pickPort=enabled?s.port:'';
      mirrored=false;mirrorShortest=true;mirrorMembers.clear();mirrorInventory='';mirrorScope='';
    }
    if (!customPicks && lastSelected!==selected?.id) {
      picked.clear();
      if (selected) picked.add(selected.id);
    }
    lastSelected=selected?.id;
    const ids=new Set(devices.map(d=>d.id));
    for (const id of picked) if (!ids.has(id)) picked.delete(id);
    const key=devices.map(d=>d.id+'/'+(d.uid??'')).join(',');
    if (key!==pickInventory || (!enabled && pickInputs.size)) {
      pickInventory=key;pickInputs.clear();
      const options=el('ov-device-options');
      options.replaceChildren();
      for (const d of devices) {
        const label=document.createElement('label'), input=document.createElement('input'), mark=document.createElement('span');
        input.type='checkbox';input.setAttribute('aria-label','Control ID '+d.id);
        input.onchange=()=>{
          if (sending || queuedRelease) {input.checked=picked.has(d.id);return;}
          customPicks=true;
          if (input.checked) picked.add(d.id);else picked.delete(d.id);
          cancelDialCommands();
          window.render();
        };
        label.append(input,mark);options.append(label);pickInputs.set(d.id,{input,mark,label});
      }
    }
    for (const [id,{input,mark,label}] of pickInputs) {
      const node=byId.get(id) || {id};
      const f=freshNode(node)?node.overview:null;
      input.checked=picked.has(id);input.disabled=!!sending || !!queuedRelease || calibrationRunning || !!s.scanning;
      mark.textContent='ID '+id;
      const mirror=mirrored?mirrorMembers.get(id):null;
      const measured=f && (mirror?((mirror.direction*(measuredPosition(f)*degreesPerCount-mirror.center)+180)%360+360)%360-180:
        angle(measuredPosition(f),id,f));
      label.title='ID '+id+(f?' · '+angleText(measured)+' · Torque '+(f.torque?'enabled':'released'):' · Waiting for feedback');
    }
    el('ov-device-picks').hidden=!devices.length;
    if (!enabled || s.view!=='monitor' || !devices.length || (!mirrored && picked.size===1 && picked.has(selected?.id))) return null;
    return devices.filter(d=>picked.has(d.id)).map(d=>byId.get(d.id) || {id:d.id});
  }
  function mirrorSettings(s,busy) {
    const key=group.map(n=>[n.id,s.devices.find(d=>d.id===n.id)?.uid,reference(n.id)?.token].join(':')).join('/');
    if (key!==mirrorScope) {mirrorScope=key;target.value=AngleUnits.input(0);cancelDialCommands();}
    for (const n of group) {
      const deviceIdentity=[s.port,s.devices.find(d=>d.id===n.id)?.uid,n.id].join('/');
      const identity=deviceIdentity+'/'+reference(n.id)?.token, previous=mirrorMembers.get(n.id);
      if (mirrorMembers.get(n.id)?.identity!==identity && freshNode(n))
        mirrorMembers.set(n.id,{identity,deviceIdentity,center:(reference(n.id)?.counts ?? measuredPosition(n.overview))*degreesPerCount,
          centerOverride:!reference(n.id),
          direction:previous?.deviceIdentity===deviceIdentity?previous.direction:group.indexOf(n)%2?-1:1});
    }
    const inventory=group.map(n=>n.id).join('/');
    if (inventory!==mirrorInventory) {
      mirrorInventory=inventory;mirrorRows.clear();el('ov-mirror-members').replaceChildren();el('ov-mirror-feedback').replaceChildren();
      for (const n of group) {
        const row=document.createElement('tr'), label=document.createElement('th'), center=document.createElement('input'),
          direction=document.createElement('select'), preview=document.createElement('td');
        label.textContent='ID '+n.id;label.scope='row';
        center.type='number';center.required=true;center.setAttribute('aria-label','Center for ID '+n.id);
        direction.setAttribute('aria-label','Direction for ID '+n.id);
        for (const [value,title] of [[1,'+ Offset'],[-1,'− Offset']]) {
          const option=document.createElement('option');option.value=String(value);option.textContent=title;direction.append(option);
        }
        for (const input of [center,direction]) {
          const cell=document.createElement('td');cell.append(input);row.append(cell);
          input.onkeydown=e=>{if(e.key==='Enter') e.preventDefault();};
        }
        row.prepend(label);row.append(preview);el('ov-mirror-members').append(row);
        center.oninput=()=>{if(center.disabled || sending || queuedRelease)return;const member=mirrorMembers.get(n.id);if(!member)return;
          member.center=center.value===''?null:degrees(Number(center.value));member.centerOverride=true;
          cancelDialCommands();window.render();};
        direction.onchange=()=>{if(direction.disabled || sending || queuedRelease)return;const member=mirrorMembers.get(n.id);if(!member)return;
          member.direction=Number(direction.value);cancelDialCommands();window.render();};
        const feedback=document.createElement('tr'), id=document.createElement('th');
        id.textContent='ID '+n.id;id.scope='row';feedback.append(id);
        const readings={};
        for(const name of ['draft','requested','sent','actual','error']) {
          const cell=document.createElement('td');cell.dataset.reading=name;feedback.append(cell);readings[name]=cell;
        }
        el('ov-mirror-feedback').append(feedback);
        mirrorRows.set(n.id,{center,direction,preview,...readings});
      }
    }
    let low=-Infinity,high=Infinity,valid=group.length>0;
    for (const n of group) {
      const member=mirrorMembers.get(n.id), row=mirrorRows.get(n.id), bounds={
        position_min_deg:n.overview?.min_position*degreesPerCount,position_max_deg:n.overview?.max_position*degreesPerCount};
      const center=member?.center, direction=member?.direction;
      const circular=n.overview?.min_position===0 && n.overview?.max_position===4095;
      const centerCounts=member?.centerOverride?Math.floor(center/degreesPerCount+.5):commandOrigin(reference(n.id));
      const commandCenter=(circular?((centerCounts%4096)+4096)%4096:centerCounts)*degreesPerCount;
      const ok=Number.isFinite(center) && Number.isFinite(commandCenter) && [1,-1].includes(direction) &&
        center>=bounds.position_min_deg && (circular?center<360:center<=bounds.position_max_deg) &&
        commandCenter>=bounds.position_min_deg && commandCenter<=bounds.position_max_deg;
      valid=valid && ok;
      if (ok) {
        low=Math.max(low,direction===1?bounds.position_min_deg-commandCenter:commandCenter-bounds.position_max_deg);
        high=Math.min(high,direction===1?bounds.position_max_deg-commandCenter:commandCenter-bounds.position_min_deg);
      }
      row.center.disabled=row.direction.disabled=busy || !freshNode(n) || !member;
      if(document.activeElement!==row.center) row.center.value=Number.isFinite(center)?AngleUnits.input(display(center)):'';
      row.center.min=display(bounds.position_min_deg);row.center.max=display(circular?360:bounds.position_max_deg);row.center.step='any';
      row.direction.value=String(direction || 1);
      const offset=degrees(number('ov-target'));
      const goal=mirrorShortest?((commandCenter+direction*(offset%360))%360+360)%360:commandCenter+direction*offset;
      const goalOk=ok && target.value!=='' && goal>=bounds.position_min_deg && goal<=bounds.position_max_deg;
      row.preview.textContent=goalOk?angleText(goal):'Outside range';row.preview.dataset.invalid=String(!goalOk);
      const wrap=value=>((value+180)%360+360)%360-180;
      const working=(counts,origin)=>wrap(direction*(counts*degreesPerCount-origin));
      const signed=(value,precision=2)=>{
        if(!Number.isFinite(value))return '—';
        const number=display(value), magnitude=Math.abs(number), places=AngleUnits.counts?3:precision;
        const rounded=magnitude.toFixed(magnitude && magnitude<.5*10**-places?Math.min(12,Math.ceil(-Math.log10(magnitude))+1):places);
        return (number<0?'−':number>0?'+':'')+rounded.replace(AngleUnits.counts?/\.?0+$/:/$^/,'')+(AngleUnits.counts?' counts':'°');
      };
      const fresh=freshNode(n), position=fresh?measuredPosition(n.overview):NaN, sent=fresh?n.overview.goal_position:NaN;
      row.draft.textContent=ok && target.value!==''?signed(mirrorShortest?wrap(offset):offset):'—';
      row.sent.textContent=ok?signed(working(sent,commandCenter)):'—';
      row.requested.textContent=ok?signed(wrap(working(sent,commandCenter)+direction*(n.overview?.request_residual_deg ?? 0))):'—';
      row.actual.textContent=ok?signed(working(position,center)):'—';
      row.error.textContent=ok?signed(wrap(direction*(position-sent)*degreesPerCount),3):'—';
    }
    text('ov-mirror-center-label','Native center ('+AngleUnits.suffix()+')');
    text('ov-mirror-target-label','Native target ('+AngleUnits.suffix()+')');
    el('ov-mirror-shortest').disabled=busy;el('ov-mirror-shortest').checked=mirrorShortest;
    return {low,high,valid};
  }
  function renderGroup(s,calActive,maintaining) {
    current=null;feedbackFresh=false;device=null;
    const present=group.length>0, fresh=present && group.every(freshNode);
    const safe=fresh && group.every(({control,overview:f})=>control?.mode_options?.includes(0) && f.mode===0 &&
      f.lock===1 && f.limit>0 && !f.alarm && !f.pending && !f.loop_fault && [0,1].includes(f.torque) &&
      f.position>=f.min_position && f.position<=f.max_position);
    const held=fresh && group.every(n=>n.overview.torque===1);
    const released=fresh && group.every(n=>n.overview.torque===0);
    const bounds=group.map(n=>n.control || {});
    const precision=AngleUnits.counts?1:100;
    const busy=calActive || maintaining || s.scanning || queuedRelease;
    const mirror=mirrored?mirrorSettings(s,!!busy || !!sending):null;
    const low=Math.ceil(display(mirror?mirror.low:Math.max(...bounds.map(c=>c.position_min_deg)))*precision-1e-8)/precision;
    const high=Math.floor(display(mirror?mirror.high:Math.min(...bounds.map(c=>c.position_max_deg)))*precision+1e-8)/precision;
    const slow=display(Math.max(...bounds.map(c=>c.speed_min_deg_s))), fast=display(Math.min(...bounds.map(c=>c.speed_max_deg_s)));
    const allowed=safe && group.length<=17 && (!mirror || mirror.valid) && low<=high && Math.ceil(slow)<=Math.floor(fast);
    const editable=Boolean(allowed && !busy && (!sending || sending==='move'));
    const stamp=['group',mirrored,s.port,AngleUnits.counts,...group.map(n=>[n.id,n.trace?.capture_id,reference(n.id)?.token].join(':')),low,high,slow,fast].join('/');
    const changed=scope!==stamp;
    if (changed || !held) cancelDialCommands();
    scope=stamp;
    if (allowed) {
      target.min=mirrored && mirrorShortest?'':low;target.max=mirrored && mirrorShortest?'':high;target.step=AngleUnits.counts?1:.01;
      speed.min=Math.ceil(slow);speed.max=Math.floor(fast);speed.step=AngleUnits.counts?1:.01;
      if (changed) {
        if(!mirrored) draftAngle(target.value===''?Number(target.min):Number(target.value));
        speed.value=displaySpeed(Number(speed.value)||Number(speed.min));
      }
    }
    fader.title=speed.title=safe?'Shared speed range '+AngleUnits.format(slow)+'–'+AngleUnits.format(fast)+
      ' '+AngleUnits.suffix(1)+'. Each servo rounds to its native speed step.':'Speed for checked servos';
    turns.disabled=true;turns.value='0';activeRoute=null;
    dial.hidden=fader.parentElement.hidden=mirrored;el('ov-speed-field').hidden=false;
    el('ov-dials').classList.toggle('numeric-only',mirrored);
    dial.style.setProperty('--actual-angle',group.length===1 && fresh?angle(measuredPosition(group[0].overview),group[0].id,group[0].overview)+'deg':'0deg');
    dial.classList.toggle('no-actual',group.length!==1 || !fresh);
    dial.tabIndex=editable?0:-1;
    dial.setAttribute('aria-disabled',String(!editable));
    dial.setAttribute('aria-valuemin',target.min);dial.setAttribute('aria-valuemax',target.max);
    target.disabled=speed.disabled=fader.disabled=!editable;
    el('ov-go').disabled=!editable || !held;el('ov-go').hidden=true;
    text('ov-target-label',(mirrored?'Offset':'Draft target')+' ('+AngleUnits.suffix()+')');
    text('ov-speed-label','Speed ('+AngleUnits.suffix(1)+')');
    target.title=mirrored?'Signed offset from each servo center':'Output shaft target for checked IDs';
    const validOffset=target.value!=='' && Number.isFinite(Number(target.value)) &&
      (mirrored && mirrorShortest || number('ov-target')>=low && number('ov-target')<=high);
    if(mirrored) el('ov-go').disabled ||= !validOffset || s.group_mirror_control!==3;
    el('ov-mirror-move').disabled=el('ov-go').disabled;
    el('ov-mirror-zero').disabled=!editable || !held || !!sending || s.group_mirror_control!==3;
    text('ov-mirror-range',allowed?mirrorShortest?'Angles repeat every 360°. Native travel limits still apply.':
      'Offset range '+angleText(degrees(low))+' to '+angleText(degrees(high)):
      'Check each center and the selected servos’ travel limits.');
    for (const id of ['ov-route','ov-mode','ov-setting','ov-setting-value','ov-loop']) el(id).disabled=true;
    const enable=el('ov-enable'), stop=el('ov-stop');
    enable.disabled=!editable || held || !!sending;
    enable.dataset.held=String(held);
    enable.textContent=sending==='hold'?'Enabling…':held?'Enabled':fresh && !released?'Enable remaining':'Enable';
    enable.title='Hold the current position of each released servo';
    const stopping=sending==='release' || !!queuedRelease || calibrationStopRequested;
    stop.disabled=maintaining || !!s.scanning || stopping || (!calActive && (!present || (released && !sending)));
    stop.textContent=stopping?'Stopping…':'Stop';stop.title=calActive?'Stop calibration':'Release checked servos';
    const message=calActive?'Calibration in progress':maintaining?'Firmware update in progress':!present?'Select a servo to control':
      group.length>17?'Select up to 17 servos per move':!fresh?'Waiting for feedback from checked servos':
      !allowed?'Checked servos need compatible position mode and limits':!released && !held?'Mixed torque · Enable remaining to move together':'';
    text('ov-status',message);el('ov-status').hidden=!message;
    paintDraft();
  }
  function render(s, selected, calActive, maintaining) {
    el('ov-units').textContent=AngleUnits.counts?'Counts':'Degrees';
    el('ov-units').setAttribute('aria-pressed',String(AngleUnits.counts));
    el('ov-units').disabled=!!sending || !!queuedRelease;
    text('ov-acceleration-label','Acceleration ('+AngleUnits.suffix(2)+')');
    calibrationRunning=calActive;
    if (!calActive) calibrationStopRequested=false;
    group=chooseNodes(s,selected);
    const mirrorToggle=el('ov-mirror-toggle');
    mirrorToggle.disabled=s.group_mirror_control!==3 || !!sending || !!queuedRelease || calActive || maintaining || !!s.scanning || !picked.size;
    mirrorToggle.title=s.group_mirror_control===3?'Use saved working zeros and a separate direction for each checked servo. No movement until Move.':'This Studio server does not support this mirror mode. Update the server before using it.';
    mirrorToggle.setAttribute('aria-pressed',String(mirrored));
    el('ov-mirror-panel').hidden=!mirrored || !group || calActive;
    el('overview-console').classList.toggle('mirror-control',mirrored && !!group && !calActive);
    const referenceNodes=(s.monitor_nodes || []).filter(n=>picked.has(n.id));
    el('ov-reference').disabled=referenceInput.disabled=s.source!=='live' || s.view!=='monitor' || !referenceNodes.length ||
      referenceNodes.length!==picked.size || referenceNodes.some(n=>!freshNode(n) || n.overview.mode!==0 ||
        n.overview.resolution!==1 || n.overview.config&16) || !!sending || !!queuedRelease ||
      !!s.scanning || calActive || maintaining || mirrored;
    el('ov-reference').textContent=sending==='set_reference'?'Setting reference…':'Set reference';
    referenceInput.min=0;referenceInput.max=AngleUnits.counts?4095:359.99;referenceInput.step=AngleUnits.counts?1:.01;
    text('ov-reference-label','Current output angle ('+AngleUnits.suffix()+')');
    text('ov-reference-unit',AngleUnits.suffix());
    if (calActive) group=null;
    el('overview-console').classList.toggle('group-control',!!group);
    if (group) {renderGroup(s,calActive,maintaining);return;}
    dial.classList.toggle('no-actual',false);
    fader.title=speed.title='Speed for the next move';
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
    const stamp=[s.port,selected?.uid,selected?.id,mode,reference(selected?.id)?.token,AngleUnits.counts].join('/');
    const diagnostic=s.overview?.error || s.error;
    const status=calActive?'Calibration in progress':maintaining?'Firmware update in progress':
      online && !fresh ? diagnostic || 'Waiting for fresh servo feedback' : fresh ?
      [current.stop_reason?'Stopped: '+current.stop_reason:null,current.alarm?'Alarm 0x'+current.alarm.toString(16):null,current.loop_fault?'Loop fault '+current.loop_fault:null].filter(Boolean).join(' · ') : 'Disconnected; live servo state is unavailable.';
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
    text('ov-speed-feedback',fresh && Number.isFinite(outputRate)?AngleUnits.format(display(outputRate),1)+' '+AngleUnits.suffix(1):'—');
    text('ov-limit-value',fresh?(current.limit/10).toFixed(1)+'%':'—');
    const hasGoal=fresh && position && Number.isFinite(current.goal_position);
    const sent=hasGoal?angle(current.goal_position,device?.id,current,true):NaN;
    text('ov-goal-feedback',hasGoal?angleText(sent):'—');
    const requested=sent+(current?.request_residual_deg ?? 0);
    text('ov-requested-target',hasGoal?angleText(current.min_position===0 && current.max_position===4095?
      ((requested%360)+360)%360:requested):'—');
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
    const origin=reference(selected?.id);
    const measured=fresh && Number.isFinite(s.actual_output_turns)?
      s.actual_output_turns-(origin?.output_turns ?? (origin?.counts || 0)/4096)+(origin?.angle_degrees || 0)/360:null;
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
    const unit= ['Draft target ('+AngleUnits.suffix()+')',velocityUnit==null?'Speed (register units)':'Speed ('+AngleUnits.suffix(1)+')',
      'Drive command (%)','Relative angle ('+AngleUnits.suffix()+')','Current command (%)'][mode] || 'Setpoint';
    text('ov-target-label',unit);
    target.title=['Output shaft angle','Signed output-shaft speed, rounded to the nearest encoder-window increment.',
      'Signed PWM command. 100% is a request of 1000 controller units.',
      'Signed output angle relative to the previous settled target.',
      'Signed percentage of the permitted peak sensor command. 100% requests '+currentRange()+' ADC counts.'][mode] || '';
    if (mode===1 && velocityUnit!=null) target.title='Signed output speed in steps of '+AngleUnits.format(display(velocityUnit))+' '+AngleUnits.suffix(1)+'.';
    el('ov-speed-field').hidden=!(position || step);
    const scale=speedScale();
    text('ov-speed-label','Speed ('+AngleUnits.suffix(1)+')');
    target.disabled=!allow || !safeMode; speed.disabled=!allow || !safeMode || !(position||step);
    if (fresh) {
      const stepDegrees=current.resolution*degreesPerCount;
      const velocityBound=velocityUnit==null ? maxRawSpeed() : Math.floor(maxRawSpeed()/speedStride())*velocityUnit;
      const bound=[0,Math.floor(velocityUnit==null?velocityBound:display(velocityBound)),Math.min(1000,current.limit)/10,
        AngleUnits.counts?Math.floor(display(32766*stepDegrees)):Math.floor(display(32766*stepDegrees)*100)/100,currentRange()?100:0][mode] || 0;
      target.step=[AngleUnits.counts?1:.01,velocityUnit==null?1:AngleUnits.counts?1:.01,.1,AngleUnits.counts?1:.01,.01][mode] ?? 1;
      const limits=positionBounds(current,selected?.id);
      const precision=AngleUnits.counts?1:100;
      target.min=position?Math.ceil(display(limits[0])*precision-1e-8)/precision:-bound;
      target.max=position?Math.floor(display(limits[1])*precision+1e-8)/precision:bound;
      speed.min=Math.max(1,Math.round(display(scale)));speed.step=AngleUnits.counts?1:.01;
      speed.max=Math.round(display(maxRawSpeed()*scale));
      if (position && current.loop===1) speed.max=Math.min(Number(speed.max),Math.round(display(4095*degreesPerCount)));
      const nextScope=[stamp,scale,maxRawSpeed(),stepDegrees,current.current_limit].join('/');
      if (scope!==nextScope) {
        clearGesture();
        scope=nextScope;
        target.value=position?AngleUnits.input(Math.max(Number(target.min),Math.min(Number(target.max),display(angle(measuredPosition(current)))))):'0';
        originalSpeed=Math.max(1,Math.min(maxRawSpeed(),Math.abs(current.goal_speed)||64));
        speed.value=displaySpeed(display(scale*originalSpeed));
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
    dial.style.setProperty('--actual-angle',fresh&&position?angle(measuredPosition(current))+'deg':'0deg');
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
      settingInput.max=address===48?100:Number(AngleUnits.input(display(accelerationMax*accelerationUnit),1));
      settingInput.step='any';
    }
    if (!settingEdited && sending!=='register_set') {
      settingExpected=fresh?(address===48?current.limit:current.acceleration):null;
      settingInput.value=settingExpected==null?'':address===48?settingExpected/10:Number(AngleUnits.input(display(settingExpected*accelerationUnit),1));
    }
    settingInput.title=address===48?'Maximum drive command as a percentage of full scale.':
      'Nominal position and speed ramp, rounded to '+AngleUnits.format(display(accelerationUnit))+' '+AngleUnits.suffix(2)+' steps. Zero uses the servo default'+
      (current?.default_acceleration==null?'.':current.default_acceleration?' ('+
        AngleUnits.format(display(current.default_acceleration*accelerationUnit),1)+' '+AngleUnits.suffix(2)+').':' (no ramp).');
    el('ov-setting').disabled=settingInput.disabled=!released;
    text('ov-hint',!fresh || position?'':
      step?'Remaining '+angleText(current.position*current.resolution*degreesPerCount):'Setpoint persists until Stop.');
    el('ov-hint').hidden=!fresh || position;
  }
  async function command(name,args) {
    if (!device && !group) return;
    const groupName=group && ({move:mirrored?'group_mirror_move_v3':'group_move',hold:'group_enable',release:'group_stop',set_reference:'set_reference'})[name];
    if (group && !groupName) return;
    const addressed=groupName?{ids:group.filter(n=>name!=='hold' || n.overview?.torque===0).map(n=>n.id)}:
      name==='set_reference'?{ids:[device.id]}:{id:device.id,uid:device.uid};
    if (groupName && !addressed.ids.length) return;
    const initialScope=scope;
    if (name==='release') {
      cancelDialCommands();
      if (sending) { queuedRelease={name:groupName || 'release',args:groupName?addressed:{...addressed,keep_view:true}}; return; }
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
        await api(groupName || (name==='move' && args.route?'move_routed':name),{...addressed,...args});
        if (name==='set_reference') {cancelDialCommands();target.value=AngleUnits.input(display(args.degrees));turns.value='0';}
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
        try { await api(release.name,release.args); } catch (error) { notice(error.message); }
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
    const value=Math.round(address===48?settingInput.valueAsNumber*10:degrees(settingInput.valueAsNumber)/accelerationUnit);
    settingEdited=false;
    if (value!==settingExpected) command('register_set',{address,expected:settingExpected,value,keep_view:true});
    if (state) window.render();
  }
  settingInput.onchange=commitSetting;
  el('ov-setting-form').onsubmit=e=>{e.preventDefault();commitSetting();};
  el('ov-enable').onclick=()=>{
    if (el('ov-enable').disabled || sending) return;
    if (group) {if (group.every(freshNode) && speed.reportValidity()) command('hold',{speed_deg_s:degrees(number('ov-speed'))});}
    else if (modeNumber()!==0) command('drive_arm',{mode:modeNumber()});
    else if (speed.reportValidity()) command('hold',{speed:rawSpeed(),keep_view:true});
    if (state) window.render();
  };
  el('ov-mirror-toggle').onclick=()=>{
    if(el('ov-mirror-toggle').disabled || sending) return;
    cancelDialCommands();
    if(!mirrored) normalDraft=target.value===''?null:degrees(number('ov-target'));
    mirrored=!mirrored;mirrorScope='';scope='';
    if(mirrored) target.value=AngleUnits.input(0);
    window.render();
    if(!mirrored && normalDraft!==null) {target.value=AngleUnits.input(display(normalDraft));paintDraft();}
  };
  el('ov-mirror-shortest').onchange=()=>{
    if(sending || queuedRelease || el('ov-mirror-shortest').disabled)return;
    mirrorShortest=el('ov-mirror-shortest').checked;cancelDialCommands();window.render();
  };
  el('ov-mirror-zero').onclick=()=>{
    if(el('ov-mirror-zero').disabled || sending) return;
    target.value=AngleUnits.input(0);window.render();el('ov-motion').requestSubmit();
  };
  el('ov-reference').onclick=()=>{
    if (el('ov-reference').disabled || sending || !referenceInput.reportValidity()) return;
    referenceInput.value=AngleUnits.input(Number(referenceInput.value));
    cancelDialCommands();
    command('set_reference',{degrees:degrees(Number(referenceInput.value))});
    if (state) window.render();
  };
  referenceInput.onkeydown=event=>{
    if (event.key==='Enter') {event.preventDefault();if(!event.repeat) el('ov-reference').onclick();}
  };
  referenceInput.onblur=()=>{
    if (referenceInput.value!=='' && referenceInput.validity.valid) referenceInput.value=AngleUnits.input(Number(referenceInput.value));
  };
  el('ov-units').onclick=()=>{
    if (sending || queuedRelease) return;
    const angular=!!group || [0,3].includes(modeNumber()) || modeNumber()===1 && speedTargetUnit()!=null;
    const targetDraft=angular?degrees(Number(target.value)):Number(target.value);
    const speedDraft=degrees(Number(speed.value)), raw=originalSpeed;
    const settingDraft=settingAddress()===41?degrees(Number(settingInput.value)):Number(settingInput.value);
    const referenceDraft=referenceInput.value===''?null:degrees(Number(referenceInput.value));
    const edited=settingEdited;
    cancelDialCommands();
    AngleUnits.toggle();
    if (state) window.render();
    target.value=angular?AngleUnits.input(display(targetDraft)):String(targetDraft);
    speed.value=AngleUnits.input(display(speedDraft));originalSpeed=raw;
    referenceInput.value=referenceDraft==null?'':AngleUnits.input(display(referenceDraft));
    if (edited) {
      settingInput.value=settingAddress()===41?AngleUnits.input(display(settingDraft)):String(settingDraft);
      settingEdited=true;
    }
    paintDraft();
  };
  el('ov-stop').onclick=()=>{
    if (el('ov-stop').disabled) return;
    if (calibrationRunning) {
      calibrationStopRequested=true;
      command('calibration_stop',{});
    } else command('release',group?{}:{keep_view:true});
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
    if (group) {
      if(mirrored) {
        if(canMove() && state.group_mirror_control===3) command('move',{offset_deg:degrees(number('ov-target')),shortest:mirrorShortest,
          speed_deg_s:degrees(number('ov-speed')),members:group.map(n=>({id:n.id,center_deg:mirrorMembers.get(n.id).center,
            center_override:mirrorMembers.get(n.id).centerOverride,
            direction:mirrorMembers.get(n.id).direction,reference_token:reference(n.id)?.token ?? null}))});
      } else if (canMove()) command('move',{degrees:degrees(number('ov-target')),speed_deg_s:degrees(number('ov-speed')),
        ...(group.some(n=>reference(n.id))?{relative_to_zero:true}:{})});
    } else if (modeNumber()===0) {
      const counts=degrees(number('ov-target'))*4096/360;
      const args={position:reference(device.id)?counts:Math.round(counts),speed:rawSpeed(),keep_view:true};
      if (!reference(device.id) && !Number.isInteger(counts)) args.requested_deg=degrees(number('ov-target'));
      if (reference(device.id)) args.relative_to_zero=true;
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
