'use strict';
const ControllerSettings = (() => {
  let scope = '', pending = false, next = 0, data = null, error = '', type = '', nativeDraft = '';
  const native = {
    21: ['position_p', 'Position P'], 23: ['position_i', 'Position I'], 22: ['position_d', 'Position D'],
    26: ['clockwise_deadband', 'Clockwise deadband'], 27: ['counterclockwise_deadband', 'Counterclockwise deadband']
  };
  const gains = {position_gain:'Position gain (1/s)',velocity_kp:'Velocity P',velocity_ki:'Velocity I',
    pwm_limit:'PWM limit',map_percent:'Rotor compensation (%)'};
  const types = ['native','dual','precision'];
  const name = (mode) => mode === 1 ? 'Dual feedback' : 'Native STS PID';
  function section() { return type; }
  function invalidate() { next=0; render(); }
  function render() {
    if (!state || !$('tuning-box')) return;
    const d=state.devices.find((device) => device.id===state.selected);
    const visible=state.view==='calibration' && $('tuning-box').getClientRects().length>0;
    const identity=visible && state.port && d?.model==='9.3' ? [state.port,d.id,d.uid || 'native'].join('/') : '';
    if (scope!==identity) {
      scope=identity; data=null; error=''; next=0; type=''; nativeDraft='';
    }
    const occupied=state.scanning || state.maintenance?.state==='running' || state.calibration?.state==='running';
    if (!visible) return;
    if (scope && !occupied && !pending && performance.now()>=next) {
      const requested=scope;
      pending=true;
      api('controller_status',{id:d.id}).then((result) => {
        if (scope!==requested) return;
        data=result; error='';
        if (!type) type=result.dual?.mode===1 ? 'dual' : 'native';
      }).catch((e) => {
        if (scope===requested) {data=null;error=e.message;}
      }).finally(() => {pending=false; next=scope===requested ? performance.now()+2000 : 0;render();});
    }
    $('controller-message').textContent= !scope ? 'Select a connected STS3215 to read its settings.' :
      occupied ? 'Controller reads pause while another device operation is running.' : error || (!data ? 'Reading controller settings…' : '');
    const r=data, dual=r?.dual, current=dual?.mode || 0;
    const saved=r?.saved, supported=r?.precision_mask || 0;
    const running=r?.operating_mode===0 && r.torque===1;
    const modeText={0:'Position',1:'Speed',2:'PWM',3:'Multi-turn position',4:'Current'};
    const available=Boolean(scope && r && !occupied);
    const editable=available && r.torque===0 && r.lock===1 && !r.alarm;
    fields($('controller-summary'), r ? [
      ['Position controller selected',name(current)],
      ['Regulating now',r.torque!==1 ? 'No · torque '+(r.torque===0 ? 'released' : 'state '+r.torque) :
        current && running ? (dual.regulating && !dual.fault ? 'Yes · dual feedback' : 'No · dual loop inactive') :
        [0,3].includes(r.operating_mode) ? 'Native position mode · torque enabled' : 'Position loop inactive'],
      ['Operating mode',modeText[r.operating_mode] || String(r.operating_mode)],
      ['Saved position controller',saved ? name(saved.mode)+' · generation '+saved.generation : dual ? 'Readback unavailable' : 'Native STS settings'],
      ['Servo alarm',r.alarm ? 'Flags '+r.alarm : 'Clear']
    ] : []);
    $('controller-types').hidden=!r;
    for (const button of $('controller-types').querySelectorAll('button'))
      button.setAttribute('aria-pressed',String(type===button.dataset.controller));
    const showNative=type==='native' && r, showDual=type==='dual' && dual, showPrecision=type==='precision' && supported;
    let rows=[];
    if (showNative) rows=[['Native feedback',current===0 ? 'Selected' : 'Available · not selected'],
      ...Object.values(native).map(([key,label]) => [label,r.native[key]])];
    if (type==='dual' && r) rows=dual ? [
      ['Dual feedback',current ? 'Selected' : 'Available · not selected'],
      ['Rotor map',dual.map_percent ? (current ? 'Enabled' : 'Configured, inactive')+' · '+dual.map_percent+'%' : 'Off · 0%'],
      ['Rotor map contribution',dual.map_pwm_exact ? dual.map_pwm+' PWM' :
        'Full range unavailable · legacy 8-bit value '+dual.legacy_map_pwm],
      ['Dual feedback fault',dual.fault ? 'Fault '+dual.fault : 'Clear'],
      ...Object.entries(gains).map(([key,label]) => [label+' · runtime / saved',
        dual[key]+' / '+(saved?.[key] ?? 'Unavailable')])
    ] : [['Dual feedback','Unavailable on this firmware']];
    if (type==='precision' && r) {
      const p=r.precision;
      if (r.precision_error) rows.push(['Precision status readback',r.precision_error]);
      for (const [bit,label,key] of [[1,'Motor position and output bias','motor_position'],[2,'Velocity feedforward','velocity_feedforward'],
        [4,'Output-angle correction','output_correction'],[8,'Motor drive model','drive_compensation'],
        [16,'Motion observer','observer'],[32,'Trajectory feedforward','trajectory_feedforward'],
        [64,'Reversal compensation','backlash'],[128,'Planner velocity in speed target','planner_velocity']]) {
        const val=!(supported&bit) ? 'Unavailable on this firmware' : !p ? 'Status unavailable' :
          p.active_flags&bit ? 'Regulating' : p.configured_flags&bit ? 'Enabled · inactive' : 'Off';
        rows.push([label,val]);
        if (supported&bit) rows.push([label+' · saved',saved ? (saved[key] ? 'Enabled' : 'Off') : 'Unavailable']);
      }
      const sample=r.observer_sample;
      const observed=Boolean(sample && (sample.motor_tick || sample.direction_flags));
      const format=(value)=>Number(value.toFixed(2)).toString();
      const modelRows=[];
      if (r.observer_error) modelRows.push(['Observer readback',r.observer_error]);
      if (observed && (p?.configured_flags & 16)) modelRows.push(
        ['Last estimated speed',format(sample.speed_counts_s)+' counts/s'],
        ['Last estimated disturbance',sample.disturbance_counts_s2+' counts/s²']);
      if (observed && (p?.configured_flags & 32)) modelRows.push(['Last trajectory feedforward',sample.feedforward_pwm+' PWM']);
      if (observed && (p?.configured_flags & 64)) modelRows.push(['Last reversal correction rate',format(sample.takeup_counts_s)+' counts/s']);
      fields($('precision-status'),p ? [['Output bias',p.bias_counts+' counts'],
        ['Applied feedforward',p.feedforward_pwm+' PWM'],['Output tracking error',p.tracking_error_counts+' counts'],
        ['Saturation',p.saturated ? 'Yes' : 'No'],['Motor updates',p.motor_updates],...modelRows] : modelRows);
    }
    fields($('controller-values'),rows);
    $('native-coefficients').hidden=!showNative;
    $('native-save').disabled=!editable;
    if (showNative) {
      const address=Number($('native-field').value), value=r.native[native[address][0]];
      const draft=scope+'/'+address+'/'+value;
      if (draft!==nativeDraft) {
        nativeDraft=draft;
        $('native-value').max=address>=26 ? 16 : 254;
        $('native-value').value=value;
      }
    }
    const haveProfile=Boolean(saved && report?.uid===r?.uid && report?.generation===saved.generation);
    $('tune-form').hidden=!(haveProfile && (showNative || showDual || showPrecision));
    $('tune-mode').closest('label').hidden=type==='precision';
    $('dual-coefficients').hidden=!showDual;
    $('dual-coefficients').disabled=!showDual;
    $('precision-box').hidden=!showPrecision;
    $('precision-box').disabled=!showPrecision;
    $('controller-save').disabled=!editable || !haveProfile;
  }
  document.addEventListener('DOMContentLoaded',() => {
    $('controller-types').addEventListener('click',(e) => {
      const choice=e.target.closest('button')?.dataset.controller;
      if (types.includes(choice)) {type=choice;render();}
    });
    $('native-field').onchange=render;
    $('native-coefficients').onsubmit=async (e) => {
      e.preventDefault();
      if (!data || $('native-save').disabled) return;
      const address=Number($('native-field').value);
      try {
        await api('register_set',{id:data.id,address,expected:data.native[native[address][0]],
          value:Number($('native-value').value),keep_view:true});
        notice('Native setting saved and verified.');
      } catch (e) {notice(e.message);}
      invalidate();
    };
    document.addEventListener('studio-view-changed',() => queueMicrotask(render));
  });
  return {render, section, invalidate};
})();
