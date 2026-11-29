'use strict';
const CalibrationGuide = (() => {
  const el = id => document.getElementById(id);
  let available = false, preparation = null, submitting = false, resumable = null;
  let tracker=null, inspected=null, trackerKey=null, railNodes=[], redrawScope=null;
  let waitingOperator=null, confirmingToken=null;
  const statuses={pending:['○','Waiting','gray'],not_run:['–','Not run','gray'],running:['▶','Running','active'],
    completed:['✓','Complete','green'],verified:['✓','Verified','green'],retained:['↶','Retained','amber'],
    inconclusive:['?','Inconclusive','amber'],warning:['!','Check','amber'],candidate:['◈','Awaiting readback','amber'],
    skipped:['–','Skipped','gray'],stopped:['■','Stopped','amber'],failed:['×','Failed','red'],
    rejected:['×','Rejected','red'],retry:['↻','Retry','amber'],partial:['◷','Partial record','amber']};

  function paintTracker(item, key, active=false, preview=false) {
    const steps=item?.steps || [];
    const panel=el('wizard-tracker');
    panel.hidden=el('wizard-detail').hidden=!steps.length;
    if (!steps.length) { tracker=null; return; }
    const signature=JSON.stringify([key,steps.map(s=>s.id || s.label)]);
    if (signature!==trackerKey) {
      inspected=null; trackerKey=signature;
      const rail=el('wizard-rail');
      railNodes=steps.map((step,i)=>{
        const li=document.createElement('li'),button=document.createElement('button');
        const icon=document.createElement('span'),label=document.createElement('small');
        button.type='button'; icon.className='wizard-dot'; icon.setAttribute('aria-hidden','true');
        button.append(icon,label); li.append(button);
        button.onclick=()=>{ inspected=i; repaint(); };
        return {li,button,icon,label};
      });
      rail.replaceChildren(...railNodes.map(row=>row.li));
    }
    tracker={item,key,active,preview};
    let current=steps.findIndex(s=>item.current_stage ? s.id===item.current_stage : s.state==='running');
    if (current<0) current=steps.findIndex(s=>['failed','rejected','stopped'].includes(s.state));
    if (current<0) current=steps.reduce((last,s,i)=>!['pending','not_run','skipped'].includes(s.state)?i:last,0);
    const focused=inspected??current;
    const fraction = (n)=>Number.isFinite(n)?Math.max(0,Math.min(1,n)):null;
    steps.forEach((s,i)=>{
      const {button,icon,label}=railNodes[i];
      const [mark,status,tone]=statuses[s.retry?'retry':s.state] || ['·',s.state || 'Waiting','gray'];
      icon.textContent=mark; label.textContent=s.short || s.label;
      button.dataset.tone=tone; button.title=s.label+' · '+status;
      button.setAttribute('aria-label', 'Step '+(i+1)+' of '+steps.length+' · '+button.title);
      button.setAttribute('aria-pressed',String(focused===i));
      button.setAttribute('aria-current',s.state==='running'?'step':'false');
    });
    const s=steps[focused], currentStep=steps[current];
    const pct=fraction(item.stage_progress??currentStep.fraction);
    const oldInterrupted=!item.current_stage && ['failed','rejected','stopped'].includes(item.archive?.outcome);
    const total=oldInterrupted?null:fraction(item.progress);
    text('wizard-stage-title',(preview?'Ready · ':'')+'Step '+(current+1)+' of '+steps.length+' · '+currentStep.label+
      (active && pct!==null?' · '+Math.round(100*pct)+'%':''));
    text('wizard-total',total===null ? (oldInterrupted?steps.filter(s=>['verified','completed','retained','inconclusive'].includes(s.state)).length+
      '/'+steps.length+' stages completed':'') : 'Overall '+Math.round(total*100)+'%');
    const bar=el('wizard-overall'); bar.hidden=total===null; bar.value=total??0;
    const state=(statuses[s.retry?'retry':s.state]||['',s.state])[1];
    text('wizard-inspected','Step '+(focused+1)+' · '+s.label+' · '+state+
      (['running','partial'].includes(s.state) && fraction(s.fraction)!==null?' · '+Math.round(s.fraction*100)+'%':''));
    text('wizard-benefit',s.benefit || '');
    text('wizard-criterion',s.criterion?'Target · '+s.criterion:'');
    const actual=active && focused===current && item.message!==s.label ? item.message : s.detail;
    text('wizard-actual',actual?(s.state==='running'?'Now · ':'Result · ')+actual:'');
    const list=el('wizard-facts'), facts=s.facts || [], factKey=JSON.stringify(facts);
    if(list.dataset.facts!==factKey) {
      list.dataset.facts=factKey;
      list.replaceChildren(...facts.flatMap(([k,v])=>{
        const a=document.createElement('dt'),b=document.createElement('dd'); a.textContent=k; b.textContent=v; return [a,b];
      }));
    }
    el('wizard-follow').hidden=inspected===null || !active;
    el('wizard-rerun').hidden=active || preview || !available || !key;
    el('wizard-rerun').textContent=s.id==='output_map'?'Repeat output map…':resumable?'Resume recording…':'Run wizard again…';
    tracker.stage=s.id; tracker.current=currentStep.id;
  }
  function repaint() {
    if (!tracker) return;
    paintTracker(tracker.item,tracker.key,tracker.active,tracker.preview);
    if (redrawScope) redrawScope();
  }
  function stagePlots(plots, live=false) {
    if (!tracker || tracker.preview) return plots;
    const s=tracker.item.steps.find(step=>step.id===tracker.stage);
    const extra=s?.plots || [];
    if (live) return tracker.active && tracker.stage===tracker.current ? [...plots,...extra] : extra;
    const tests={drive:/model speed|held-out speed|holdout motor speed|applied motor drive|measured rotor speed/i,
      output_filter:/AS5600 register/i,rotor:/rotor fit|rotor compensation|directional friction|cogging/i,
      output_map:/independent passes|full-turn encoder|stored output encoder|local returns|loaded output|preload/i,
      returns:/settled output|bidirectional return gap/i};
    const matches=plots.filter(p=>p.wizard_stage ? p.wizard_stage===tracker.stage : tests[tracker.stage]?.test(p.title));
    return [...extra.filter(p=>!matches.some(other=>other.title===p.title)),...matches];
  }

  function identity(session, device) {
    return session.source === 'live' && device?.uid &&
      JSON.stringify([session.port, device.id, device.uid]);
  }

  function text(id, value) {
    const node = el(id);
    if (node.textContent !== value) node.textContent = value;
  }

  function showError(message) {
    text('guided-error', message);
    el('guided-error').hidden = !message;
  }

  function duration(seconds) {
    const rounded = Math.ceil(Math.max(0, seconds));
    return Math.floor(rounded / 60) + ':' + String(rounded % 60).padStart(2, '0');
  }

  function registerPlot(window, clockHz) {
    if (!window?.points?.length || !(clockHz > 0)) return null;
    const start = window.points[0][0];
    const series = [['RAW ANGLE', 0], ['ANGLE', 2]].map(([name, stamp]) => {
      const x = [], y = [];
      let previous, origin;
      for (const point of window.points) {
        const tick = point[stamp], value = point[stamp+1];
        if (!Number.isInteger(tick) || !Number.isInteger(value)) { x.push(null); y.push(null); continue; }
        if (tick === previous) continue;
        if (previous !== undefined && ((tick - previous) | 0) < 0) { x.push(null); y.push(null); }
        if (origin === undefined) origin = value;
        x.push(((tick - start) | 0) / clockHz);
        y.push((value - origin + 6144) % 4096 - 2048);
        previous = tick;
      }
      return {name,x,y};
    });
    return {title:'AS5600 register displacement', x_unit:'s', y_unit:'AS5600 counts',series};
  }

  function drawSteps(id, steps, details) {
    const list = el(id);
    const rows = steps.map(step => [step.label, step.state, details ? step.detail : '']);
    const key = JSON.stringify(rows);
    if (list.dataset.rows === key) return;
    list.dataset.rows = key;
    list.replaceChildren(...rows.map(([label, status, detail]) => {
      const item = document.createElement('li');
      item.dataset.state = status;
      if (status === 'running') item.setAttribute('aria-current', 'step');
      const name = document.createElement('span');
      name.textContent = label;
      const badge = document.createElement('small');
      badge.textContent = status === 'completed' ? 'Done' : status[0].toUpperCase() + status.slice(1);
      item.append(name, badge);
      if (detail) {
        const description = document.createElement('p');
        description.textContent = detail;
        item.append(description);
      }
      return item;
    }));
  }

  function drawEncoders(id, health, diagnostic) {
    const panel = el(id);
    panel.hidden = !health && !diagnostic;
    if (panel.hidden) return;
    const signature = JSON.stringify([health, diagnostic]);
    if (panel.dataset.report === signature) return;
    panel.dataset.report = signature;
    const expanded = panel.querySelector?.('details')?.open;
    panel.replaceChildren();
    const add = (parent, tag, value) => {
      const node = document.createElement(tag);
      node.textContent = value;
      parent.append(node);
      return node;
    };
    for (const [key, title] of [['output', 'AS5600 · Output shaft'], ['motor', 'MT6701 · Motor shaft']]) {
      const sensor = health?.sensors?.[key];
      if (!sensor) continue;
      const card = document.createElement('section');
      card.dataset.state = sensor.state;
      const states = {ok:'OK', warning:'Check', inconclusive:'Inconclusive', fault:'Fault'};
      add(card, 'h4', title + ' · ' + (states[sensor.state] || sensor.state));
      const facts = [];
      if (Number.isFinite(sensor.stationary_span_counts)) {
        const span = sensor.stationary_span_counts;
        facts.push('Rest span ' + span + (span === 1 ? ' count' : ' counts'));
      }
      const travel = (health.moves || []).map(move => move[key + '_counts']).filter(Number.isFinite);
      if (travel.length) facts.push('Moves ' + travel.map(n => (n > 0 ? '+' : '') + Number(n.toFixed(1))).join(' / ') + ' counts');
      if (Number.isFinite(sensor.errors_delta)) facts.push(sensor.errors_delta + ' read errors');
      if (facts.length) add(card, 'small', facts.join(' · '));
      if (sensor.reason) add(card, 'p', sensor.reason);
      if (sensor.action) add(card, 'p', sensor.action);
      if (key === 'output' && sensor.stationary_span_counts === 1)
        add(card, 'small', 'One count is 0.08789°. A stationary shaft can toggle between adjacent codes.');
      panel.append(card);
    }
    if (diagnostic) {
      const detail = document.createElement('details');
      detail.open = Boolean(expanded);
      const stateNames = {running:'Measuring', skipped:'Skipped', completed:'Complete', applied:'Saved and verified', retained:'Original retained',
        qualified:'Trial qualified', restored:'Original restored', inconclusive:'Inconclusive',
        interrupted:'Interrupted', fault:'Fault', unverified:'Readback unverified'};
      const outcome = stateNames[diagnostic.state] || diagnostic.state || 'In progress';
      add(detail, 'summary', 'AS5600 hysteresis · ' + outcome);
      if (diagnostic.reason) add(detail, 'p', diagnostic.reason);
      const facts = [];
      if (Number.isInteger(diagnostic.status)) {
        const field = [];
        field.push(diagnostic.status & 32 ? 'magnet detected' : 'magnet missing');
        if (diagnostic.status & 16) field.push('field too weak');
        if (diagnostic.status & 8) field.push('field too strong');
        facts.push(field.join(', '));
      }
      if (Number.isFinite(diagnostic.agc)) facts.push('AGC ' + diagnostic.agc);
      if (Number.isFinite(diagnostic.magnitude)) facts.push('magnitude ' + diagnostic.magnitude);
      if (facts.length) add(detail, 'p', facts.join(' · '));
      const conf = [];
      for (const [key, label] of [['baseline_conf', 'Original'], ['trial_conf', 'Trial'], ['active_conf', 'Readback']]) {
        const value = diagnostic[key];
        if (Number.isInteger(value) && (key !== 'active_conf' || diagnostic.state !== 'running'))
          conf.push(label + ' 0x' + value.toString(16).toUpperCase().padStart(4, '0') +
          ' (HYST ' + ((value >> 2) & 3) + ')');
      }
      if (conf.length) add(detail, 'small', conf.join(' · '));
      if (diagnostic.runs?.length) {
        const table = document.createElement('table');
        add(table, 'caption', 'RAW ANGLE / ANGLE');
        const header = document.createElement('tr');
        for (const label of ['Window', 'Original', 'HYST 1']) add(header, 'th', label).scope = 'col';
        table.append(header);
        const groups = new Map();
        for (const run of diagnostic.runs) {
          const rest = run.kind === 'rest';
          const label = rest ? 'Rest ' + run.repeat + ' · σ (counts)' :
            (run.direction > 0 ? 'Positive' : 'Negative') + ' ' + run.repeat + ' · delay (ms)';
          if (!groups.has(label)) groups.set(label, {});
          const values = rest ? [run.raw_rms_counts, run.angle_rms_counts] : [run.response_ms, run.angle_response_ms];
          let reading = 'Insufficient data';
          if (values.every(Number.isFinite)) {
            reading = values.map((n,i) => {
              if (rest) return n.toFixed(2);
              const key = i ? 'angle' : 'raw';
              const lo = run['lag_' + key + '_earliest_ms'], hi = run['lag_' + key + '_latest_ms'];
              return Number.isFinite(lo) && Number.isFinite(hi) ? lo.toFixed(1) + '…' + hi.toFixed(1) : n.toFixed(1);
            }).join(' / ') + (run.usable ? '' : ' · partial');
          }
          groups.get(label)[run.mode] = reading;
        }
        for (const [label, pair] of groups) {
          const row = document.createElement('tr');
          add(row, 'th', label).scope = 'row';
          for (const mode of ['baseline','trial']) add(row, 'td', pair[mode] || '—');
          table.append(row);
        }
        detail.append(table);
        add(detail, 'small', 'Rest shows standard deviation. Reversal delay is relative to detected MT6701 motion and includes gearbox play.');
      }
      panel.append(detail);
    }
  }

  function drawModels(id, metrics) {
    const lines = [];
    const range = metrics.drive_range;
    if (range) {
      const percent = n => (n / 10).toFixed(1) + '%';
      if (range.working_pwm)
        lines.push('Direct PWM · measured working range ' + range.working_pwm.map(percent).join('–'));
      else if (Number.isFinite(range.current_pwm))
        lines.push('Starting from rest · ' + percent(range.current_pwm) + ' · ' +
          (range.physical_sign > 0 ? 'forward' : 'reverse') + ' · trial ' + range.repeat);
      const threshold = range.working_threshold_pwm;
      if (Number.isFinite(threshold?.positive) && Number.isFinite(threshold?.negative))
        lines.push('Sustained movement · forward ' + percent(threshold.positive) + ', reverse ' + percent(threshold.negative));
      if (range.state === 'rejected') lines.push(range.reason);
    }
    for (const [stage, decision] of Object.entries(metrics.commissioning || {}))
      lines.push(stage[0].toUpperCase() + stage.slice(1) + ' comparison · ' + decision.reason);
    const conf = metrics.output_sensor_configuration;
    if (Number.isInteger(conf?.before)) {
      const sensor = value => [16,8,4,2][value >> 8 & 3] + '× filter, HYST ' +
        ((value >> 2 & 3) || 'off');
      let detail = sensor(conf.before);
      if (Number.isInteger(conf.after)) detail += conf.after === conf.before ? ' · verified' : ' → ' + sensor(conf.after);
      lines.push('AS5600 · ' + detail);
    }
    if (!metrics.output_correction?.local_returns?.targets?.length && Number.isFinite(metrics.center_map_change_counts))
      lines.push('Correction change at return target · ' + metrics.center_map_change_counts.toFixed(2) + ' counts');
    const gains = metrics.controller_tuning;
    if (gains) {
      const format = g => [g.position_gain, g.velocity_kp, g.velocity_ki].join(' / ');
      const values = gains.baseline_gains && gains.candidate_gains
        ? ' · position P / speed P / speed I: ' + format(gains.baseline_gains) + ' → ' + format(gains.candidate_gains)
        : '';
      lines.push('Controller tuning · ' + gains.state + values + '. ' + (gains.reason || ''));
    }
    const drive = metrics.drive_compensation;
    if (drive) lines.push('Motor drive model · ' + drive.state + '. ' + (drive.reason || ''));
    const output = metrics.output_correction;
    if (output) {
      const scores = Object.entries(output.scores || {});
      if (scores.length) {
        lines.push('Full-turn agreement · centered against the motor encoder');
        const degrees = (a, b) => a.toFixed(4) + '° → ' + b.toFixed(4) + '°';
        for (const [side, score] of scores) {
          if (!Number.isFinite(score.active_deg) || !Number.isFinite(score.candidate_deg)) continue;
          const values = [side + ' · RMS ' + degrees(score.active_deg, score.candidate_deg)];
          if (Number.isFinite(score.active_peak_deg) && Number.isFinite(score.candidate_peak_deg))
            values.push('peak ' + degrees(score.active_peak_deg, score.candidate_peak_deg));
          if (Number.isInteger(score.improved_sectors) && Number.isInteger(score.total_sectors))
            values.push(score.improved_sectors + '/' + score.total_sectors + ' sectors improved');
          lines.push(values.join(' · '));
        }
      }
      const local = output.local_returns;
      if (local) {
        const peak = local.peak_settled_error_counts;
        let detail = 'Local returns · ' + local.state;
        if (Number.isFinite(peak?.active) && Number.isFinite(peak?.candidate))
          detail += ' · peak settled error ' + peak.active.toFixed(2) + ' → ' + peak.candidate.toFixed(2) + ' counts';
        lines.push(detail + (local.reason ? '. ' + local.reason : ''));
      } else if (output.travel_improves_both === false) {
        lines.push('Local returns · skipped after full-turn validation');
      }
      if (output.state)
        lines.push('Output map · ' + output.state + (output.reason && output.reason !== local?.reason ? '. ' + output.reason : ''));
    }
    text(id, lines.join('\n'));
    el(id).hidden = !lines.length;
  }

  function render(session, device, cal, active, supported) {
    const current = identity(session, device);
    available = Boolean(current && supported && !active && !session.scanning && session.view === 'calibration');
    el('guided-open').disabled = !available || submitting;
    el('guided-open').hidden = active;
    el('stop-run').hidden = !active;
    const dialog = el('guided-dialog');
    if (dialog.open && (!available || preparation?.key !== current)) dialog.close();
    const guided = Boolean(active && cal.guided);
    const pending=cal.waiting_operator;
    waitingOperator=guided && pending?.token && pending.run_id===cal.run_id && device?.uid===pending.uid ?
      {...pending,id:device.id}:null;
    el('wizard-operator').hidden=!waitingOperator;
    if (waitingOperator) {
      text('wizard-operator-instruction',waitingOperator.message);
      el('wizard-confirm').disabled=confirmingToken===waitingOperator.token;
    }
    el('advanced-tests').hidden = guided;
    el('guided-live').hidden = !guided;
    if (guided) {
      paintTracker(cal,cal.run_id || current,true);
    } else if (active || !current || !supported || (tracker?.item.archive?.uid && tracker.item.archive.uid!==device?.uid)) {
      paintTracker(null,null);
    } else if (cal.wizard_plan && (!tracker || tracker.preview || !tracker.key)) {
      paintTracker({steps:cal.wizard_plan.filter(s=>s.id!=='output_map'),progress:0},current,false,true);
    } else if (!tracker && cal.guided && cal.steps) {
      paintTracker(cal,cal.run_id || current);
    }
    if (guided) {
      const steps = cal.steps || [];
      text('guided-phase', cal.phase === 'output_map' ? cal.message || 'Measuring output encoder correction' :
        steps.find(s => s.state === 'running')?.label || 'Automatic calibration');
      const timing = [];
      if (Number.isFinite(cal.elapsed_s)) timing.push(duration(cal.elapsed_s) + ' elapsed');
      if (Number.isFinite(cal.remaining_s)) timing.push('~' + duration(cal.remaining_s) + ' left');
      if (cal.max_minutes) timing.push(cal.max_minutes + ' min limit');
      text('guided-time', timing.join(' · '));
      drawEncoders('guided-live-encoders', !tracker || tracker.stage==='encoders'?cal.encoder_health:null,
        !tracker || tracker.stage==='output_filter'?cal.as5600:null);
      drawModels('guided-live-models', !tracker ? cal.metrics||cal :
        tracker.stage==='output_map'?{output_correction:(cal.metrics||cal).output_correction}:{});
    }
  }

  function renderResult(analysis, cal, uid) {
    const record = analysis.archive;
    resumable = record?.uid && analysis.resume_drive_run === record.run_id
      ? {uid:record.uid, run:record.run_id} : null;
    const recent = cal.guided && (!uid || uid === cal.uid) && record?.run_id === cal.run_id;
    const result = analysis.guided ? analysis : recent ? cal : null;
    const panel = el('guided-result');
    panel.hidden = !result;
    if (!result) return;
    if (result.steps?.length) paintTracker(result,record?.run_id || cal.run_id);
    const outcome = record?.outcome || cal.state;
    const steps = result.steps || [];
    const rejected = steps.some(step => step.state === 'rejected');
    const headings = {stopped:'Calibration stopped', failed:'Calibration interrupted', rejected:'Calibration rejected',snapshot:'Saved progress'};
    text('guided-outcome', headings[outcome] || (rejected ? 'Finished with a rejected result' : 'Calibration complete'));
    const message = analysis.summary?.decision || result.message || '';
    const decision = result.profile_decision || result.metrics?.profile_decision || '';
    text('guided-decision', [message, decision && !message.includes(decision) ? decision : '']
      .filter(Boolean).join(' · '));
    const scoped=result.steps?.some(s=>s.id) ? tracker?.stage : null;
    el('guided-outcome').hidden=el('guided-decision').hidden=Boolean(scoped && scoped!=='verify');
    drawModels('guided-result-models', scoped ? (scoped==='output_map'?{output_correction:(result.metrics||result).output_correction}:{}) : result.metrics || result);
    const readback = result.device_readback || result.metrics?.device_readback;
    const facts = [];
    if (readback) {
      if (Number.isInteger(readback.generation)) facts.push('Stored profile ' + readback.generation);
      if (Number.isFinite(readback.map_percent)) facts.push('rotor compensation ' + readback.map_percent + '%');
    }
    if (readback?.torque === 0) facts.push('torque released');
    else if (readback?.torque === 1) facts.push('torque still enabled');
    else if (['failed', 'stopped', 'rejected'].includes(outcome)) facts.push('torque unverified');
    if (Number.isInteger(readback?.alarm) && readback.alarm !== 0)
      facts.push('alarm 0x' + readback.alarm.toString(16).toUpperCase().padStart(2, '0'));
    text('guided-profile', facts.join(' · '));
    el('guided-profile').hidden = !facts.length || Boolean(scoped && scoped!=='verify');
    drawEncoders('guided-result-encoders', !scoped || scoped==='encoders' ? result.encoder_health || result.metrics?.encoder_health : null,
      !scoped || scoped==='output_filter' ? result.as5600 || result.metrics?.as5600 : null);
    drawSteps('guided-final-steps', steps, true);
    el('guided-final-steps').parentElement.hidden = Boolean(scoped) || !steps.length;
  }

  function init() {
    const dialog = el('guided-dialog');
    const scope = el('guided-scope');
    el('wizard-confirm').onclick=async()=>{
      const pending=waitingOperator;
      if (!pending || confirmingToken===pending.token) return;
      confirmingToken=pending.token;
      el('wizard-confirm').disabled=true;
      try {
        await api('calibrate_load_confirm',{id:pending.id,uid:pending.uid,run_id:pending.run_id,token:pending.token,ready:true});
        await refresh();
      } catch(error) {confirmingToken=null; el('wizard-confirm').disabled=false; notice(error.message);}
    };
    el('wizard-follow').onclick=()=>{inspected=null; repaint();};
    el('wizard-rerun').onclick=()=>{
      if (!available || submitting || !tracker || tracker.active || tracker.preview) return;
      const steps=tracker.item.steps;
      const record=tracker.item.archive;
      const device=state.devices.find(d=>d.id===state.selected);
      if (!device?.uid || (record?.uid && device.uid!==record.uid)) return;
      el('guided-open').onclick();
      if (!dialog.open || !steps) return;
      if (device.output_correction && device.as5600_diagnostics &&
          (tracker.stage==='output_map' || (steps.some(s=>s.id==='output_map') && !steps.some(s=>s.id==='drive')))){
        scope.value=tracker.item.loaded_output && device.loaded_output_sweep?'loaded_output':'output_only';chooseScope(device);
      } else if (device.output_correction && steps.some(s=>s.id==='output_map')) el('guided-full-turn').checked=true;
    };
    function syncResume() {
      const selected=!el('guided-resume-label').hidden && el('guided-resume-drive').checked;
      const keep=el('guided-keep-filter');
      keep.disabled=Boolean(selected);
      if (selected) keep.checked=true;
    }
    el('guided-resume-drive').onchange=syncResume;
    function chooseScope(device) {
      const supported=Boolean(device.loaded_output_sweep && device.output_correction && device.as5600_diagnostics);
      const loaded=scope.value==='loaded_output' && supported;
      const only = loaded || (scope.value === 'output_only' && device.output_correction && device.as5600_diagnostics);
      el('guided-loaded-option').disabled=el('guided-loaded-option').hidden=!supported;
      el('guided-load-fields').hidden=!loaded;
      text('guided-instructions',loaded?
        'Secure the housing and install a reversible, constant-torque pulley fixture. Leave 360° clear. Support the load during torque-off intervals. Start unloaded and wait for each load prompt.':
        'Secure the servo housing. Remove the lever, payload and any clamp from the output shaft. Leave the shaft free to rotate through 360° and keep your hands clear.');
      el('guided-filter-label').hidden = only || !device.as5600_diagnostics;
      el('guided-gap-label').hidden = el('guided-gap-note').hidden = only;
      el('guided-resume-label').hidden = only || !preparation?.resume;
      text('guided-scope-info', loaded ? 'Studio pauses for positive load, negative load and removal. A hanging weight on a rotating lever changes torque with angle.' : only ?
        'Studio measures the AS5600 across a full turn and tests the correction on matched returns. Motor gains, rotor and drive compensation, and sensor filtering keep their current settings.' :
        'Ready releases holding torque. Studio checks both encoders, measures the motor response and compares the proposed settings on matched returns.');
      el('guided-full-turn-label').hidden = only || !device.output_correction;
      el('guided-full-turn').disabled = only || !device.output_correction;
      el('guided-full-turn').checked = Boolean(only);
      syncResume();
    }
    scope.onchange = () => {
      const device = state.devices.find(d => d.id === state.selected);
      if (dialog.open && device) chooseScope(device);
    };
    el('guided-open').onclick = () => {
      if (!available || submitting || dialog.open) return;
      const device = state.devices.find(d => d.id === state.selected);
      const key = identity(state, device);
      if (!key) return;
      preparation = {id:device.id, uid:device.uid, key, request:crypto.randomUUID(),
        resume:resumable?.uid === device.uid ? resumable.run : null};
      text('guided-target', 'Servo ID ' + device.id + ' · MT6701 motor encoder · AS5600 output encoder');
      el('guided-form').reset();
      scope.value = 'sequence';
      el('guided-scope-label').hidden = !(device.output_correction && device.as5600_diagnostics);
      chooseScope(device);
      el('guided-keep-filter').checked = false;
      el('guided-resume-drive').checked = Boolean(preparation.resume);
      syncResume();
      el('guided-limit').closest('details').open = false;
      el('guided-ready').disabled = false;
      showError('');
      dialog.showModal();
    };
    el('guided-cancel').onclick = () => dialog.close();
    dialog.addEventListener('cancel', event => { if (submitting) event.preventDefault(); });
    dialog.addEventListener('close', () => { if (!dialog.open) preparation = null; });
    el('guided-form').onsubmit = async event => {
      event.preventDefault();
      const device = state.devices.find(d => d.id === state.selected);
      if (!dialog.open || !available || !preparation || preparation.key !== identity(state, device) || submitting) return;
      const limit = el('guided-limit');
      if (!limit.reportValidity()) return;
      const {id, uid, request} = preparation;
      const args = {id, uid, guided:true, ready:true, request_id:request};
      const outputScope=scope.value==='output_only' || scope.value==='loaded_output';
      const gap = el('guided-gap');
      if (scope.value === 'sequence' && gap.value !== '') {
        const value = Number(gap.value);
        if (!(value > 0 && value <= 180) || !gap.reportValidity()) {
          showError('Choose an encoder return gap above 0° and at most 180°.');
          return;
        }
        args.return_gap_target_deg = value;
      }
      if (!outputScope && preparation.resume && el('guided-resume-drive').checked) {
        args.resume_drive_run = preparation.resume;
        args.keep_sensor_settings = true;
      }
      if (!outputScope && device.as5600_diagnostics && el('guided-keep-filter').checked)
        args.keep_sensor_settings = true;
      if (device.output_correction && el('guided-full-turn').checked) args.full_turn_output = true;
      if (outputScope) {
        if (!device.output_correction || !device.as5600_diagnostics) {
          showError('The selected servo does not support AS5600 output correction.');
          return;
        }
        args.output_only = args.full_turn_output = true;
        if (scope.value==='loaded_output') {
          const mass=Number(el('guided-load-mass').value),radius=Number(el('guided-load-radius').value);
          if (!device.loaded_output_sweep || !Number.isFinite(mass) || !Number.isFinite(radius) ||
              mass<=0 || radius<=0 || !el('guided-load-supported').checked) {
            showError('Enter a positive mass and pulley radius and confirm the supported load.');return;
          }
          Object.assign(args,{loaded_output:true,load_mass_g:mass,pulley_radius_mm:radius,release_supported:true});
        }
      }
      if (limit.value !== '') args.max_minutes = Number(limit.value);
      submitting = true;
      el('guided-ready').disabled = el('guided-cancel').disabled = true;
      showError('');
      try {
        await api('calibrate', args);
        if (dialog.open) dialog.close();
        notice('');
        await refresh();
      } catch (error) {
        if (dialog.open) showError(error.message);
        else notice(error.message);
      } finally {
        submitting = false;
        el('guided-ready').disabled = el('guided-cancel').disabled = false;
        el('guided-open').disabled = !available;
      }
    };
  }

  document.addEventListener('DOMContentLoaded', init);
  return {render, renderResult, registerPlot,stagePlots,
    inspectedStage:()=>tracker && !tracker.preview ? tracker.stage : null,
    onStageChange:fn=>{redrawScope=fn;}};
})();
