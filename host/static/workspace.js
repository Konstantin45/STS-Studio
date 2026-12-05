'use strict';
const CalibrationSettings = (() => {
  const el = id => document.getElementById(id);
  let returnFocus=null, backdropPressed=false, busy=false;

  function open({trigger,focusId,error='',onConfirm,confirmLabel='Continue to test',testTitle=''}={}) {
    if (busy) return;
    const dialog=el('cal-setup-view'), message=el('calibration-settings-error');
    dialog.setAttribute('data-test-only',String(Boolean(testTitle)));
    el('calibration-settings-title').textContent=testTitle || 'Calibration settings';
    message.textContent=error;
    message.hidden=!error;
    const confirm=el('calibration-settings-confirm');
    el('calibration-settings-actions').hidden=!onConfirm;
    confirm.textContent=confirmLabel;
    confirm.disabled=false;
    confirm.onclick=async()=>{
      if (busy || confirm.disabled || !dialog.open || !onConfirm) return;
      confirm.disabled=true;
      try { await onConfirm(); } finally { confirm.disabled=busy; }
    };
    if (!dialog.open) {
      returnFocus=trigger || document.activeElement || el('calibration-settings');
      dialog.showModal(); // Native dialog supplies focus containment and inert background.
    }
    el('calibration-settings').setAttribute('aria-expanded','true');
    const target=el(focusId || (error?'calibration-settings-error':'calibration-settings-close'));
    target?.focus();
  }

  function close() {
    const dialog=el('cal-setup-view');
    if (dialog.open) dialog.close();
  }

  function setBusy(value) {
    busy=Boolean(value);
    el('calibration-settings').disabled=busy;
    if (busy) close();
  }

  function init() {
    const dialog=el('cal-setup-view');
    el('calibration-settings').onclick=()=>open({trigger:el('calibration-settings')});
    el('calibration-settings-close').onclick=close;
    dialog.oncancel=event=>{event.preventDefault();close();};
    dialog.onclose=()=>{
      if (dialog.open) return;
      el('calibration-settings').setAttribute('aria-expanded','false');
      el('calibration-settings-error').hidden=true;
      el('calibration-settings-actions').hidden=true;
      el('calibration-settings-confirm').onclick=null;
      backdropPressed=false;
      const visible=node=>node && !node.disabled && !node.hidden && node.isConnected && node.getClientRects().length;
      const target=[returnFocus,el('calibration-settings'),el('stop-run')].find(visible);
      returnFocus=null;
      target?.focus();
    };
    const outside=event=>{
      const box=dialog.getBoundingClientRect();
      return event.target===dialog && (event.clientX<box.left || event.clientX>box.right || event.clientY<box.top || event.clientY>box.bottom);
    };
    dialog.onpointerdown=event=>{backdropPressed=outside(event);};
    dialog.onclick=event=>{
      if (backdropPressed && outside(event)) close();
      backdropPressed=false;
    };
    document.addEventListener('studio-view-changed',()=>{
      if (el('calibration').hidden) close();
    });
  }

  document.addEventListener('DOMContentLoaded',init);
  return {open,close,setBusy};
})();

const StudioLayout = (() => {
  const byId = id => document.getElementById(id);
  let previousAnalysis=null;
  const facts = new Set(['servo_id','uid','run_id','source','selected_pwm','selected_segment']);
  const factLabels = {
    worst_feedback_gap_deg: 'Feedback return gap',
    mechanical_repeatability: 'Mechanical repeatability',
    settled_medians_from_above: 'Median by pair, from above',
    settled_medians_from_below: 'Median by pair, from below',
    settled_range_from_above: 'Range, from above',
    settled_range_from_below: 'Range, from below',
    corrected_folds_improving_both_directions: 'Replay folds improved both ways',
    recorded_pwm_levels: 'Recorded PWM levels',
    motor_model: 'Motor model'
  };

  function stageLabel(value) {
    const healthStages = {rest:'At rest', low:'Move below center', high:'Move above center', return:'Return below center', center:'Recenter'};
    const health = /^encoder-health-(rest|low|high|return|center)$/.exec(value);
    if (health) return 'Encoder check · ' + healthStages[health[1]];
    const filter = /^as5600-(baseline|trial)-(\d+)-(rest|approach|positive|negative|center)$/.exec(value);
    if (filter) {
      const phase = {rest:'At rest', approach:'Approach', positive:'Positive move', negative:'Negative move', center:'Recenter'};
      return 'AS5600 · ' + (filter[1] === 'baseline' ? 'Original' : 'HYST 1') + ' · ' + phase[filter[3]] + ' ' + filter[2];
    }
    const names={sequence:'Calibration sequence',drive:'Motor response',rotor:'Rotor compensation',returns:'Bidirectional returns',recenter:'Return to center',fixed_output:'Clamped output',stop_contact:'Approach to stops',lever_load:'Lever + weight','released-baseline':'Released baseline'};
    const pulse=/^fixed-(\d+)-pair-(\d+)-try-(\d+)-pwm-(-?\d+)-seat-(\d+)$/.exec(value);
    if(pulse)return 'PWM '+(Number(pulse[4])/10)+'% · pair '+pulse[2]+' · seat '+pulse[5]+(pulse[3]==='1'?'':' · attempt '+pulse[3]);
    let m=/^returns-(\d+)-(\d+)$/.exec(value);
    if(m)return 'Pair '+m[1]+' · leg '+m[2];
    m=/^rotor-(\d+)-(\d+)$/.exec(value);
    if(m)return 'Rotor pass '+m[1]+' · leg '+m[2];
    m=/^compare-(\d+)-(active|candidate)-(\d+)$/.exec(value);
    if(m)return (m[2]==='active'?'Stored':'Candidate')+' profile · pass '+m[1]+' · leg '+m[3];
    m=/^drive-(\d+)-(\d+)(?:-attempt-(\d+))?$/.exec(value);
    if(m)return 'Motor response · '+(Number(m[2])/10)+'% PWM · repeat '+m[1]+(m[3] && m[3]!=='1'?' · attempt '+m[3]:'');
    return names[value] || value || '';
  }

  function describeSegments(text) {
    return text.replace(/\b(?:returns-\d+-\d+|rotor-\d+-\d+|compare-\d+-(?:active|candidate)-\d+|drive-\d+-\d+(?:-attempt-\d+)?)\b/g, stageLabel);
  }

  function viewChanged() {
    window.scrollTo(0,0);
    const main = document.querySelector('main');
    main.scrollTop = 0;
    document.dispatchEvent(new Event('studio-view-changed'));
  }

  function redraw() {
    if (typeof state !== 'undefined' && state) render();
  }

  function selectSetup() {
    const picker = byId('setup-section');
    for (const option of picker.options) {
      const panel=byId(option.value);
      panel.classList.toggle('subpanel-off', option.value !== picker.value);
      const heading=panel.querySelector(':scope > h3, :scope > .card-head h3');
      if(heading && heading.textContent.trim()===option.text)heading.classList.add('visually-hidden');
    }
  }

  function init() {
    byId('setup-section').onchange = () => { selectSetup(); redraw(); };
    for (const id of ['analysis-plot-choice','live-plot-choice']) byId(id).onchange = redraw;
    for (const btn of byId('firmware-options').querySelectorAll('button')) btn.onclick = () => {
      for (const b of byId('firmware-options').querySelectorAll('button')) {
        const selected = b === btn;
        b.setAttribute('aria-pressed', selected);
        byId(b.dataset.firmware).hidden = !selected;
      }
      viewChanged();
    };
    selectSetup();
  }

  function definitionItems(id) {
    return [...byId(id).querySelectorAll('dt')].map(dt=>[dt,dt.nextElementSibling]);
  }

  function update(cal,analysis,active) {
    if(byId('calibration').hidden)return;
    const analysisId = analysis?.archive?.run_id || analysis?.run_id || '';
    if(analysisId!==previousAnalysis) {
      byId('analysis-plot-choice').dataset.structure='';
    }
    previousAnalysis=analysisId;
    const live=Boolean(active && cal.live_plot?.points?.length);
    byId('cal-run-view').hidden=!active;
    // Guided stages already show their status and progress in the stage map.
    // Leave this card only when it contains additional live measurements.
    const liveDetails=!byId('guided-live').hidden &&
      (!byId('guided-live-models').hidden || !byId('guided-live-encoders').hidden);
    byId('run-controls').hidden=!active || (cal.guided && !liveDetails);
    byId('cal-results-view').hidden=active;
    CalibrationSettings.setBusy(active);
    byId('live-empty').hidden=live;
    byId('live-tools').hidden=!live;
    for(const option of byId('setup-section').options) {
      if(['profile-box','tuning-box'].includes(option.value))option.disabled=byId(option.value).hidden;
    }
    if(byId('setup-section').selectedOptions[0]?.disabled) {
      byId('setup-section').value='hardware-setup';selectSetup();
    }
  }

  function showFacts(archive,source) {
    if(archive && source!=='live' && !byId('calibration').hidden) {
      byId('source').textContent='Saved recording';
    }
    const pairs=definitionItems('analysis-summary');
    const hasMotorModel=pairs.some(([term])=>(term.dataset.metric || term.textContent.trim().replaceAll(' ','_'))==='motor_model');
    const items=pairs.filter(([term,description])=>{
      const key=term.dataset.metric || term.textContent.trim().replaceAll(' ','_');
      term.dataset.metric=key;
      const value=description.textContent.trim();
      const omit=facts.has(key) || key.endsWith('_crc') || (key==='run_outcome' && value==='completed')
        || (key==='decision' && (value==='Measurements saved' || (hasMotorModel && value==='math domain error')));
      if(omit)term.hidden=description.hidden=true;
      else {
        const label=factLabels[key] || key[0].toUpperCase()+key.slice(1).replaceAll('_',' ');
        if(term.textContent!==label)term.textContent=label;
        if(key==='worst_feedback_gap_deg' && value!=='' && Number.isFinite(Number(value)))
          description.textContent=Number(value).toLocaleString('en-US',{maximumFractionDigits:5})+'°';
      }
      return !omit;
    });
    byId('result-facts').hidden = !items.length && byId('save-analysis').hidden;
  }

  function plot(container,plots) {
    // Old archives and live samples retain firmware PWM units (1000 = 100%).
    // Convert only the display copy, with explicit units on every PWM axis.
    const pwmUnits={'PWM':'PWM (%)','signed PWM':'PWM (%)','PWM counts':'PWM (%)',
      'PWM RMS':'PWM RMS (%)','RMSE (PWM counts)':'PWM RMSE (%)'};
    plots=plots.map(p=>{
      const x=pwmUnits[p.x_unit],y=pwmUnits[p.y_unit];
      if (!x && !y) return p;
      return {...p,x_unit:x || p.x_unit,y_unit:y || p.y_unit,
        series:p.series.map(s=>({...s,...(x?{x:s.x.map(v=>Number.isFinite(v)?v/10:v)}:{}),
          ...(y?{y:s.y.map(v=>Number.isFinite(v)?v/10:v)}:{})}))};
    });
    const live=container.id==='live-plots';
    if (CalibrationGuide.inspectedStage() && !byId('calibration').hidden) {
      byId(live?'live-tools':'analysis-choice-label').hidden=true;
      return plots;
    }
    const pick=byId(live?'live-plot-choice':'analysis-plot-choice');
    const titles=JSON.stringify(plots.map(p=>p.title));
    if(pick.dataset.structure!==titles) {
      const oldTitle=pick.dataset.structure && (!live || pick.selectedIndex > 0) ? pick.selectedOptions[0]?.textContent : null;
      pick.replaceChildren(...plots.map((p,i)=>new Option(p.title,String(i))));
      const found=plots.findIndex(p=>p.title===oldTitle);
      if(plots.length)pick.selectedIndex=Math.max(0,found);
      pick.dataset.structure=titles;
    }
    if(!live)byId('analysis-choice-label').hidden=plots.length<2;
    return plots.length ? [plots[Math.max(0,pick.selectedIndex)]] : [];
  }

  document.addEventListener('DOMContentLoaded',init);
  return {viewChanged, update, plot, showFacts, stageLabel, describeSegments};
})();
