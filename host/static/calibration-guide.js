'use strict';
const CalibrationGuide = (() => {
  const el = id => document.getElementById(id);
  let available = false, basicAvailable=false, launchContext=null, submitting=false, resumable=null;
  let launchDevice=null, launchIdentity=null, launchUid=null, request=null;
  let tracker=null, inspected=null, railNodes=[], redrawScope=null;
  let persistedProfile=null;
  let observedRun=null, lastActive=null, selectedArchive=null, latestArchive=null, archiveFocus=null;
  let resetView=null,lastRunId=null,resetPending=false,resetAvailable=false,resetRequest=null;
  let chain=null;
  let fullTurnPreference=null;
  const manualStages=new Set(['backlash','fixed_output']);
  const completedStates=new Set(['completed','verified','retained','warning']);
  const stageHistory=new Map(), archivesByUnit=new Map();
  const stageDisclosures=new Map(), parameterDisclosures=new Map();
  const plotArtifacts=new Map(), plotRequests=new Map(), plotErrors=new Map();
  let liveContext={}, sequenceForUnit=null, railOrder='';
  const groups=[
    ['Sensors',['preflight','encoders','output_filter']],
    ['Motor model',['range','drive']],
    ['Control',['controller','observer','trajectory_feedforward','rotor']],
    ['Output shaft',['output_map','backlash','fixed_output']],
    ['Validation',['returns','verify']]
  ];
  function sameMeasurementDevice(old={},now={}) {
    // These rows describe tests already performed in this chain. Later stages
    // deliberately change gains, filtering and maps; applicability of an input
    // to a new measurement is checked by the service, not inferred from its badge.
    return !['build','sensors'].some(key=>old[key]!==undefined && now[key]!==undefined &&
      JSON.stringify(old[key])!==JSON.stringify(now[key]));
  }
  const outcomes=new Set(['completed','verified','retained','warning','inconclusive','failed','rejected','stopped']);
  let waitingOperator=null, confirmingToken=null, waitingStep=null, submittedStep=null;
  let sourceFixtureDraft=null;
  const manualSetupTitles={fixed_output:'Prepare clamped output',lever_load:'Prepare lever + weight',stop_contact:'Prepare approach to stops'};
  let awaitingArchive=null;
  let catalogue={};
  const statuses={pending:['○','Waiting','gray'],not_run:['–','Not run','gray'],running:['▶','Running','active'],
    completed:['✓','Complete','green'],verified:['✓','Verified','green'],retained:['↶','Retained','amber'],
    inconclusive:['?','Inconclusive','amber'],warning:['!','Check','amber'],candidate:['◈','Awaiting readback','amber'],
    skipped:['–','Skipped','gray'],stopped:['■','Stopped','amber'],failed:['×','Failed','red'],
    rejected:['×','Rejected','red'],retry:['↻','Retry','amber'],partial:['◷','Partial record','amber'],
    unknown:['·','Not recorded','gray'],outside:['–','Outside run','gray']};

  const stages=[
    ['preflight','Preflight','Check servo and travel limits'],['encoders','Encoders','Check both encoders'],
    ['output_filter','Hysteresis','Test output sensor hysteresis'],['range','PWM range','Find usable motor drive'],
    ['drive','Motor model','Identify motor response'],['controller','Gains','Qualify controller gains'],
    ['observer','Observer','Estimate motor speed and disturbance'],['trajectory_feedforward','Feedforward','Compensate commanded acceleration'],
    ['rotor','Rotor map','Measure rotor disturbance'],['compare','Compare','Compare matched active and candidate returns'],
    ['output_map','Output map','Calibrate output encoder'],['backlash','Backlash','Compensate output reversal'],
    ['lever_load','Lever + weight','Measure bounded motion with a lever load'],
    ['fixed_output','Fixed output','Measure clamped shaft travel'],
    ['stop_contact','Approach to stops','Measure contact and release response'],
    ['returns','Returns','Measure bidirectional returns'],['verify','Readback','Verify stored profile and torque']
  ];
  const railStages=stages.filter(([id])=>id!=='compare');
  const sourceSequence=['preflight','encoders','range','drive','controller','rotor','returns','verify'];
  const sourceManual=new Set(['lever_load','fixed_output','stop_contact']);
  const sourceRail=new Set([...sourceSequence,'output_map',...sourceManual]);
  const sourceOutputAvailable=()=>Boolean(launchDevice?.source_calibration?.output_map_fixture_required && launchDevice.source_paired_snapshot);
  const releasedGate=step=>step?.released===true && (
    step.stage==='output_map' && ['prepare','cw','ccw','review'].includes(step.phase) ||
    step.stage==='returns' && step.phase==='bare' ||
    sourceManual.has(step.stage) && ['prepare','review'].includes(step.phase));
  const sourceTheory={
    encoders:{anchor:'backlash-control',image:'full',paragraphs:[
      'The motor encoder supplies feedback before gearbox clearance; the output encoder observes the shaft after it. Keeping clearance outside the fast motor loop avoids adding its delay to that loop.',
      'This STS uses MT6701 motor feedback and an AS5600 output sensor. Two working sensors do not mean output correction is active. A zero outer-loop speed disables ongoing position correction from the output encoder; inspect the saved outer-loop settings and output map.']},
    range:{anchor:'system-identification',paragraphs:[
      'Studio measures repeatable starts from rest to select the lower PWM bound. The upper bound is the configured ceiling, tested in both directions. Passing this range does not establish motor behavior at higher drive levels or under a different load.']},
    drive:{anchor:'system-identification',image:'cascade',paragraphs:[
      'The motor model connects PWM, speed and friction. Original capture steps down through drive levels with random signs; fitting estimates motor response and PWM nonlinearity.',
      'Motor settle time is an explicit experiment setting, not an automatically measured optimum. It controls the duration of PWM segments and is separate from waiting for the released shaft to settle. The lower PWM bound comes from the range measurement; the upper bound is the configured tested ceiling.',
      'Model/control cycle time is the MCU controller period. Capture period is how often the host requests measurements; they need not match. Measurement details show recorded periods when available. These are run-specific settings, not universal DS3225 values.']},
    controller:{anchor:'calculating-the-control-parameters',image:'full',paragraphs:[
      'Cascade control combines a position P loop with a velocity PI loop. A Kalman observer estimates motor state; feedforward adds model-based effort. Pole placement calculates gains from the motor model.',
      'The inertia margin allows for increased load inertia in that gain calculation. It does not measure the payload or prove stability with a particular load.',
      'This stage saves source coefficients and measures returns; it does not automatically optimize gains under load. Check saved inertia margin, feedforward and outer-loop parameters. Blocks shown in the complete design can be present in the software while their saved configuration leaves them inactive.']},
    rotor:{anchor:'the-complete-control-loop',paragraphs:[
      'Motor-angle tables compensate repeatable position-dependent force and friction. They are separate from output-encoder correction.',
      'Original sweeps collect both directions. Phase coverage and saved tables identify the accepted measurement. The measured before/after returns remain an informational comparison, not an additional map-rejection criterion.']},
    output_map:{anchor:'the-complete-control-loop',image:'full',paragraphs:[
      'Output-encoder nonlinearity has its own correction. The outer output-feedback loop shifts the motor reference to take up gearbox clearance; this is separate from the inner motor loops.',
      'The original measurement needs motion across the measurement range under constant clockwise torque, then under constant counterclockwise torque. A free shaft, a narrow arc or a lever whose torque changes with angle does not reproduce that experiment. An output map is accepted separately; completing the free-shaft sequence does not create one.']}
  };
  function renderTheory(step,item) {
    const spec=item.method==='servoproject_7a80c914_sts_banks_v1'?sourceTheory[step.id]:null;
    const panel=el('wizard-theory');panel.hidden=!spec;
    if (!spec || panel.dataset.stage===step.id) return;
    panel.dataset.stage=step.id;
    el('wizard-theory-text').replaceChildren(...spec.paragraphs.map(value=>{
      const p=document.createElement('p');p.textContent=value;return p;
    }));
    el('wizard-theory-source').href='https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/Doc/Theory.md#'+spec.anchor;
    el('wizard-theory-figure').hidden=!spec.image;
    if (spec.image) {
      const src='/assets/servoproject/'+spec.image+'-control-loop.png';
      el('wizard-theory-image').src=el('wizard-theory-open').href=src;
      el('wizard-theory-image').alt=spec.image==='cascade'?
        'Original ServoProject cascade: position P, velocity PI, motor-current model and Kalman observer.':
        'Original ServoProject complete design with motor loops, force compensation, output-encoder correction and outer feedback.';
    }
  }
  function renderFixtureCalculation() {
    const mass=Number(el('source-gate-mass').value),diameter=Number(el('source-gate-diameter').value),radius=diameter/2;
    el('source-gate-radius').value=diameter>0?String(radius):'';
    sourceFixtureDraft={fixture:'drum',load_mass_g:el('source-gate-mass').value,pulley_radius_mm:el('source-gate-radius').value};
    try { sessionStorage.setItem('output-fixture:'+launchUid,JSON.stringify(sourceFixtureDraft)); } catch (_) {}
    const kgcm=mass*radius/10000,nm=kgcm*.0980665,travel=2*Math.PI*radius;
    const valid=[mass,radius,kgcm,nm,travel].every(v=>Number.isFinite(v) && v>0);
    text('source-gate-calculation',valid?
      `Static load moment: ${nm.toFixed(3)} N·m (${kgcm.toFixed(2)} kgf·cm).`+
      ` One-turn weight travel: ${travel.toFixed(0)} mm; allow about ${Math.ceil((travel+50)/10)*10} mm of clear travel including end clearance.`:
      'Enter the actual total mass and winding diameter to calculate the load.');
    const suggestion='';
    text('source-gate-suggestion',suggestion);
    el('source-gate-suggestion').hidden=!suggestion;
  }
  function renderReleasedGate() {
    const step=waitingStep,dialog=el('source-stage-gate');
    if (!releasedGate(step) || !tracker?.active || state?.view!=='calibration') {
      if (dialog.open) dialog.close();
      return;
    }
    const output=step.stage==='output_map', review=step.phase==='review';
    const fields=output && step.phase==='prepare', manual=sourceManual.has(step.stage) && step.phase==='prepare';
    if (dialog.dataset.token!==step.token) {
      dialog.dataset.token=step.token;
      text('source-gate-error','');el('source-gate-error').hidden=true;
      if (manual) {
        el('source-gate-clamped').checked=el('source-gate-manual-supported').checked=false;
        el('source-gate-output-guard').value='2';
        el('source-gate-stops-ready').checked=false;
      }
      if (fields) {
        if (!sourceFixtureDraft) {
          try { sourceFixtureDraft=JSON.parse(sessionStorage.getItem('output-fixture:'+launchUid)); } catch (_) {}
        }
        el('source-gate-fixture').value='drum';
        el('source-gate-mass').value=sourceFixtureDraft?.load_mass_g ?? '200';
        el('source-gate-radius').value=sourceFixtureDraft?.pulley_radius_mm ?? '25';
        const radius=Number(el('source-gate-radius').value);
        el('source-gate-diameter').value=Number.isFinite(radius) && radius>0?String(radius*2):'';
        el('source-gate-supported').checked=false;
      }
    }
    const title=output?{prepare:'Prepare clockwise load',cw:'Prepare clockwise load',
      ccw:'Rewind for counterclockwise load',review:'Review output correction'}[step.phase]:
      step.stage==='returns'?'Remove the fixture for free-shaft qualification':
      (review?'Review ':'Prepare ')+(step.stage==='stop_contact'?'contact and release':step.stage==='lever_load'?'lever + weight measurement':'clamped-output measurement');
    text('source-stage-gate-title',title);text('source-stage-gate-message',step.message || '');
    el('source-gate-fixture-fields').hidden=!fields;
    el('source-gate-manual-fields').hidden=!manual;
    el('source-gate-lever-fields').hidden=step.stage!=='lever_load';
    el('source-gate-stops-fields').hidden=step.stage!=='stop_contact';
    el('source-gate-clamped-label').hidden=step.stage!=='fixed_output';
    el('source-gate-output-guard-label').hidden=step.stage!=='fixed_output';
    if (fields) renderFixtureCalculation();
    const picture=step.stage==='stop_contact'?'stops':step.stage==='lever_load'?'lever':step.stage==='fixed_output'?'clamped':'drum';
    el('source-gate-picture').src='/assets/fixture-'+picture+'.svg'+(output && !review?'#'+(step.phase==='ccw'?'ccw':'cw'):'');
    el('source-gate-picture').alt=picture==='external'?'A lever and fixed guide pulley at two angles: the perpendicular moment arm changes despite the same hanging mass':
      picture==='drum'?(step.phase==='ccw'?'Counterclockwise load: bottle on the left of the drum.':'Clockwise load: bottle on the right of the drum.'):
      picture==='stops'?'Rod starting between two fixed stops, with a free angular arc and short contact distances from the shaft':
      picture==='lever'?'Lever load showing shaft-to-load distance':'Output lever restrained by rigid stops in both directions';
    el('source-gate-picture').hidden=review || step.stage==='returns';
    text('source-gate-picture-note',output && !review?
      'Viewed from the drum end. Keep the cable in one layer. The picture shows the load direction; the motor sweeps both ways.':
      step.stage==='stop_contact'?'Start between the stops. Studio approaches, holds and retreats automatically. Do not hang a weight for this test.':
      step.stage==='lever_load'?'This is a bounded-load diagnostic, not a full-turn encoder map.':'');
    if (manual && step.stage==='lever_load') renderHoldingSetup();
    else text('source-gate-manual-supported-text','The fixture and load are supported while torque is off.');
    const plots=review?stagePlots([],true):[];
    el('source-gate-plots').hidden=!review || !plots.length;
    const measured=tracker.item.steps.find(s=>s.id===step.stage),report=measured?.trial_report;
    const reportBox=el('source-gate-report');reportBox.hidden=!review || !(report?.rows?.length || measured?.facts?.length);
    if (!reportBox.hidden && reportBox.dataset.token!==step.token) {
      reportBox.dataset.token=step.token;reportBox.replaceChildren();
      for (const [name,value] of measured.facts || []) {const p=document.createElement('p');p.textContent=name+': '+value;reportBox.append(p);}
      if (report?.rows?.length) {
        const title=document.createElement('h3'),table=document.createElement('table'),head=document.createElement('tr');
        title.textContent=report.title;reportBox.append(title);table.append(head);
        for (const name of report.columns) {const th=document.createElement('th');th.textContent=name;head.append(th);}
        for (const values of report.rows) {
          const row=document.createElement('tr');
          for (const [value,detail] of values) {const td=document.createElement('td');td.textContent=[value,detail].filter(Boolean).join(' — ');row.append(td);}
          table.append(row);
        }
        reportBox.append(table);
      }
    }
    const awaitingPlot=output && review && !plots.length;
    if (awaitingPlot) text('source-gate-picture-note','Loading the recorded output plot. Apply becomes available when the plot is shown.');
    for (const [id,action] of [['source-gate-ready','continue'],['source-gate-skip','skip'],['source-gate-cancel','cancel']]) {
      el(id).disabled=!step['can_'+action] || submittedStep===step.token || action==='continue' && awaitingPlot;
      el(id).hidden=!step['can_'+action];
    }
    text('source-gate-ready',submittedStep===step.token?'Starting…':review?output?'Apply map':'Finish':'Ready');
    text('source-gate-skip',output?'Skip output map':'Skip measurement');
    if (!dialog.open) {CalibrationSettings.close();dialog.showModal();}
    if (plots.length && typeof renderPlots==='function') renderPlots(el('source-gate-plots'),plots,step.token+':'+plots.length);
  }
  function sourceScopeNote(item) {
    const output=item.steps?.find(s=>s.id==='output_map');
    const scope=completedStates.has(output?.state)?'Output map has a recorded measurement.':output?.state==='skipped'?
      'Output map was skipped.':item.output_map_present===false?'Output map has not been measured in this profile.':
      'Output map requires its own constant-torque measurement.';
    return scope+' Load and clamped-output checks are separate manual measurements.';
  }
  function visualStatus(step) {
    if (step.internalCheck) return ['?',step.internalCheck==='verify'?'Verifying':'Preparing','active'];
    if (step.state==='preparation') return ['○','Preparation required','gray'];
    if (step.manualMeasurement && (step.state==='recorded' || completedStates.has(step.state)))
      return ['✓','Recorded','gray'];
    if (step.chainScoped) {
      if (completedStates.has(step.state)) return ['✓','Complete','green'];
      if (['failed','rejected','stopped','inconclusive','partial'].includes(step.state)) return ['×','Rejected','red'];
      if (['running','candidate'].includes(step.state)) return ['▶','Running','active'];
      return ['–','Not run','gray'];
    }
    if (step.state==='prior' && step.previousResult)
      return ['?','Previous '+visualStatus(step.previousResult)[1].toLowerCase(),'amber'];
    if (step.warnings?.some(w=>w?.reason && !w.recovery && w.kind!=='recovered_sampling') && ['completed','verified','retained'].includes(step.state))
      return ['!',step.state==='retained'?'Kept with warning':'Passed with warning','amber'];
    return statuses[step.retry && step.state==='running'?'retry':step.state] || ['·',step.state || 'Waiting','gray'];
  }
  function sourceRangeReport(range) {
    const trials=range?.trials?.filter(trial=>trial.motion) || [];
    if (!trials.length) return null;
    const value=(number,unit)=>Number.isFinite(number)?number.toFixed(3)+' '+unit:'Not recorded';
    return {title:'Recorded PWM range probes',
      columns:['Source PWM / trial','Recorded window','Tail speed','Travel','Tail variation','Stop'],
      note:'Tail speeds describe short recorded bursts, not a sustainable maximum. Each encoder uses its own acquisition timestamps. Internal motor acquisition gaps are not measured by these receipts; the full speed range is not qualified by this table.',
      rows:trials.map(trial=>{const m=trial.motion;return [
        [String(trial.level)+' / 1023',(trial.sign>0?'+':'−')+' direction · repetition '+(trial.repeat+1)],
        [value(m.device_seconds,'s'),String(m.samples)+' paired receipts'],
        ['Motor '+value(m.tail_motor_speed_deg_s,'°/s'),'Output '+value(m.tail_output_speed_deg_s,'°/s')],
        ['Motor '+value(m.motor_travel_deg,'°'),'Output '+value(m.output_travel_deg,'°')],
        [value(m.tail_p10_p90_span_deg_s,'°/s'),'Motor tail P10–P90 span'],
        [(trial.stop_reason || 'Not recorded').replaceAll('_',' '),'Physical PWM peak '+value(m.physical_pwm_peak,'/ 1000')]
      ];})};
  }
  function renderStageReport(step) {
    const warnings=(step.warnings || []).filter(w=>w?.reason && !w.recovery && w.kind!=='recovered_sampling');
    const pane=el('wizard-warnings'),list=el('wizard-warning-list'),warningKey=JSON.stringify(warnings);
    pane.hidden=!warnings.length;
    text('wizard-warning-title','Warnings');
    if (list.dataset.key!==warningKey) {
      list.dataset.key=warningKey;
      list.replaceChildren(...warnings.map(w=>{
        const li=document.createElement('li'),outcome=document.createElement('strong');
        outcome.textContent=w.reason;li.append(outcome);
        return li;
      }));
    }
    const report=step.trial_report, panel=el('wizard-trials');
    panel.hidden=!report?.rows?.length;
    if (panel.hidden) return;
    const key=JSON.stringify(report);
    if (panel.dataset.key===key) return;
    panel.dataset.key=key;text('wizard-trial-title',report.title);text('wizard-trial-note',report.note || '');
    const heading=document.createElement('tr');
    for (const label of report.columns) {
      const th=document.createElement('th');th.scope='col';th.textContent=label;heading.append(th);
    }
    el('wizard-trial-head').replaceChildren(heading);
    el('wizard-trial-body').replaceChildren(...report.rows.map(cells=>{
      const row=document.createElement('tr');
      cells.forEach(([label,detail],i)=>{
        const cell=document.createElement(i===0?'th':'td'),value=document.createElement('span');
        if (i===0) cell.scope='row';
        value.textContent=label;cell.append(value);
        if (detail) {const secondary=document.createElement('small');secondary.textContent=detail;cell.append(secondary);}
        row.append(cell);
      });
      return row;
    }));
  }
  function renderParameters(step, disclosureKey) {
    const panel=el('wizard-parameters'), report=step.parameter_table;
    if (panel.dataset.stage!==disclosureKey) {
      if (panel.dataset.stage) parameterDisclosures.set(panel.dataset.stage,Boolean(panel.open));
      panel.open=parameterDisclosures.get(disclosureKey) || false;
      panel.dataset.stage=disclosureKey;
    }
    panel.hidden=!report;
    if (panel.hidden) return;
    const key=JSON.stringify(report);
    if (panel.dataset.key===key) return;
    panel.dataset.key=key;text('wizard-parameter-note',report.note || '');
    const heading=document.createElement('tr');
    for (const label of report.columns) {
      const cell=document.createElement('th');cell.scope='col';cell.textContent=label;heading.append(cell);
    }
    el('wizard-parameter-head').replaceChildren(heading);
    el('wizard-parameter-body').replaceChildren(...(report.rows || []).map(values=>{
      const row=document.createElement('tr');
      values.forEach((value,i)=>{
        const cell=document.createElement(i===0?'th':'td');
        if (i===0) cell.scope='row';
        cell.textContent=value;row.append(cell);
      });
      return row;
    }));
    const sections=el('wizard-parameter-sections');
    sections.replaceChildren(...(report.sections || []).map(section=>{
      const detail=document.createElement('details'), summary=document.createElement('summary');
      summary.textContent=section.title;detail.append(summary);
      // Full tables can have 1025 rows. Create their cells only when opened.
      detail.ontoggle=()=>{
        if (!detail.open || detail.dataset.loaded) return;
        detail.dataset.loaded='true';
        const scroll=document.createElement('div'), table=document.createElement('table');
        scroll.className='table-scroll';
        const head=document.createElement('thead'), row=document.createElement('tr');
        for (const label of section.columns) {const cell=document.createElement('th');cell.scope='col';cell.textContent=label;row.append(cell);}
        head.append(row);table.append(head);
        const body=document.createElement('tbody');
        for (const values of section.rows) {
          const row=document.createElement('tr');
          values.forEach((value,i)=>{const cell=document.createElement(i===0?'th':'td');if(i===0)cell.scope='row';cell.textContent=value;row.append(cell);});
          body.append(row);
        }
        table.append(body);scroll.append(table);detail.append(scroll);
      };
      return detail;
    }));
  }
  const basicTests=['preflight','verify','fixed_output','returns'];
  const precisionTests=['observer','trajectory_feedforward','backlash'];
  const canTest=id=>launchDevice?.source_calibration ? available && (launchDevice.source_calibration.sequence?.includes(id) ||
    id==='output_map' && sourceOutputAvailable() || launchDevice.source_paired_snapshot && launchDevice.source_calibration.manual_tests?.includes(id)) : available || basicAvailable && basicTests.includes(id);
  const descriptions={
    preflight:'Studio reads the servo ID, saved profile, travel limits and alarms before allowing motion.',
    encoders:'Studio records both encoders at rest, then turns the shaft a short distance each way to check that both sensors detect the change in direction.',
    output_filter:'Studio checks whether one count of hysteresis reduces flicker in the output encoder reading. Small reversals show whether the encoder still detects a change in direction.',
    range:'Starting from rest, the motor receives short pulses in each direction. Studio finds the lowest drive level that keeps the motor turning reliably.',
    drive:'Studio measures how motor speed changes at several drive levels. It builds a model from the first pass and checks how well it predicts speed on a separate pass.',
    controller:'The servo repeats the same moves with the saved gains and the proposed gains. Studio compares how closely it follows the target, how it settles and how much drive it uses.',
    observer:'Studio checks whether motor position and applied drive predict speed and disturbances on a separate recording. It then compares both settings on repeated movements.',
    trajectory_feedforward:'The servo can add drive when the target accelerates. Studio compares tracking and motor effort during repeated changes of speed and direction.',
    backlash:'Requires calibrated opposing loads. The output rotates under two known load magnitudes, each applied in both directions. Studio measures gear clearance and tests the proposed correction during repeated reversals.',
    rotor:'Some rotor angles take more motor effort than others. Studio measures that effort in both directions and tests the proposed correction on separate recordings before trying it on the servo.',
    compare:'The servo approaches the same targets from both directions with each profile. Studio compares position error and motor effort to decide which profile to keep.',
    output_map:'The servo turns through a full revolution in both directions. Studio compares the output angle with the geared motor angle, then checks the correction on fresh passes and at several stopping positions.',
    fixed_output:'With the output clamped, short motor pulses take up play in the gears and flex in the mechanism. The motor encoder measures their combined effect while the output encoder checks that the clamp holds.',
    lever_load:'With a known mass on the lever, Studio approaches the same angles from both directions and measures loaded holding error and oscillation at the saved controller settings.',
    stop_contact:'Studio slowly locates both stops and finds which PWM ceilings allow repeatable contact and release. It then varies speed, acceleration, retreat distance and preload duration one at a time. Repeated passes measure release delay, relative motor/output travel and settling at the saved gains; no coefficients are changed.',
    returns:'The servo approaches the same target from opposite directions three times. Studio compares each pair of settled output angles to show how much the stopping position depends on the direction of approach.',
    verify:'Studio reads the stored profile from the servo and checks that torque is off, settings are locked and no alarm is active.'
  };
  function describeStage(s, eligible, mounted, loaded, unavailable, resume) {
    const current=tracker.active && tracker.stage===tracker.current;
    const bareSetup='Secure the housing, remove the lever and load, and clear a full turn. Studio prepares a working area near the middle of the permitted range and waits for both shafts to settle. Keep hands clear until motion ends.';
    let setup='';
    if (current) {
      if (s.id==='verify') setup='Leave the servo connected until readback finishes.';
      else if (s.id==='preflight') setup='Keep the shaft clear while Studio checks the servo.';
      else if (s.id==='fixed_output') setup='Keep the output clamped and your hands clear until the pulses finish.';
      else if (s.id==='stop_contact') setup='Keep both stops secured and hands clear. The rod approaches and retreats automatically.';
      else if (mounted || loaded) setup='Keep the load supported even when torque is released.';
      else setup='Leave the shaft free and keep your hands clear until motion stops.';
    } else if (!tracker.active) {
      if (s.id==='preflight') setup=eligible && available
        ? 'Release torque for a stationary test. Before starting the calibration sequence: '+bareSetup
        : 'Support any attached load before releasing torque.';
      else if (s.id==='verify') setup='Leave the servo connected with torque released until readback finishes.';
      else if (s.id==='fixed_output') setup='Clamp the output in both directions and keep your hands clear of the shaft.';
      else if (s.id==='lever_load') setup='Secure the housing and lever, measure the shaft-to-load distance, and support the hanging mass whenever torque is off. Only the configured small arc will be measured.';
      else if (s.id==='stop_contact') setup='Secure two stops close to the shaft, leaving a free angular arc. Start with the rod between them and no hanging weight. Run opens this test’s settings and Ready confirmation.';
      else if (s.id==='output_map' && tracker.item.method==='servoproject_7a80c914_sts_banks_v1') setup='Prepare a single-layer clockwise winding with the bottle at the top and clear travel for one full turn. Run opens the mass, drum diameter and Ready controls.';
      else if (mounted) setup='Support the joint even when torque is released and keep the allowed arc clear.';
      else if (loaded && s.id==='backlash') setup='Start with the pulley unloaded and support it during torque release. Apply, reverse and remove the selected mass when Studio prompts.';
      else if (loaded) setup='Secure the pulley, clear a full turn and support the load whenever torque is released. Start unloaded and change the load only when prompted.';
      else if (s.id==='backlash') setup='Record Output map with the constant-torque pulley at two different masses, then select the pulley here to compare reversals.';
      else setup=bareSetup;
      if (resume && el('guided-resume-drive').checked)
        setup+=' A continuation from a saved motor recording keeps its recorded working area.';
    }
    if (current && waitingOperator && ['output_map','backlash'].includes(s.id)) setup='';
    if (unavailable) setup=[setup,unavailable].filter(Boolean).join(' ');
    const description=tracker.item.method==='servoproject_7a80c914_sts_banks_v1' ? s.criterion || s.detail :
      descriptions[s.id] || s.description || [s.what,s.how].filter(Boolean).join(' ') || s.benefit || '';
    text('wizard-explanation',[description,setup].filter(Boolean).join(' '));
  }
  const operations={
    preflight:{identity:'Servo identity and saved profile',range:'Native travel and operating mode',guard:'Torque and alarm checks'},
    encoders:{output:'AS5600 at rest',motor:'MT6701 at rest',moves:'Small reversals'},
    output_filter:{baseline:'Read sensor configuration',trial:'Compare hysteresis settings',decision:'Select sensor setting'},
    range:{positive:'Positive drive threshold',negative:'Negative drive threshold',interval:'Qualify PWM range'},
    drive:{record:'Record motor response',fit:'Fit drive model',holdout:'Check independent data'},
    controller:{candidate:'Select gains',compare:'Matched controller returns',stored:'Read saved gains'},
    ...Object.fromEntries(precisionTests.map(id=>[id,{fit:'Fit correction',holdout:'Check independent data',compare:'Compare both settings',stored:'Verify saved correction'}])),
    backlash:{fit:'Measure clearance',holdout:'Check independent load sweeps',positive:'Apply positive load',
      negative:'Reverse the load',remove:'Remove load',compare:'Compare both settings',stored:'Verify saved correction'},
    rotor:{capture:'Capture rotor response',trial:'Capture with temporary gains',coverage:'Check phase coverage',
      compare:'Compare active and candidate maps',stored:'Read saved rotor map'},
    compare:{a:'Record active profile',b:'Record candidate profile',decision:'Evaluate matched returns'},
    output_map:{positive:'Confirm positive preload',negative:'Confirm negative preload',remove:'Remove preload',
      travel:'Validate full-turn sweeps',returns:'Check local returns',decision:'Select output map'},
    fixed_output:{rest:'Record clamped baseline','10':'1% PWM','20':'2% PWM','30':'3% PWM','40':'4% PWM'},
    returns:{'1':'Return pair 1','2':'Return pair 2','3':'Return pair 3',decision:'Check return gap'},
    verify:{profile:'Read stored profile',torque:'Confirm release',lock:'Check settings lock',alarm:'Check alarm flags'}
  };
  const requiredChecks={
    preflight:['identity','range','guard'],encoders:['motor','output','moves'],
    output_filter:['baseline','decision'],range:['positive','negative','interval'],drive:['record','fit','holdout'],
    controller:['candidate','compare','stored'],rotor:['coverage','compare','stored'],
    ...Object.fromEntries(precisionTests.map(id=>[id,['fit','holdout','compare','stored']])),
    output_map:['travel','returns','decision'],returns:['1','2','3'],verify:['profile','torque','lock','alarm']
  };
  function evidencedStep(step) {
    if (step.state!=='completed' && step.state!=='verified') return step;
    const tasks=step.tasks || {};
    const keys=step.id==='fixed_output' ? ['rest',...Object.keys(operations.fixed_output).filter(k=>/^\d+$/.test(k) && tasks[k]?.[0]!=='skipped')] : requiredChecks[step.id];
    if (!keys) return step;
    const good=k=>['completed','verified','applied','retained'].includes(tasks[k]?.[0]);
    const physical=step.physical_trial_qualification;
    const acceptedPhysical=['observer','trajectory_feedforward'].includes(step.id) &&
      physical?.method==='accepted_physical_matrix_v1' && physical.stage===step.id &&
      Number.isInteger(physical.generation) && [2,3].includes(physical.workload_count) &&
      /^[a-f0-9]{64}$/.test(physical.matrix_sha256 || '') &&
      tasks.holdout?.[0]==='inconclusive' && tasks.compare?.[0]==='verified' && tasks.stored?.[0]==='verified';
    if (acceptedPhysical && keys.every(k=>k==='holdout' || good(k))) return step;
    if (keys.every(good) && (step.id!=='fixed_output' || keys.length>1)) return step;
    const state=Object.values(tasks).some(t=>['completed','verified','applied','retained'].includes(t[0]))?'partial':'unknown';
    return {...step,state,detail:'The run reported completion. Evidence for all required checks is unavailable.'};
  }
  function operationNote(stage,task,status,note) {
    if (!note) return '';
    if (stage==='rotor') {
      const pass=note.match(/^(\d+)\/(\d+) verified\b/i);
      if ((task==='capture' || task==='trial') && pass) return pass[1]+' of '+pass[2]+' passes verified.';
      if (task==='coverage' && status==='rejected' && /phase|samples/i.test(note))
        return 'Some motor angles had too few samples to validate the map.';
      if (task==='stored' && /original map verified/i.test(note))
        return 'The servo returned the original map on readback.';
    }
    if (note.length<=104) return note;
    const sentence=note.split(/(?:\. (?=[A-Z])| · |; )/)[0];
    if (sentence.length<=104) return sentence.replace(/[.,;:]?$/,'.');
    return note.substring(0,100).replace(/\s+\S*$/,'').replace(/[.,;:]?$/,'…');
  }
  function drawOperations(s,item,live) {
    const box=el('wizard-tasks');
    const sourceMethod=item.method==='servoproject_7a80c914_sts_banks_v1';
    const evidence=sourceMethod?{source:[s.state,s.detail || s.criterion]}:
      ['outside','not_run','pending'].includes(s.state)?{}:{...s.tasks};
    if (live && s.state==='running' && !item.waiting_step) {
      const m=item.message || '', phase=item.phase;
      let key;
      if (s.id==='range' && phase==='range') key=m.match(/\b(positive|negative)\b/i)?.[1].toLowerCase();
      if (s.id==='drive' && phase==='drive') key=/fitting|validating/i.test(m)?'fit':'record';
      if (s.id==='rotor' && phase==='rotor' && item.total===8) key=/temporary.gain/i.test(m)?'trial':'capture';
      if (s.id==='rotor' && phase==='compare') key='compare';
      if (s.id==='returns' && phase==='returns') key=m.match(/pair (\d+) of/i)?.[1];
      const duty=s.id==='fixed_output' && phase==='fixed_output' && m.match(/([\d.]+)% PWM/);
      if (duty) key=String(Number(duty[1])*10);
      if (s.id==='compare' && phase==='compare') key=/candidate profile/i.test(m)?'b':'a';
      if (s.id==='controller' && phase==='compare') key='compare';
      if (s.id==='output_filter' && /compar/i.test(m)) key='trial';
      if (s.id==='encoders' && /reversals/i.test(m)) key='moves';
      if (s.id==='output_map' || (s.id==='backlash' && item.waiting_operator)) key=item.waiting_operator?.phase;
      if (s.id==='drive' && key==='record' && ['partial','not_run'].includes(evidence[key]?.[0]))
        evidence[key]=['running',evidence[key][1]];
      else if (key && !evidence[key]) evidence[key]=['running',m];
    }
    let pending=tracker.preview || s.state==='pending' || live ? 'pending' : 'unknown';
    if (s.state==='not_run' || s.state==='outside' || s.state==='skipped') pending=s.detail?.includes('No verified')?'unknown':'not_run';
    const rows=sourceMethod?[['source','Source stage criterion']]:Object.entries({...operations[s.id],...(evidence.holding?{holding:'Observe extended holding'}:{})}).sort(([a],[b])=>Number(b==='rest')-Number(a==='rest')).filter(([k])=>
      !['output_map','backlash'].includes(s.id) || !['positive','negative','remove'].includes(k) ||
      (s.id==='output_map'?item.loaded_output:item.loaded_backlash) || evidence[k]);
    const measurements=[];
    const content=rows.map(([k,label])=>{
      if (s.id==='rotor' && k==='capture') {
        const acquisition=item.metrics?.rotor_acquisition || item.individual_metrics?.rotor_acquisition;
        const source=acquisition?.gain_source;
        if (source) label=/temporary/i.test(source)?'Capture with temporary model gains':
          /installed|stored/i.test(source)?'Capture with stored gains':label;
      }
      const [status,detail]=evidence[k] || [pending,''];
      const [icon,name,tone]=statuses[status] || statuses.unknown;
      const raw=String(detail ?? '').trim();
      const prefix=[' · ',': ','. '].find(separator=>raw.startsWith(name+separator));
      const note=raw===name?'':prefix?raw.slice(name.length+prefix.length):raw;
      const summary=operationNote(s.id,k,status,note);
      if (summary!==note) measurements.push([label,note]);
      return [label,icon,name,summary,tone];
    });
    const key=JSON.stringify(content);
    if (box.dataset.content===key) return measurements;
    box.dataset.content=key;
    box.replaceChildren(...content.map(([label,mark,outcome,summary,tone])=>{
      const li=document.createElement('li'),icon=document.createElement('span'),title=document.createElement('strong');
      const status=document.createElement('span'), detail=document.createElement('span');
      li.dataset.tone=tone;
      icon.className='operation-icon';icon.textContent=mark;icon.setAttribute('aria-hidden','true');
      title.className='operation-title';title.textContent=label;
      status.className='operation-status';status.textContent=outcome;
      li.append(icon,title,status);
      if (summary) {detail.className='operation-note';detail.textContent=summary;li.append(detail);}
      return li;
    }));
    box.hidden=!content.length;
    return measurements;
  }
  function comparisonOwner(cal) {
    const owners=['controller','rotor','output_map',...precisionTests];
    const stage=cal.test_stage || cal.archive?.stage || cal.stage;
    if (owners.includes(stage)) return stage;
    const labels=[cal.live_plot?.label,...(cal.segments || []).map(s=>s.label).reverse()];
    for (const label of labels) {
      const name=/^compare-(controller|rotor|output|observer|trajectory_feedforward|backlash)-/.exec(label || '')?.[1];
      if (name) return name==='output'?'output_map':name;
    }
    if (owners.includes(cal.current_stage)) return cal.current_stage;
    return null;
  }
  function individual(cal) {
    const record=cal.archive, stage=record?.stage || cal.stage;
    const metrics={...cal.metrics,...cal.individual_metrics}, evidence=cal.individual_evidence || {};
    const outcome=record?.outcome || cal.state, live=outcome==='running';
    const message=cal.summary?.decision || cal.message || metrics.profile_decision || '';
    const segments=cal.segments || [], phase=cal.phase || '';
    const rotor=metrics.rotor_acquisition || {}, readback=metrics.device_readback || cal.device_readback;
    const comparison=phase==='compare' || metrics.comparison || evidence.compare || segments.some(s=>s.label?.startsWith('compare-')) ||
      cal.plots?.some(p=>/^Matched (returns|tracking)/i.test(p.title));
    const owner=comparison?comparisonOwner(cal):null;
    const included=new Set(['preflight',stage,'verify']);
    if (stage==='drive') included.add('range');
    if (stage==='sequence') ['range','drive','controller','rotor','returns'].forEach(id=>included.add(id));
    if (owner) included.add(owner);
    const failed=['failed','stopped','rejected'].includes(outcome);
    const finalReadback=readback && (readback.purpose==='final' ||
      (!readback.purpose && !live && (outcome==='completed' || (outcome==='rejected' && cal.final_phase==='verify'))));
    let current=live ? phase : failed && cal.final_phase ? cal.final_phase : stage;
    if (current==='compare') current=owner;
    if (current && !included.has(current)) current=stage;
    const attempts=rotor.attempts || [];
    const rows=stages.filter(([id])=>id!=='compare' && included.has(id)).map(([id,short,label])=>{
      const row={id,short,label};
      if (evidence[id]) Object.assign(row,evidence[id]);
      row.state='pending'; row.detail='';
      if (id==='preflight' && ['identity','range','guard'].every(key=>evidence[id]?.tasks?.[key]?.[0]==='verified'))
        Object.assign(row,{state:'completed',detail:'Preflight passed before acquisition.'});
      if (id==='range' && metrics.drive_range?.state==='qualified') row.state='completed';
      if (id===stage && !live && (!failed || current===stage)) {
        row.state=outcome==='completed' ? (evidence[id]?.state || (/retain/i.test(message)?'retained':'unknown')) :
          outcome==='snapshot'?'partial':outcome || 'unknown';
        row.detail=evidence[id]?.detail || message;
      } else if (id===stage && failed && (attempts.length || segments.length)) {
        row.state='partial';
        row.detail='Measurements were recorded before the run stopped.';
      }
      if (id==='rotor') {
        row.criterion='Cover every motor phase bin in both directions and improve held-out effort.';
        row.facts=[...attempts.filter(a=>a.reason).map(a=>['Capture interruption',a.reason]),
          ...(row.facts || []).filter(([k])=>!['Phase coverage','After capture'].includes(k))];
        if (live && phase==='rotor' && current===id) {
          const trial=attempts.length>1 || /temporary.gain/i.test(cal.message || '');
          row.retry=trial;
          if (!attempts.length) row.facts.push(['Attempt',trial?'2 · temporary gains':'1 · saved gains']);
          if (cal.total===8) row.facts.push(['Recording',String(Math.min(8,cal.step+1))+' / 8']);
        }
        row.tasks={...row.tasks};
        for (const [i,a] of attempts.entries()) {
          const key=i||a.prefix==='rotor-trial'?'trial':'capture';
          row.tasks[key] ||= [{captured:a.verified_segments===8?'completed':'partial',incomplete:'stopped',blocked_before_staging:'rejected'}[a.state] || (live?'running':'partial'),
            (a.verified_segments??0)+'/8 verified'];
        }
        if (live && phase==='rotor' && current===id && cal.total===8) {
          const key=row.retry?'trial':'capture';
          row.tasks[key]=['running','Recording '+(cal.step+1)+' of 8'];
        }
        if (!live && /phase bin/i.test(message)) row.tasks.coverage ||= ['rejected','Incomplete training coverage.'];
        if (row.tasks.coverage?.[0]==='rejected' && !comparison) row.tasks.compare=['not_run','Phase coverage failed.'];
        if (rotor.profile_restored && Number.isInteger(readback?.generation) && Number.isInteger(readback.map_percent) &&
            rotor.incumbent_generation===readback.generation &&
            rotor.incumbent_map_percent===readback.map_percent) row.tasks.stored ||= ['retained','Original map verified.'];
        if (attempts.length===1 && !live && !row.tasks.trial) row.tasks.trial=['not_run',''];
      }
      if (id===owner) {
        const key=id==='output_map'?'returns':'compare';
        row.tasks={...row.tasks};
        const previous=evidence.compare;
        if (previous?.facts?.length) row.facts=[...(row.facts || []),...previous.facts];
        if (previous?.plots?.length) row.plots=[...(row.plots || []),...previous.plots];
        if (previous?.tasks?.decision) row.tasks[key] ||= previous.tasks.decision;
        if (live && phase==='compare') row.tasks[key]=['running',cal.message || 'Recording matched returns.'];
        else if (!row.tasks[key]) {
          if (metrics.comparison) row.tasks[key]=['partial','A comparison was recorded. Its outcome was not verified.'];
          else if (!live) row.tasks[key]=['partial','Comparison recording exists. Its decision was not recorded.'];
        }
      }
      if (id==='returns' && metrics.returns?.pairs)
        row.facts=row.facts || metrics.returns.pairs.filter(p=>Number.isFinite(p.signed_deg)).map(p=>['Pair '+p.pair,p.signed_deg.toFixed(5)+'°']);
      if (id==='verify' && finalReadback) {
        row.tasks={};row.facts=[];
        if (Number.isInteger(readback.generation)) {
          row.tasks.profile=['verified','Generation '+readback.generation];
          row.facts.push(['Stored profile','Generation '+readback.generation]);
        }
        if (Number.isFinite(readback.map_percent)) row.facts.push(['Rotor map',readback.map_percent+'%']);
        for (const [key,label,expected] of [['torque','Torque',0],['lock','Settings lock',1],['alarm','Alarm',0]]) {
          if (!Number.isInteger(readback[key])) continue;
          row.tasks[key]=[readback[key]===expected?'verified':'warning',String(readback[key])];
          row.facts.push([label,key==='torque'?(readback.torque===0?'Released':'Enabled'):String(readback[key])]);
        }
        const checks=Object.values(row.tasks);
        row.state=checks.some(([state])=>state==='warning')?'warning':checks.length===4?'verified':'partial';
      } else if (!live && row.state==='pending') {
        row.state='not_run';row.detail='No verified result was recorded for this step.';
      }
      if (id==='verify' && readback && !finalReadback) {row.tasks={};row.facts=[];}
      if (live && current===id) Object.assign(row,{state:'running',fraction:cal.progress,detail:cal.message});
      if (failed && current===id && (id!=='verify' || !finalReadback)) Object.assign(row,{state:outcome,detail:message});
      return row;
    });
    return {history_context:cal.history_context,prerequisite_source:cal.prerequisite_source,sequence:cal.sequence,steps:rows,individual:true,state:outcome,uid:record?.uid || cal.uid,fixture:cal.fixture,phase,total:cal.total,current_stage:current,
      comparisonOwner:owner,stage_progress:live?cal.progress:null,
      message:cal.message,archive:record,device_readback:readback};
  }
  function historyFor(uid) {
    if (!stageHistory.has(uid)) {
      let stored={};
      try { stored=JSON.parse(localStorage.getItem('sts-stage-results:'+uid)) || {}; } catch (_) { /* No browser storage. */ }
      stageHistory.set(uid,stored);
    }
    return stageHistory.get(uid);
  }
  function remember(uid,run,rows,time,archived=false,context={}) {
    if (!uid || !run || !Number.isFinite(time)) return;
    const history=historyFor(uid);
    let changed=false;
    for (const row of rows) {
      if (!outcomes.has(row.state) || !railStages.some(([id])=>id===row.id)) continue;
      const old=history[row.id],detail=row.detail || '';
      const warnings=row.warnings || [];
      if (old && (old.time>time && !(archived && old.run===run) || old.run===run && old.state===row.state &&
          old.detail===detail && (!archived || JSON.stringify(old.context || {})===JSON.stringify(context)) && JSON.stringify(old.warnings || [])===JSON.stringify(warnings))) continue;
      history[row.id]={run,time,state:row.state,detail,context,...(warnings.length?{warnings}:{})};
      changed=true;
    }
    if (changed) {
      try {localStorage.setItem('sts-stage-results:'+uid,JSON.stringify(history));} catch (_) { /* The live session still has the results. */ }
    }
  }
  function loadHistory(uid,runs) {
    if (!uid || uid!==launchDevice?.uid) return;
    archivesByUnit.set(uid,runs.filter(rec=>rec.uid===uid).sort((a,b)=>
      (Date.parse(b.completed_at)||0)-(Date.parse(a.completed_at)||0)));
    latestArchive=archivesByUnit.get(uid)[0]?.run_id || null;
    for (const run of [...runs].reverse()) {
      if (run.uid!==uid || !run.stage_results) continue;
      const rows=Object.entries(run.stage_results).map(([id,row])=>({...row,id}));
      remember(uid,run.run_id,rows,Date.parse(run.completed_at),true,run.history_context);
    }
    if (tracker) repaint();
  }
  function saveChain() {
    if (!launchUid) return;
    try {
      const key='sts-calibration-chain:'+launchUid;
      if (chain) sessionStorage.setItem(key,JSON.stringify(chain));
      else sessionStorage.removeItem(key);
    } catch (_) { /* Keep the current chain in memory if storage is full. */ }
  }
  function sameChainRun(run) {
    return chain && (run===chain.id || chain.runs.includes(run) ||
      (archivesByUnit.get(chain.uid) || []).some(record=>record.run_id===run && record.chain_id===chain.id));
  }
  function mergeChainStep(row,run,context,live=false) {
    const prior=chain.rows[row.id], records=archivesByUnit.get(chain.uid) || [];
    const incoming=records.findIndex(rec=>rec.run_id===run);
    const previous=records.findIndex(rec=>rec.run_id===prior?.chainRun);
    if (live || !prior || !prior.chainRun || prior.chainRun===run ||
        incoming>=0 && (previous<0 || incoming<previous)) {
      chain.rows[row.id]={...row,context,chainRun:run};
    }
    if (!chain.planned.includes(row.id)) chain.planned.push(row.id);
    return chain.rows[row.id];
  }
  function chainOrder() {
    if (!chain) return [];
    if (launchDevice?.source_calibration) return launchDevice.source_calibration.sequence.filter(id=>chain.planned.includes(id) && chain.rows[id]?.state!=='skipped');
    return chain.order.filter(id=>!manualStages.has(id) && chain.planned.includes(id) && chain.rows[id]?.state!=='skipped' &&
      (!precisionTests.includes(id) || launchDevice?.[id]));
  }
  function precedingFailure(stage) {
    const order=chainOrder(),index=chain.order.indexOf(stage);
    if (index<0) return null;
    return order.filter(id=>chain.order.indexOf(id)<index).find(id=>!completedStates.has(chain.rows[id]?.state)) || null;
  }
  function continuationTarget() {
    if (resetView || !chain || tracker?.chainId!==chain.id) return 'preflight';
    const order=chainOrder();
    if (inspected && order.includes(inspected) && !precedingFailure(inspected)) return inspected;
    return order.find(id=>!completedStates.has(chain.rows[id]?.state)) || null;
  }
  function setResetView(value) {
    resetView=value;
    try {
      const key='sts-calibration-view:'+launchUid;
      if (value) sessionStorage.setItem(key,JSON.stringify(value));
      else sessionStorage.removeItem(key);
    } catch (_) { /* Preserve the view in memory if browser storage is unavailable. */ }
  }

  async function resetWizard() {
    if (!resetAvailable || !launchIdentity || tracker?.active || submitting || resetPending || el('wizard-reset').disabled) return;
    const uid=launchUid,id=launchDevice.id,originalIdentity=launchIdentity;
    resetPending=true;
    showError('');
    updateLaunchControls();
    try {
      if (launchDevice.source_calibration) {
        if (!resetRequest) resetRequest={id,uid,request_id:crypto.randomUUID()};
        const result=await api('calibration_reset',resetRequest);
        if (!result?.run_id || result.uid!==uid) throw new Error('The source reset worker did not identify this servo.');
        resetRequest=null;
        notice('Source reset is running. Completion requires the saved neutral profile to read back correctly.');
        await refresh();
        return;
      }
      if (!resetRequest) {
        const profile=await api('profile_read',{id});
        if (launchIdentity!==originalIdentity || profile.uid!==uid || profile.id!==id ||
            !Number.isInteger(profile.generation) || !Number.isInteger(profile.crc32))
          throw new Error('The selected servo changed before its profile could be verified.');
        resetRequest={id,uid,expected_generation:profile.generation,expected_crc32:profile.crc32,request_id:crypto.randomUUID()};
      }
      const sent=resetRequest;
      const result=await api('calibration_reset',sent);
      if (result?.state!=='verified' || result.profile?.uid!==uid || result.request?.request_id!==sent.request_id)
        throw new Error('The servo did not confirm this reset request.');
      if (launchIdentity!==originalIdentity) return;
      resetRequest=null;
      setResetView({run:lastRunId});
      chain=null;saveChain();
      selectedArchive=awaitingArchive=observedRun=inspected=lastActive=resumable=request=null;
      paintTracker({},launchIdentity,false,true);
      el('guided-result').hidden=true;
      if (redrawScope) redrawScope();
      try { await refresh(); }
      catch (error) { notice('Calibration reset was verified. Could not refresh the display: '+error.message); }
    } catch (error) {
      showError('Calibration reset was not confirmed. Recorded results are kept. '+error.message);
    } finally {
      resetPending=false;
      updateLaunchControls();
    }
  }

  function showInterruption(stopped,active,preview,step,reason) {
    const panel=el('wizard-interruption');
    panel.hidden=!stopped || active || preview;
    if (panel.hidden) return;
    const raw=tracker.raw;
    const outcome=raw.archive?.outcome || raw.state;
    const interrupted=['failed','rejected','stopped'].includes(outcome);
    const result=interrupted?outcome:step.state;
    text('wizard-stop-title',(interrupted?'Calibration stopped at ':'')+step.short+
      (result==='stopped'?'':' · '+(statuses[result]?.[1] || 'Stopped')));
    const model=step.id==='drive' && (raw.metrics?.motor_model || raw.motor_model);
    const bands=(model?.validation_bands || []).filter(b=>b.improves_baseline===false && Number.isFinite(b.relative_rmse));
    const figures=bands.map(b=>'At '+b.pwm.map(level=>(level/10).toFixed(1)).join('–')+'% PWM, prediction error was '+
      b.relative_rmse.toFixed(3)+' × baseline error (must be below 1).');
    if (!figures.length && step.id==='drive') {
      for (const [key,value] of step.facts || []) {
        const range=/^PWM (\d+)[–-](\d+)$/.exec(key);
        if (range && /baseline/.test(value) && parseFloat(value)>=1)
          figures.push('At '+range.slice(1).map(level=>(Number(level)/10).toFixed(1)).join('–')+'% PWM, prediction error was '+value+'.');
      }
    }
    const message=reason || (result==='stopped'?'The run was stopped.':'This recording contains no failure detail.');
    const baseline=step.id==='drive' && /held.out velocity|directional baseline/i.test(message);
    text('wizard-stop-reason',[...(baseline?['The motor model must predict speed better than the reference in every drive band.']:[]),message,...figures].join(' '));
    let recovery='Inspect the recorded checks for this stage before running it again.';
    if (result==='stopped') recovery='Select the stage and use Run test when the fixture is ready.';
    else if (baseline)
      recovery='Inspect the measured and predicted speeds in Motor model. Remove any lever or load before repeating the test. Run PWM range first if the usable drive interval needs a new measurement.';
    else if (/sweep endpoint|failed to settle|phase coverage|phase bins/i.test(message))
      recovery='Open the shaft and drive recordings for this stage. For the free-shaft test, check that the shaft can turn freely in both directions before retrying.';
    else if (/serial|timed out|timeout|reconnect|no response/i.test(message))
      recovery='Check the device connection and confirm the servo ID before retrying.';
    const readback=raw.metrics?.device_readback || raw.device_readback;
    const released=readback?.torque===0?'Torque released at the end of this run. ':'';
    text('wizard-stop-recovery',released+recovery);
    const jump=el('wizard-inspect-stop');
    jump.hidden=tracker.item.steps.find(s=>s.id===inspected)?.id===step.id || inspected===null;
    jump.onclick=()=>{inspected=step.id;repaint();};
  }

  function paintTracker(raw, key, active=false, preview=false) {
    const sourceMethod=raw.method==='servoproject_7a80c914_sts_banks_v1';
    const uid=raw.archive?.uid || raw.uid || launchDevice?.uid;
    const same=tracker?.key===key && tracker.uid===uid;
    if (!same) {
      inspected=archiveFocus && archiveFocus.uid===uid && selectedArchive===key ? archiveFocus.stage : null;
      lastActive=null;
    }
    if (active) selectedArchive=null;
    const archived=Boolean(raw.archive);
    const reviewing=archived && (selectedArchive===key ||
      (key!==latestArchive && (key!==observedRun?.id || uid!==observedRun?.uid)));
    const inSession=!preview && !reviewing && uid && uid===launchDevice?.uid;
    const localStage=sourceMethod?null:raw.local_stage || raw.test_stage || (raw.stage==='output_map' && !raw.start_stage?'output_map':null);
    const recorded=new Map((raw.steps || []).filter(s=>s.id && (!localStage || s.id===localStage)).map(s=>[s.id,sourceMethod?s:evidencedStep(s)]));
    if (sourceMethod && active) {
      const step=recorded.get(raw.current_stage);
      const origin=step?.source_run || step?.plot_artifact?.run_id;
      if (origin && origin!==raw.run_id) {
        const current={...step};
        for (const field of ['trial_report','plot_artifact','parameter_table','plots','warnings','completed_moves']) delete current[field];
        recorded.set(current.id,current);
      }
    }
    const independent=sourceMethod && persistedProfile && persistedProfile.uid===uid ? persistedProfile.manual_results : null;
    if (sourceMethod) {
      for (const [id,report] of Object.entries({...raw.manual_results,...independent})) {
        if (sourceManual.has(id) && report.id===id && report.uid===uid && !(active && raw.current_stage===id))
          recorded.set(id,report);
      }
      const report=raw.manual_result;
      // Preparing or cancelling an empty attempt must not erase an existing measurement.
      if (sourceManual.has(report?.id) && report.uid===uid && (report.trial_report?.rows?.length || report.plot_artifact?.plot_count))
        recorded.set(report.id,report);
    }
    const oldCompare=recorded.get('compare');
    const selectedStage=raw.start_stage || localStage;
    const continuing=selectedStage && selectedStage!=='preflight';
    const freshSequence=Boolean(raw.guided && !localStage && (!raw.start_stage || raw.start_stage==='preflight'));
    const checking=Boolean(active && continuing && raw.current_stage==='preflight');
    const internalStage=raw.internal_check || (localStage && raw.current_stage!==localStage?raw.current_stage:null);
    const localInternal=localStage && internalStage;
    let currentId=localStage || (checking?selectedStage:raw.current_stage);
    if (oldCompare) {
      const owner=comparisonOwner(raw) || 'rotor';
      const parent=recorded.get(owner) || {id:owner,state:oldCompare.state};
      const task=owner==='output_map'?'returns':'compare';
      recorded.set(owner,{...parent,facts:[...(parent.facts || []),...(oldCompare.facts || [])],
        plots:[...(parent.plots || []),...(oldCompare.plots || [])],
        tasks:{...parent.tasks,[task]:parent.tasks?.[task] || [oldCompare.state,oldCompare.detail || '']}});
      if (currentId==='compare') currentId=owner;
    }
    if (inSession && !archived && !sourceMethod) {
      if (!observedRun || observedRun.id!==key || observedRun.uid!==uid)
        observedRun={id:key,uid,rows:new Map()};
      for (const [id,row] of recorded) {
        const prior=observedRun.rows.get(id);
        if (prior && outcomes.has(prior.state) && ['pending','outside','not_run','skipped'].includes(row.state)) continue;
        observedRun.rows.set(id,row);
      }
      for (const [id,row] of observedRun.rows) recorded.set(id,row);
      remember(uid,key,[...recorded.values()],Date.now(),false,raw.history_context);
    } else if (archived) {
      remember(uid,key,[...recorded.values()],Date.parse(raw.archive.completed_at),true,raw.history_context);
    }
    const rootRecord=freshSequence && (!archived || (raw.stage || raw.archive?.stage)==='sequence');
    const chainId=raw.chain_id || (rootRecord ? raw.run_id || raw.archive?.run_id || key : null);
    const currentChainView=!preview && (!reviewing || !selectedArchive);
    if (currentChainView && chainId && (!chain || chain.id!==chainId)) {
      chain={id:chainId,uid,runs:[],rows:{},order:raw.sequence || railStages.map(([id])=>id),
        planned:(raw.steps || []).map(s=>s.id).filter(id=>!manualStages.has(id))};
      if (key!==chainId || localStage==='preflight')
        chain.planned=chain.order.filter(id=>!manualStages.has(id) && (id!=='output_map' || el('guided-full-turn').checked));
    }
    const inChain=Boolean(currentChainView && chain && chainId===chain.id);
    if (inChain && !sourceMethod) {
      // Archives can arrive after the first status snapshot following a restart.
      // Refresh cached stages from the newest measured attempt in this chain.
      for (const rec of archivesByUnit.get(uid) || []) {
        if (rec.chain_id!==chainId && rec.run_id!==chainId) continue;
        if (!chain.runs.includes(rec.run_id)) chain.runs.push(rec.run_id);
        if (rec.run_id===chainId && rec.sequence?.length) chain.order=rec.sequence;
        if (rec.run_id===chainId) chain.planned=rec.stage==='preflight'
          ?chain.order.filter(id=>!manualStages.has(id) && (id!=='output_map' || el('guided-full-turn').checked))
          :(rec.chain_steps || []).map(s=>s.id).filter(id=>!manualStages.has(id));
        for (const step of rec.chain_steps || []) {
          const row=evidencedStep(step),id=row.id;
          if (!manualStages.has(id) && !['pending','not_run','outside','skipped'].includes(row.state))
            mergeChainStep(row,rec.run_id,rec.history_context);
        }
      }
      if (!chain.runs.includes(key)) chain.runs.push(key);
      if (raw.sequence) chain.order=raw.sequence;
      if (freshSequence && key===chain.id) chain.planned=(raw.steps || []).map(s=>s.id).filter(id=>!manualStages.has(id));
      if (continuing && !localStage) recorded.delete('preflight');
      for (const [id,row] of recorded) {
        if (!manualStages.has(id)) {
          recorded.set(id,mergeChainStep(row,key,raw.history_context || liveContext,!archived));
        }
      }
    }
    const source=raw.prerequisite_source || raw.metrics?.prerequisite_source;
    for (const step of inChain && !freshSequence ? raw.prerequisite_steps || raw.metrics?.prerequisite_steps || [] : []) {
      const origin=source?.stage_sources?.[step.id] || source?.run_id;
      const historical=step.verified_history===true && source?.history_sources?.[step.id]===step.source_run;
      if (!manualStages.has(step.id) && sameChainRun(step.source_run) && !recorded.has(step.id) && step.reused===true && (historical || source?.stages?.includes(step.id) && step.source_run===origin)) {
        if (!historical || sameMeasurementDevice(step.history_context,raw.history_context || (!archived?liveContext:{}))) {
          const row=evidencedStep(step);
          recorded.set(step.id,mergeChainStep(row,step.source_run,step.history_context || raw.history_context || liveContext));
        }
      }
    }
    if (inChain && !sourceMethod) {
      for (const [id,row] of Object.entries(chain.rows)) {
        if (recorded.has(id) || manualStages.has(id)) continue;
        // A firmware update cannot erase a measurement already made in this
        // chain. These are recorded outcomes, not permission to reuse inputs;
        // the service independently checks prerequisites before new motion.
        recorded.set(id,row);
      }
      for (const id of manualStages) if (localStage!==id) recorded.delete(id);
      saveChain();
    }
    if (inChain && sourceMethod) {
      // Source stages already have their own criteria. Device readback replaces
      // cached rows; legacy history cannot grant a source-stage completion.
      chain.rows=Object.fromEntries(recorded);saveChain();
    }
    const sequence=raw.sequence || (!archived && sequenceForUnit && sequenceForUnit.uid===uid ? sequenceForUnit.order : null);
    const order=new Map((sequence || []).map((id,i)=>[id,i]));
    const sourceView=sourceMethod || (!raw.method && !raw.archive && Boolean(launchDevice?.source_calibration));
    const viewGroups=sourceView?[...groups.map(([title,ids])=>[title,ids.filter(id=>id!=='fixed_output')]),
      ['Manual checks',['fixed_output','stop_contact','lever_load']]]:groups;
    const ordered=viewGroups.flatMap(([,ids])=>railStages.filter(([id])=>ids.includes(id) && (!sourceView || sourceRail.has(id))).sort((a,b)=>
      (order.get(a[0])??99)-(order.get(b[0])??99) || ids.indexOf(a[0])-ids.indexOf(b[0])));
    const steps=ordered.map(([id,short,label])=>{
      const data=recorded.get(id);
      const row={...catalogue[id],label,state:preview?'pending':'outside',...data,id,short};
      if (row.state==='outside') {
        if (id==='fixed_output') row.detail='Separate fixture test. Clamp the output before running this test on its own.';
        else if (raw.test_stage || raw.archive?.test_stage || raw.stage==='output_map') row.detail='Outside the selected test.';
        else if (id==='output_map') row.detail='Full-turn output mapping was not included in this run.';
        else row.detail='Outside the selected sequence.';
      }
      if (sourceView && id==='output_map' && ['unavailable','not_run','pending','outside'].includes(row.state))
        Object.assign(row,{state:'preparation',criterion:'Studio moves the drum through a full turn under clockwise load, then stops and waits while you rewind the cord for counterclockwise load. Press Ready to start the second set of automatic passes.',
          detail:sourceOutputAvailable()?'Prepare the constant-torque fixture or Skip this optional map.':'Released paired acquisition is required for this output-map workflow.'});
      if (sourceView && sourceManual.has(id)) {
        row.manualMeasurement=true;
        if (id==='fixed_output') row.short='Clamped output';
        if (['unavailable','not_run','pending','outside'].includes(row.state)) Object.assign(row,{state:'preparation',
          detail:canTest(id)?'A separate manual measurement. Prepare the fixture and review its result; no profile map or calibration bit is written.':'This manual diagnostic is unavailable on the selected connection.'});
      }
      if (!active && row.state==='running') Object.assign(row,{state:'partial',detail:'The recording ended during this stage.'});
      if (checking && !localStage && id==='preflight' && !inChain)
        Object.assign(row,{state:'outside',detail:''});
      if (active && (checking || localInternal) && id===selectedStage)
        Object.assign(row,{state:'running',fraction:row.fraction || 0,internalCheck:internalStage || raw.current_stage,
          detail:(internalStage || raw.current_stage)==='verify'?'Verifying saved settings and torque release.':'Checking the servo and saved measurements.'});
      if (!active && localInternal && id===localStage && ['failed','rejected','stopped'].includes(raw.archive?.outcome || raw.state))
        Object.assign(row,{state:raw.archive?.outcome || raw.state,detail:raw.message || raw.summary?.decision || '',fraction:0});
      delete row.historyBadge;delete row.previousResult;
      const context=raw.history_context || liveContext;
      row.recordContext=row.context?.build && context.build && row.context.build!==context.build ?
        'Recorded with different firmware. These are the original test results.' : '';
      if (row.manualMeasurement && row.state==='recorded') row.recordContext=[row.recordContext,
        'Recorded for the fixture described in this report. Edited setup values have not been verified.'].filter(Boolean).join(' ');
      row.chainScoped=true;
      return row;
    });
    const item={...raw,steps};
    el('wizard-tracker').hidden=el('wizard-detail').hidden=false;
    if (!railNodes.length) {
      railNodes=railStages.map(([id,short])=>{
        const li=document.createElement('li'),button=document.createElement('button');
        const icon=document.createElement('span'),label=document.createElement('small'),status=document.createElement('small'),prior=document.createElement('small');
        button.type='button'; icon.className='wizard-dot'; icon.setAttribute('aria-hidden','true');
        label.textContent=short;status.className='wizard-state-label';prior.className='wizard-prior-label';button.append(icon,label,status,prior); li.append(button);
        button.onclick=()=>{ plotErrors.clear(); inspected=id;if (archiveFocus?.uid===tracker?.uid)archiveFocus.stage=id;repaint(); };
        return {id,li,button,icon,label,status,prior};
      });
    }
    const signature=steps.map(s=>s.id).join('/');
    if (signature!==railOrder) {
      railOrder=signature;
      el('wizard-rail').replaceChildren(...viewGroups.map(([title,ids])=>{
        const group=document.createElement('li'),heading=document.createElement('h3'),list=document.createElement('ol');
        group.className='wizard-group';heading.textContent=title;list.setAttribute('aria-label',title+' tests');
        list.append(...steps.filter(s=>ids.includes(s.id)).map(s=>railNodes.find(r=>r.id===s.id).li));
        group.append(heading,list);return group;
      }));
    }
    tracker={raw,item,key,uid,active,preview,chainId:inChain?chain.id:null};
    const failures=steps.filter(s=>['failed','rejected','stopped'].includes(s.state));
    const failed=(localStage && failures.find(s=>s.id===localStage)) || failures.find(s=>s.id===raw.final_phase) || failures.find(s=>s.id===currentId) || failures[0];
    const currentStep=(localStage && steps.find(s=>s.id===localStage)) || (!active && failed) || steps.find(s=>s.id===currentId) || steps.find(s=>s.state==='running') ||
      steps.filter(s=>!['pending','outside','not_run','skipped'].includes(s.state)).at(-1) || steps[0];
    if (active && currentStep.id!==lastActive && inspected===null) {
      const rail=el('wizard-rail'), button=railNodes.find(r=>r.id===currentStep.id)?.button;
      if (rail.scrollWidth>rail.clientWidth && button) {
        const left=button.getBoundingClientRect().left-rail.getBoundingClientRect().left;
        if (left<0 || left+button.offsetWidth>rail.clientWidth) rail.scrollLeft+=left;
      }
    }
    const current=steps.indexOf(currentStep);
    const inspectedIndex=steps.findIndex(s=>s.id===inspected);
    const focused=inspectedIndex<0?current:inspectedIndex;
    const runState=raw.archive?.outcome || raw.state;
    if (active) lastActive=currentStep.id;
    const failureState=['failed','rejected','stopped'].includes(runState);
    const runReason=failureState && (raw.summary?.decision || raw.message);
    const failureMessage=(!active && !preview && (failureState || failed)) ?
      (runReason || failed?.detail || '') : '';
    showInterruption(failureState || Boolean(failed),active,preview,failed || currentStep,failureMessage);
    const fraction = (n)=>Number.isFinite(n)?Math.max(0,Math.min(1,n)):null;
    steps.forEach((s,i)=>{
      const {button,icon,label,status:caption,prior}=railNodes.find(r=>r.id===s.id);
      textNode(label,s.short);
      const latest=archived && !active && sourceManual.has(s.id) ? independent?.[s.id] : null;
      const [mark,status,tone]=visualStatus(latest && latest.uid===uid?{...s,state:latest.state}:s);
      const measured=sourceMethod && s.id===raw.current_stage && Number.isFinite(raw.progress)?raw.progress:s.fraction;
      const progress=active && i===current && s.state==='running' && !s.internalCheck ? fraction(measured) : null;
      const captionText=active && i===current && s.state==='running' && Number.isInteger(s.completed_moves)
        ? status+' · '+s.completed_moves+(s.completed_moves===1?' move':' moves') : progress===null ? status : status+' '+Math.round(progress*100)+'%';
      textNode(icon,mark);
      textNode(caption,captionText);
      textNode(prior,s.historyBadge?.label || '');prior.hidden=!s.historyBadge;
      prior.dataset.tone=s.historyBadge?.tone || '';
      button.dataset.tone=tone; button.title=[s.label,captionText,s.historyBadge?.label].filter(Boolean).join(' · ');
      button.setAttribute('aria-label', 'Step '+(i+1)+' of '+steps.length+' · '+button.title);
      button.setAttribute('aria-pressed',String(focused===i));
      button.setAttribute('aria-current',active && i===current?'step':'false');
    });
    const s=steps[focused];
    const state=visualStatus(s)[1];
    renderStageReport(sourceMethod && s.id==='range' && !s.trial_report?
      {...s,trial_report:sourceRangeReport(item.metrics?.source_range)}:s);
    text('wizard-inspected',s.label+' · '+state);
    const disclosure=el('wizard-stage-details');
    const disclosureKey=uid+':'+key+':'+s.id;
    renderParameters(s,disclosureKey);
    renderTheory(s,item);
    text('wizard-record-context',s.recordContext || '');
    el('wizard-record-context').hidden=!s.recordContext;
    if (disclosure.dataset.stage!==disclosureKey) {
      if (disclosure.dataset.stage) stageDisclosures.set(disclosure.dataset.stage,Boolean(disclosure.open));
      disclosure.open=stageDisclosures.get(disclosureKey) || false;
      disclosure.dataset.stage=disclosureKey;
    }
    const actual=active && focused===current && item.message!==s.label ? item.message : s.detail;
    // The unified stage body includes its recorded decision. The interruption
    // panel still presents the failed stage's full reason outside this disclosure.
    const decision=!preview && outcomes.has(s.state) && s.id!==failed?.id ? actual : '';
    text('wizard-stage-result',decision || '');
    el('wizard-stage-result').hidden=!decision;
    text('wizard-previous','');
    el('wizard-previous').hidden=true;
    const measurements=drawOperations(s,item,active);
    if (sourceMethod && s.id==='drive') {
      measurements.push(['Observer','Included in the source controller; its coefficients come from the motor model.']);
      const ff=item.internal_feedforward ?? (item.saved_profile || item.archive?undefined:launchDevice?.source_profile?.internal_feedforward);
      measurements.push(['Feedforward',ff===true?'Enabled in the saved profile.':ff===false?'Disabled in the saved profile.':'Saved profile state has not been read.']);
      const model=item.metrics?.source_model, cadence=model?.cadence, range=item.metrics?.source_range;
      if (Number.isFinite(model?.generator?.control_period_s))
        measurements.push(['Recorded model/control period',(model.generator.control_period_s*1000).toFixed(3)+' ms']);
      if (Number.isFinite(cadence?.selected_period_s))
        measurements.push(['Selected capture period',(cadence.selected_period_s*1000).toFixed(3)+' ms']);
      if (Number.isFinite(cadence?.mean_device_period_s))
        measurements.push(['Measured mean capture period',(cadence.mean_device_period_s*1000).toFixed(3)+' ms']);
      if (Number.isFinite(range?.minimum_pwm) && Number.isFinite(range?.maximum_pwm))
        measurements.push(['Recorded PWM bounds',range.minimum_pwm+' to '+range.maximum_pwm+' / 1023; measured lower bound, configured tested ceiling.']);
    }
    if (sourceMethod && ['returns','verify'].includes(s.id)) {
      const settings=item.control_qualification || item.metrics?.source_control_qualification?.settings;
      if (Number.isInteger(settings?.maximum_pwm))
        measurements.push(['Requested PWM allowance',(settings.maximum_pwm/10).toFixed(1)+'%']);
      const envelope=item.final_control?.envelope || item.metrics?.source_control_qualification?.measurements?.envelope;
      if (envelope) {
        if (Number.isInteger(envelope.effective_pwm_max))
          measurements.push(['Qualified PWM limit',(envelope.effective_pwm_max/10).toFixed(1)+'%']);
        const speedRange=envelope.measured_speed_range_deg_s,requested=envelope.attained_requested_speeds_deg_s;
        if (Array.isArray(speedRange) && speedRange.length===2 && speedRange.every(Number.isFinite))
          measurements.push(['Accepted measured speeds (magnitude)',speedRange.map(v=>v.toFixed(3)).join('–')+' °/s']);
        if (Array.isArray(requested) && requested.length && requested.every(Number.isFinite))
          measurements.push(['Qualified requested speeds',requested.map(v=>v.toFixed(3)).join(', ')+' °/s; actual measured speeds are reported separately.']);
        if (Number.isFinite(envelope.tested_position_span_deg))
          measurements.push(['Measured position span',envelope.tested_position_span_deg.toFixed(3)+'°']);
        for (const boundary of envelope.boundaries || []) {
          if (boundary.reason && Number.isFinite(boundary.requested_speed_deg_s))
            measurements.push(['Unqualified speed boundary',boundary.requested_speed_deg_s.toFixed(3)+' °/s requested · '+boundary.reason]);
        }
        if (envelope.full_physical_range_verified===false)
          measurements.push(['Range coverage','Only the recorded points and travel are confirmed; the full physical range remains unverified.']);
      }
    }
    if (sourceMethod && s.id==='verify' && item.final_control) {
      const final=item.final_control,gains=final.gains || {};
      if (Number.isFinite(gains.outer_speed)) measurements.push(['Saved outer-loop response',gains.outer_speed+' /s'+(gains.outer_speed===0?' — ongoing output position correction disabled':'')]);
      if (Number.isFinite(gains.inertia)) measurements.push(['Saved inertia margin',String(gains.inertia)]);
      if (Number.isFinite(gains.filter_speed)) measurements.push(['Saved observer filter response',gains.filter_speed+' /s']);
      if (Number.isFinite(final.outer_coefficient)) measurements.push(['Saved outer coefficient',String(final.outer_coefficient)]);
      if (Number.isFinite(final.complementary_a)) measurements.push(['Saved complementary coefficient',String(final.complementary_a)]);
      measurements.push(['Qualified scope',final.qualification_scope || 'Not recorded']);
      measurements.push(['Loaded validation',final.loaded_verification==='not_tested'?'Not part of this qualification. Use Lever + weight for a separate recorded load test.':final.loaded_verification || 'Not recorded']);
      measurements.push(['AS5600 register filter settings','Not exposed by this source interface; no filter-setting test is claimed.']);
    }
    const summarized=s.id==='rotor' && !active && s.tasks?.coverage?.[0]==='rejected' && actual;
    if (summarized) measurements.push(['Recorded decision',actual]);
    if (s.criterion) measurements.push(['Acceptance criterion',s.criterion]);
    if (actual && !decision && !summarized && !['running','outside','not_run'].includes(s.state) && s.id!==failed?.id &&
        !Object.values(s.tasks || {}).some(task=>task[1]===actual)) measurements.push(['Recorded result',actual]);
    el('wizard-now').hidden=!active || s.id!==currentStep.id || !actual;
    text('wizard-now',el('wizard-now').hidden?'':actual);
    const stepAction=active && Boolean(waitingStep && waitingStep.stage===s.id);
    el('wizard-step-action').hidden=!stepAction || releasedGate(waitingStep);
    if (stepAction) {
      text('wizard-step-message',waitingStep.message);
      el('wizard-continue').hidden=item.step_mode!=='manual';
      el('wizard-continue').disabled=!waitingStep.can_continue || submittedStep===waitingStep.token;
    }
    const prepared=(raw.metrics?.stage_preparation?.[s.id] || []).at(-1);
    if (prepared) {
      const failed=prepared.state==='failed' || prepared.first_arm?.state==='failed';
      measurements.push(['Preparation',failed?'Stopped':prepared.state==='verified'?'Ready':'Preparing']);
      if (Number.isFinite(prepared.requested_center) && Number.isFinite(prepared.achieved_reference))
        measurements.push(['Starting angle',(prepared.achieved_reference*360/4096).toFixed(2)+'° · requested '+
          (prepared.requested_center*360/4096).toFixed(2)+'°']);
      if (Number.isFinite(prepared.quiet_ms)) measurements.push(['Both shafts at rest',Math.round(prepared.quiet_ms)+' ms']);
      const reason=prepared.first_arm?.reason || prepared.reason;
      if (failed && reason) measurements.push(['Preparation stopped',reason]);
    }
    const list=el('wizard-facts'), facts=[...(s.facts || []),...measurements], factKey=JSON.stringify(facts);
    el('wizard-measurements').hidden=!facts.length;
    if(list.dataset.facts!==factKey) {
      list.dataset.facts=factKey;
      list.replaceChildren(...facts.flatMap(([k,v])=>{
        const a=document.createElement('dt'),b=document.createElement('dd'); a.textContent=k; b.textContent=v; return [a,b];
      }));
    }
    el('wizard-follow').hidden=inspected===null || !active;
    const runTest=el('wizard-rerun');
    runTest.hidden=!s.id;
    runTest.disabled=submitting || (active && (!stepAction || !waitingStep?.can_repeat || submittedStep===waitingStep?.token));
    tracker.stage=s.id; tracker.current=currentStep.id;
    requestArtifactPlots(s);
    updateLaunchControls();
    renderReleasedGate();
  }
  function artifactReference(step) {
    const ref=step?.plot_artifact;
    return ref && ref.kind==='source_plot_artifact' && ref.schema===1 &&
      /^[0-9a-f]{64}$/.test(ref.id) && ref.uid===tracker?.uid &&
      /^[0-9a-f]{24}$/.test(ref.uid) && /^[0-9a-f]{32}$/.test(ref.run_id) && ref.stage===step.id ? ref : null;
  }
  function artifactScope(ref) {
    return [tracker?.uid,tracker?.key,tracker?.stage,ref?.id,ref?.run_id].join(':');
  }
  function requestArtifactPlots(step) {
    const status=el('wizard-plot-status'), ref=artifactReference(step);
    status.hidden=true;
    if (!ref) return;
    if (plotArtifacts.has(ref.id)) return;
    status.hidden=false;
    status.textContent=plotErrors.get(ref.id) || 'Loading recorded plots…';
    if (plotErrors.has(ref.id) || plotRequests.has(ref.id) || typeof fetch!=='function') return;
    const scope=artifactScope(ref);
    const request=fetch('/calibration-plots/'+ref.id, {headers:{'X-Studio-Key':sessionStorage.getItem('sts-key') || ''}})
      .then(async response=>{
        if (!response.ok) throw new Error('Recorded plots are unavailable. Select this stage again to retry.');
        const payload=await response.json();
        if (payload.schema!==1 || payload.uid!==ref.uid || payload.run_id!==ref.run_id ||
            payload.stage!==ref.stage || !Array.isArray(payload.plots))
          throw new Error('Recorded plots do not match this servo, run and stage.');
        // A late reply must never repaint another servo, run or selected test.
        const selected=tracker?.item.steps.find(item=>item.id===tracker.stage);
        if (artifactScope(artifactReference(selected))!==scope) return;
        plotArtifacts.set(ref.id,payload.plots.map(plot=>({...plot,artifact_id:ref.id})));
        while (plotArtifacts.size>3) plotArtifacts.delete(plotArtifacts.keys().next().value);
      }).catch(error=>{
        plotErrors.set(ref.id,error.message || 'Recorded plots could not be loaded.');
      }).finally(()=>{
        plotRequests.delete(ref.id);
        const selected=tracker?.item.steps.find(item=>item.id===tracker.stage);
        if (artifactScope(artifactReference(selected))===scope) repaint();
      });
    plotRequests.set(ref.id,request);
  }
  function repaint() {
    if (!tracker) return;
    paintTracker(tracker.raw,tracker.key,tracker.active,tracker.preview);
    if (redrawScope) redrawScope();
  }
  function stagePlots(plots, live=false) {
    if (!tracker || tracker.preview) return plots;
    const s=tracker.item.steps.find(step=>step.id===tracker.stage);
    const artifact=artifactReference(s);
    const extra=artifact ? (plotArtifacts.get(artifact.id) || []) : s?.plots || [];
    if (live) return tracker.active && tracker.stage===tracker.current ? [...plots,...extra] : extra;
    const tests={drive:/model speed|held-out speed|holdout motor speed|applied motor drive|measured rotor speed/i,
      output_filter:/AS5600 register/i,rotor:/rotor fit|rotor compensation|periodic rotor correction|rotor phase coverage|directional friction|cogging/i,
      output_map:/independent passes|full-turn encoder|stored output encoder|local returns|loaded output|preload/i,
      fixed_output:/fixed output|clamped|backlash|motor travel referred/i,
      stop_contact:/contact|relative motor\/output/i,
      returns:/return angle|settled output|bidirectional return gap/i};
    const owner=tracker.item.comparisonOwner || comparisonOwner(tracker.item);
    const matches=plots.filter(p=>{
      if (p.wizard_stage && p.wizard_stage!=='compare') return p.wizard_stage===tracker.stage;
      if (p.wizard_stage==='compare' || /^Matched (returns|tracking)/i.test(p.title)) return owner===tracker.stage;
      return tests[tracker.stage]?.test(p.title);
    });
    return [...extra.filter(p=>!matches.some(other=>other.title===p.title)),...matches];
  }

  function identity(session, device) {
    return session.source === 'live' && device?.uid &&
      JSON.stringify([session.port, device.id, device.uid]);
  }

  function text(id, value) {
    textNode(el(id),value);
  }
  function textNode(node,value) {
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
    if (Number.isFinite(metrics.returns?.worst_target_error_deg))
      lines.push('Largest final-window error from target · ' + metrics.returns.worst_target_error_deg.toFixed(3) + '°');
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
        const peak = local.peak_fixed_time_error_counts || local.peak_settled_error_counts;
        let detail = 'Local returns · ' + local.state;
        if (Number.isFinite(peak?.active) && Number.isFinite(peak?.candidate)) {
          const label = local.all_returns_settled === true ? 'peak settled error' : 'peak final-window error';
          detail += ' · ' + label + ' ' + peak.active.toFixed(2) + ' → ' + peak.candidate.toFixed(2) + ' counts';
        }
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

  function render(session, device, cal, active, supported, basic=supported) {
    if (!active) {waitingStep=null;renderReleasedGate();}
    persistedProfile=device?.source_calibration && cal.persisted_profile?.uid===device.uid ? cal.persisted_profile : null;
    if (cal.wizard_plan?.length) catalogue=Object.fromEntries(cal.wizard_plan.map(s=>[s.id,s]));
    const current = identity(session, device);
    const free=Boolean(current && !active && !session.scanning && session.view==='calibration');
    resetAvailable=Boolean(free && session.port && session.selected===device?.id && ((device.caps&18)===18 || device.source_calibration?.neutral_preparation_available) && session.maintenance?.state!=='running');
    if (current!==launchIdentity) resetRequest=null;
    available=free && supported; basicAvailable=free && basic;
    el('guided-open').disabled = !available || submitting || resetPending;
    el('guided-open').hidden = false;
    el('stop-run').hidden = !active;
    const viewUid=device?.uid || session.analysis?.archive?.uid || null;
    if (viewUid!==launchUid) {
      launchUid=viewUid;
      sourceFixtureDraft=null;
      el('guided-outer-speed').value='2';el('guided-inertia-margin').value='2';el('guided-control-auto').checked=true;
      el('guided-maximum-pwm').value='100';
      liveContext={}; sequenceForUnit=null; resetView=null; lastRunId=null;fullTurnPreference=null;
      chain=null;
      try { resetView=JSON.parse(sessionStorage.getItem('sts-calibration-view:'+viewUid)); } catch (_) {}
      if (!resetView) try {
        const saved=JSON.parse(sessionStorage.getItem('sts-calibration-chain:'+viewUid));
        if (saved?.uid===viewUid && typeof saved.id==='string' && saved.rows && Array.isArray(saved.runs) && Array.isArray(saved.order) && Array.isArray(saved.planned)) chain=saved;
      } catch (_) {}
      for (const id of ['guided-gap','guided-limit']) el(id).value='';
      el('guided-fixture').value='bare';
      for (const id of ['guided-keep-filter','guided-full-turn','guided-use-load']) el(id).checked=false;
    }
    if (device?.uid && (!cal.uid || cal.uid===device.uid)) {
      if (cal.sequence && cal.steps?.some(s=>s.id==='preflight' && ['completed','verified','warning'].includes(s.state)))
        sequenceForUnit={uid:device.uid,order:cal.sequence};
      if (cal.history_context) liveContext=cal.history_context;
    }
    if (Object.hasOwn(session,'report_selection') && !resetPending) {
      const saved=session.report_selection;
      resetView=saved?.state==='reset' && saved.uid===viewUid ? {run:saved.run_id} : null;
    }
    launchDevice=device;
    launchIdentity=current;
    if (fullTurnPreference===null) el('guided-full-turn').checked=Boolean(device?.output_correction && device?.as5600_diagnostics);
    if (cal.run_id && cal.uid===device?.uid) lastRunId=cal.run_id;
    if (resetView && (active || (lastRunId && lastRunId!==resetView.run))) setResetView(null);
    const restoring=!active && session.analysis?.archive && (!persistedProfile || selectedArchive===session.analysis.archive.run_id) &&
      (!device || session.analysis.archive.uid===device.uid) &&
      (session.analysis.state==='running' || session.analysis.restoring && session.analysis.state==='failed') && !resetView;
    const loadingDevice=session.source==='live' && session.port && !device;
    el('wizard-report-status').hidden=!restoring && !loadingDevice;
    el('wizard-rail').hidden=Boolean(restoring || loadingDevice);
    if (restoring || loadingDevice) {
      text('wizard-report-status',loadingDevice?'Reading saved calibration from the servo...':session.analysis.error || 'Restoring selected report...');
      for (const id of ['wizard-detail','wizard-interruption','guided-result','guided-live','wizard-start-note','guided-sequence-options']) el(id).hidden=true;
      el('guided-open').disabled=el('wizard-rerun').disabled=true;
      el('wizard-reset').disabled=!resetAvailable || resetPending;
      available=basicAvailable=false;
      return;
    }
    const guided = Boolean(active && cal.guided);
    const step=cal.waiting_step;
    waitingStep=active && step?.token && step.run_id===cal.run_id && step.uid===device?.uid
      ? {...step,id:device.id} : null;
    if (releasedGate(waitingStep)) {
      if (step.id!==device.id) waitingStep=null;
      else if (el('source-stage-gate').dataset.token!==step.token) inspected=null;
    }
    const pending=cal.waiting_operator;
    waitingOperator=guided && pending?.token && pending.run_id===cal.run_id && device?.uid===pending.uid ?
      {...pending,id:device.id}:null;
    el('wizard-operator').hidden=!waitingOperator;
    if (waitingOperator) {
      text('wizard-operator-instruction',waitingOperator.message);
      el('wizard-confirm').disabled=confirmingToken===waitingOperator.token;
    }
    el('guided-live').hidden = !guided;
    const archive=session.analysis?.archive;
    if (active && cal.run_id) awaitingArchive=cal.run_id;
    const archiveReady=session.analysis?.state!=='running' && !session.analysis?.deferred;
    if (!active && archiveReady && archive?.run_id===awaitingArchive) awaitingArchive=null;
    const showArchive=!active && archiveReady && archive && (!device?.uid || archive.uid===device.uid) &&
      (!awaitingArchive || cal.run_id!==awaitingArchive || cal.run_id===archive.run_id);
    if (!active && persistedProfile && (!showArchive || selectedArchive!==archive.run_id)) {
      const manual=(cal.uid===device.uid && cal.manual_result) || (showArchive && session.analysis.manual_result);
      paintTracker({...persistedProfile,manual_result:manual,...(cal.uid===device.uid?{final_control:cal.final_control}: {})},'profile:'+persistedProfile.profile_generation+':'+persistedProfile.profile_body_crc32);
    } else if (resetView && !active) {
      paintTracker({},current || 'offline',false,true);
    } else if (active || (cal.run_id && (!device?.uid || cal.uid===device.uid) && !showArchive)) {
      const progress=cal.guided && (cal.steps?.length || cal.manual_result) ? cal : individual(cal);
      paintTracker(progress,cal.run_id || current,active);
    } else if (showArchive) {
      const data=session.analysis, match=cal.run_id===archive.run_id;
      const progress=data.guided && data.steps?.length ? data : individual(match?{...cal,...data}:data);
      paintTracker(progress,archive.run_id);
    } else {
      paintTracker({},current || 'offline',false,true);
    }
    if (request?.uncertain && !active && !submitting)
      showError('No new run is visible. You can retry the same start request.');
    el('guided-time').hidden=!guided || ![cal.elapsed_s,cal.remaining_s,cal.max_minutes].some(Number.isFinite);
    if (guided) {
      const steps = cal.steps || [];
      const internal=cal.internal_check || ((cal.test_stage && cal.current_stage!==cal.test_stage && ['preflight','verify'].includes(cal.current_stage) ||
        cal.start_stage && cal.start_stage!=='preflight' && cal.current_stage==='preflight')?cal.current_stage:null);
      const selected=cal.local_stage || cal.start_stage || cal.test_stage;
      text('guided-phase', internal ?
        (internal==='verify'?'Verifying ':'Preparing ')+(tracker.item.steps.find(s=>s.id===selected)?.short || selected) : cal.phase === 'output_map' ? cal.message || 'Measuring output encoder correction' :
        steps.find(s => s.state === 'running')?.label || 'Calibration in progress');
      const timing = [];
      if (Number.isFinite(cal.elapsed_s)) timing.push(duration(cal.elapsed_s) + ' elapsed');
      if (Number.isFinite(cal.remaining_s)) timing.push('~' + duration(cal.remaining_s) + ' left');
      if (cal.max_minutes) timing.push(cal.max_minutes + ' min limit');
      text('guided-time', timing.join(' · '));
      drawEncoders('guided-live-encoders', !cal.steps?.length || tracker.stage==='encoders'?cal.encoder_health:null,
        !cal.steps?.length || tracker.stage==='output_filter'?cal.as5600:null);
      drawModels('guided-live-models', !tracker ? cal.metrics||cal :
        tracker.stage==='output_map'?{output_correction:(cal.metrics||cal).output_correction}:{});
    }
  }

  function renderResult(analysis, cal, uid) {
    const record = analysis.archive;
    if (resetView) { el('guided-result').hidden=true; return; }
    if (record && uid && record.uid && record.uid!==uid) {
      launchContext=null;
      el('guided-open').disabled=el('wizard-rerun').disabled=true;
      el('guided-result').hidden=true;
      return;
    }
    if (record && (analysis.deferred || analysis.state==='running' || analysis.restoring && analysis.state==='failed')) {
      el('guided-result').hidden=true;
      return;
    }
    resumable = record?.uid && analysis.resume_drive_run === record.run_id
      ? {uid:record.uid, run:record.run_id} : null;
    updateLaunchControls();
    const recent = cal.guided && (!uid || uid === cal.uid) && record?.run_id === cal.run_id;
    const individualArchive=record && !analysis.guided && (!uid || record.uid===uid);
    const result = analysis.guided ? analysis : recent ? cal : individualArchive ?
      individual(cal.run_id===record.run_id ? {...cal,...analysis} : analysis) : null;
    const panel = el('guided-result');
    panel.hidden = !result;
    if (!result) return;
    if (result.steps?.length && (!persistedProfile || selectedArchive===record?.run_id) &&
        (!awaitingArchive || cal.run_id!==awaitingArchive || cal.run_id===record?.run_id))
      paintTracker(result,record?.run_id || cal.run_id);
    const outcome = record?.outcome || cal.state;
    const steps = result.steps || [];
    const rejected = steps.some(step => step.state === 'rejected');
    const headings = {stopped:'Calibration stopped', failed:'Calibration interrupted', rejected:'Calibration rejected',snapshot:'Saved progress',recorded:'Manual measurement recorded'};
    const sourceResult=result.method==='servoproject_7a80c914_sts_banks_v1';
    const freeComplete=sourceResult && sourceSequence.every(id=>steps.some(s=>s.id===id && completedStates.has(s.state)));
    text('guided-outcome', headings[outcome] || (rejected ? 'Finished with a rejected result' :
      sourceResult?freeComplete?(steps.some(s=>s.id==='output_map' && completedStates.has(s.state))?'Source calibration sequence complete':'Free-shaft calibration complete'):'Source test complete':'Calibration complete'));
    const message = analysis.summary?.decision || result.message || '';
    const decision = result.guided && outcome === 'completed' && message ? '' :
      result.profile_decision || result.metrics?.profile_decision || '';
    text('guided-decision', [message, decision && !message.includes(decision) ? decision : '',freeComplete?sourceScopeNote(result):'']
      .filter(Boolean).join(' · '));
    const scoped=result.steps?.some(s=>s.id) ? tracker?.stage : null;
    el('guided-outcome').hidden=el('guided-decision').hidden=Boolean(scoped && scoped!=='verify');
    drawModels('guided-result-models', scoped ? (scoped==='output_map'?{output_correction:(result.metrics||result).output_correction}:{}) : result.metrics || result);
    const readback = result.device_readback || result.metrics?.device_readback || result.individual_metrics?.device_readback;
    const facts = [];
    if (readback) {
      if (readback.purpose==='after_interruption') facts.push('Read after interruption');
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

  function updateLaunchControls() {
    const stage=tracker?.stage, device=launchDevice;
    const sourceOutput=Boolean(device?.source_calibration && stage==='output_map');
    const sourceManualStage=Boolean(device?.source_calibration && sourceManual.has(stage));
    const outputMap=Boolean(sourceOutputAvailable() || device?.as5600_diagnostics && device?.output_correction);
    const eligible=Boolean(stage && launchIdentity && !tracker.active && canTest(stage) &&
      (!tracker.item.archive?.uid || tracker.item.archive.uid===device.uid) &&
      (stage!=='output_map' || outputMap));
    const resume=eligible && resumable?.uid===device.uid && sameChainRun(resumable.run) &&
      ['drive','controller'].includes(stage) ? resumable.run : null;
    const context=eligible ? JSON.stringify([launchIdentity,tracker.key,stage,resume]) : null;
    if (context!==launchContext) {
      launchContext=context;
      request=null;
      showError('');
      for (const id of ['guided-test-limit','guided-test-gap','guided-load-mass','guided-load-radius']) el(id).value='';
      el('guided-arc').value='2.8125';
      el('guided-resume-drive').checked=false;
      el('guided-source-supported').checked=el('guided-source-clamped').checked=false;
    }
    el('guided-options').hidden=!eligible;
    const s=tracker?.item.steps.find(step=>step.id===stage);
    const mounted=stage==='returns' && (eligible ? el('guided-fixture').value : tracker.item.fixture)==='mounted';
    const loadStage=['output_map','backlash'].includes(stage);
    const loaded=sourceOutput || sourceManualStage && stage==='lever_load' || loadStage && (eligible ? device.loaded_output_sweep && el('guided-use-load').checked
      : tracker.item.loaded_output || tracker.item.loaded_backlash || tracker.item.fixture==='constant_torque');
    let unavailable='';
    if (s && launchIdentity && !tracker.active && (!tracker.item.archive?.uid || tracker.item.archive.uid===device.uid)) {
      if (device.source_calibration) {
        if (!canTest(stage)) unavailable=s.detail || 'This source stage is unavailable without its required fixture or readouts.';
      } else if (device.board!==1 || device.motor!==1 || device.output!==2 || device.timed!==2 || device.clock!==6000000)
        unavailable='This wizard requires board 1, MT6701 and AS5600 encoders, and 6 MHz timed feedback.';
      else if ((device.caps & 18)!==18) unavailable='This wizard requires guarded motion and writable profiles.';
      else if (!(device.caps & 32) && !basicTests.includes(stage)) unavailable='This test requires temporary profile trials in the servo firmware.';
      else if (stage==='output_map' && !outputMap) unavailable='An individual output map requires output correction and AS5600 diagnostics in the servo firmware.';
      else if (stage==='output_filter' && !device.as5600_diagnostics) unavailable='AS5600 hysteresis diagnostics are unavailable on this servo.';
      else if (stage==='backlash' && !device.loaded_output_sweep) unavailable='This servo firmware does not support the calibrated-load Backlash test.';
      else if (stage==='backlash' && !loaded) unavailable='Backlash requires a constant-torque pulley and calibrated opposing-load recordings at two masses. Open Setup to configure the load.';
      else if (precisionTests.includes(stage) && !device[stage]) unavailable='This servo firmware does not advertise this correction. Other supported stages remain available.';
    }
    if (!unavailable && loaded && !sourceOutput && !sourceManualStage && !tracker.active &&
        !['guided-load-mass','guided-load-radius'].every(id=>Number.isFinite(Number(el(id).value)) && Number(el(id).value)>0))
      unavailable='Enter the hanging mass in grams and the pulley radius in millimetres in Setup.';
    if (s) describeStage(s,eligible,mounted,loaded,unavailable,resume);
    el('wizard-manual-method').hidden=!sourceManualStage;
    const sameUnit=launchIdentity && (!tracker?.item.archive?.uid || tracker.item.archive.uid===device.uid);
    const incompatibleFixture=el('guided-fixture').value==='mounted' || el('guided-use-load').checked;
    const currentChain=Boolean(chain && tracker?.chainId===chain.id && !resetView);
    const sequenceStage=continuationTarget();
    const nextLabel=tracker?.item.steps.find(step=>step.id===sequenceStage)?.short || sequenceStage;
    const blocked=sourceManualStage?null:!manualStages.has(stage) ? (currentChain?precedingFailure(stage):stage!=='preflight'?'preflight':null) : null;
    const afterOutput=['returns','verify'].includes(sequenceStage);
    el('guided-open').disabled=!available || !sameUnit || submitting || resetPending || Boolean(tracker?.active) || incompatibleFixture || !sequenceStage;
    text('guided-open',currentChain?'Continue calibration':'Start calibration');
    text('wizard-start-note',!sequenceStage?(device?.source_calibration?
      (tracker.raw.steps?.some(s=>s.id==='output_map' && completedStates.has(s.state))?'Source calibration sequence complete. ':'Free-shaft calibration complete. ')+sourceScopeNote(tracker.raw)+' Select an earlier test to repeat it, or Reset to start again.':
      'All automatic tests in this calibration are complete. Select an earlier test to repeat it, or Reset to start again.'):
      incompatibleFixture?'Continuing calibration requires a free shaft. Remove the fixture, then clear the pulley setting or select Free shaft in Returns.':
      !currentChain?'Start calibration begins at Preflight on a free shaft. Remove the lever or load and keep the full travel clear.':
      'Continue calibration from '+nextLabel+' through Readback. Completed tests in this calibration are kept. Keep the shaft free.');
    el('guided-open').title=!currentChain?'Run the calibration sequence from Preflight':sequenceStage?'Continue from '+nextLabel+' through Readback':device?.source_calibration?'Free-shaft calibration is complete':'Automatic calibration is complete';
    el('wizard-reset').disabled=!resetAvailable || submitting || resetPending || Boolean(tracker?.active);
    el('wizard-start-note').hidden=Boolean(tracker?.active) || !available;
    el('guided-sequence-options').hidden=!available || !sameUnit || Boolean(tracker?.active);
    el('guided-source-control').hidden=!device?.source_calibration;
    el('guided-filter-label').hidden=!device?.as5600_diagnostics;
    el('guided-full-turn-label').hidden=Boolean(device?.source_calibration) || !outputMap || afterOutput;
    el('wizard-setup').hidden=sourceOutput || sourceManualStage || !(loadStage && device?.loaded_output_sweep) || Boolean(tracker?.active);
    el('guided-options').hidden=!eligible || sourceManualStage;
    el('guided-source-fixture').hidden=true;
    el('guided-source-fixture-label').hidden=!sourceOutput;
    el('guided-source-amplitude-label').hidden=!(sourceManualStage && stage==='lever_load');
    el('guided-source-clamped-label').hidden=!(sourceManualStage && stage==='fixed_output');
    const fixturePicture=sourceManualStage?stage==='stop_contact'?'stops':stage==='lever_load'?'lever':'clamped':'drum';
    el('guided-source-fixture-picture').src='/assets/fixture-'+fixturePicture+'.svg';
    el('guided-source-fixture-picture').alt=fixturePicture==='drum'?'Full-turn constant-radius drum fixture':fixturePicture==='lever'?'Lever with measured shaft-to-load distance':'Output lever clamped in both directions';
    text('guided-source-fixture-note',sourceOutput?'A rigid lever is not a full-turn constant-torque fixture. Use Lever + weight for a limited-arc diagnostic.':
      stage==='lever_load'?'This records loaded behavior at the saved gains. It does not create an output map or retune the controller.':'No hanging mass is required. The result records motor travel against the secured output; it does not create a calibration map.');
    if (tracker?.active) {
      text('wizard-run-reason','');
      el('wizard-run-reason').hidden=true;
      el('wizard-rerun').title='Wait for the current test to finish, or use Stop calibration.';
      return;
    }
    const single=el('wizard-rerun');
    single.hidden=!stage;
    single.disabled=!eligible || Boolean(unavailable) || submitting || resetPending || Boolean(blocked);
    const reason=unavailable || (blocked?'Complete '+(tracker.item.steps.find(step=>step.id===blocked)?.short || blocked)+' first.':
      !eligible?'Connect and select a supported servo to run this test.':'');
    text('wizard-run-reason',reason);
    el('wizard-run-reason').hidden=!reason;
    single.title=reason || 'Run only '+(s?.short || stage);
    if (!eligible) return;
    const returns=stage==='returns';
    el('guided-load-label').hidden=Boolean(device.source_calibration) || !loadStage || !device.loaded_output_sweep;
    el('guided-load-fields').hidden=sourceOutput || !loaded;
    text('guided-load-legend',sourceManualStage?'Lever load metadata':sourceOutput?'Constant-torque fixture':'Constant tangential load');
    el('guided-load-note').hidden=Boolean(device.source_calibration) || !loadStage;
    text('guided-load-radius-caption',sourceManualStage?'Lever distance (mm)':sourceOutput?'Drum radius / effective moment arm (mm)':'Pulley radius (mm)');
    el('guided-fixture-label').hidden=el('guided-arc-label').hidden=!returns || Boolean(device.source_calibration);
    el('guided-resume-label').hidden=!resume || !available;
    el('guided-test-gap-label').hidden=!returns || Boolean(device.source_calibration);
    textNode(single,'Run');
  }

  async function launch(single) {
    const device=state?.devices.find(d=>d.id===state.selected);
    const selected=tracker?.stage;
    const stage=single?(selected==='compare'?'rotor':selected):continuationTarget();
    const button=el(single?'wizard-rerun':'guided-open');
    if ((single && !launchContext) || submitting || resetPending || tracker.active || button.disabled || button.hidden ||
        !canTest(stage) || identity(state,device)!==launchIdentity || (tracker.item.archive?.uid && tracker.item.archive.uid!==device.uid)) return;
    const args={id:device.id,uid:device.uid,guided:true,ready:true};
    if (chain && tracker.chainId===chain.id && !resetView) args.chain_id=chain.id;
    const source=Boolean(device.source_calibration),sourceOutput=source && single && stage==='output_map';
    const manual=source && single && sourceManual.has(stage);
    const loaded=sourceOutput || manual && stage==='lever_load' || single && ['output_map','backlash'].includes(stage) && device.loaded_output_sweep && el('guided-use-load').checked;
    const onlyMap=single && stage==='output_map';
    if (onlyMap && !source) args.output_only=args.full_turn_output=true;
    else if (single) args.test_stage=stage;
    else if (stage!=='preflight') args.start_stage=stage;
    if (!single && !el('guided-full-turn-label').hidden && el('guided-full-turn').checked)
      args.full_turn_output=true;
    const invalid=message=>{ CalibrationSettings.open({trigger:button,error:message,
      onConfirm:()=>launch(single),confirmLabel:single?'Continue to test':button.textContent,
      testTitle:manual?manualSetupTitles[stage]:''}); showError(message); };
    if (!source && !single && stage==='output_map' && !args.full_turn_output)
      return invalid('Confirm full-turn clearance to continue from Output map.');
    if (!manual && loaded && !sourceOutput) {
      const mass=Number(el('guided-load-mass').value), radius=Number(el('guided-load-radius').value);
      if (!Number.isFinite(mass) || !Number.isFinite(radius) || mass<=0 || radius<=0)
        return invalid('Enter the hanging mass in grams and the pulley radius in millimetres.');
      Object.assign(args,{[stage==='backlash'?'loaded_backlash':'loaded_output']:true,load_mass_g:mass,pulley_radius_mm:radius,release_supported:true});
    }
    if (source && !manual && (!single || stage==='returns')) {
      const inertia=Number(el('guided-inertia-margin').value),outer=Number(el('guided-outer-speed').value);
      if (!Number.isFinite(inertia) || inertia<1 || inertia>1+255/128 || !Number.isInteger(outer) || outer<1 || outer>50)
        return invalid('Choose an inertia margin from 1 to 2.9921875 and an integer outer response from 1 to 50 per second.');
      const pwm=Number(el('guided-maximum-pwm').value),maximum=Math.round(pwm*10);
      if (!el('guided-maximum-pwm').value.trim() || !Number.isFinite(pwm) || pwm<.1 || pwm>100 || Math.abs(maximum-pwm*10)>1e-9)
        return invalid('Choose Maximum PWM from 0.1 to 100 percent in steps of 0.1 percent.');
      args.control_qualification={inertia_margin:inertia,outer_speed:outer,automatic:el('guided-control-auto').checked,
        speed_mode:'measured',position_span_deg:30,max_position_span_deg:120,maximum_pwm:maximum};
    }
    if (source && !single && stage==='preflight') sourceFixtureDraft=null;
    if (single && stage==='returns' && !device.source_calibration) {
      const degrees=Number(el('guided-arc').value), counts=Math.round(degrees*4096/360);
      if (!Number.isFinite(degrees) || counts<12 || counts>100 || !el('guided-arc').reportValidity())
        return invalid('Choose a travel guard between 1.055° and 8.789°.');
      args.radius_counts=counts;
      if (el('guided-fixture').value==='mounted') Object.assign(args,{fixture:'mounted',supported_load:true});
    }
    if (single && !el('guided-resume-label').hidden && el('guided-resume-drive').checked) {
      args.resume_drive_run=resumable.run;
      args.keep_sensor_settings=true;
    } else if (!single && !el('guided-filter-label').hidden && el('guided-keep-filter').checked) {
      args.keep_sensor_settings=true;
    }
    if (!manual && !loaded && args.fixture!=='mounted' && !args.resume_drive_run &&
        !['fixed_output','backlash','verify'].includes(stage) && !(single && stage==='preflight'))
      args.center_bare_shaft=true;
    const gap=el(single?'guided-test-gap':'guided-gap');
    if ((!single || stage==='returns') && gap.value!=='') {
      const value=Number(gap.value);
      if (!(value>0 && value<=180) || !gap.reportValidity()) return invalid('Choose a return gap above 0° and at most 180°.');
      args.return_gap_target_deg=value;
    }
    const limit=el(single?'guided-test-limit':'guided-limit');
    if (limit.value!=='') {
      const value=Number(limit.value);
      if (!Number.isInteger(value) || value<1 || value>60 || !limit.reportValidity()) return invalid('Enter a time limit of 1 to 60 minutes.');
      args.max_minutes=value;
    }
    const signature=JSON.stringify(args);
    if (request?.signature!==signature) request={signature,id:crypto.randomUUID()};
    args.request_id=request.id;
    const context=launchContext;
    submitting=true;
    el('wizard-reset').disabled=el('wizard-rerun').disabled=el('guided-open').disabled=true;
    showError('');
    try {
      await api('calibrate',args);
      CalibrationSettings.close();
      inspected=null;
      notice('');
      await refresh();
      request=null;
    } catch (error) {
      if (error.command==='calibrate') {
        // The server may have started this request before the reply was lost.
        // Keep its request ID for a safe retry if status still shows the previous run.
        if (context===launchContext && request) {
          request.uncertain=true;
          showError('Start response lost. Waiting for calibration status.');
        }
        await refresh();
      } else if (context===launchContext) showError(error.message);
      else notice(error.message);
    } finally {
      submitting=false;
      updateLaunchControls();
    }
  }

  function renderHoldingSetup() {
    const bare=el('source-gate-holding-fixture').value==='bare',mode=el('source-gate-holding-mode');
    for (const option of mode.options) option.hidden=bare?['standard','compare'].includes(option.value):['baseline','velocity','inertia'].includes(option.value);
    if (bare && !['baseline','velocity','inertia'].includes(mode.value)) mode.value='baseline';
    if (!bare && !['standard','compare'].includes(mode.value)) mode.value='standard';
    const compare=mode.value==='compare';
    el('source-gate-lever-mass-label').hidden=el('source-gate-lever-distance-label').hidden=bare;
    el('source-gate-return-label').hidden=!compare;
    el('source-gate-picture').hidden=bare;
    text('source-stage-gate-title',bare?'Prepare free-shaft holding':'Prepare lever + weight');
    text('source-gate-manual-supported-text',bare?'The lever and load are removed, the shaft is free, and hands are clear.':
      compare?'The return arc is clear. The load can descend safely when torque is released for each profile change.':'The fixture and load are supported while torque is off.');
    text('source-gate-holding-note',compare?'Same angles: saved gains → velocity response +20% → inertia margin +0.5 → saved gains. Four 8 s holds per condition. Original profile restored at the end.':
      bare?'Four 30 s holds after approaches from both sides. Candidate gains are temporary; the original profile is restored.':'Small movements and holding with the saved gains. No profile changes.');
    if (bare) text('source-gate-picture-note','No mass or lever distance is used for a bare shaft.');
  }

  function init() {
    paintTracker({},'offline',false,true);
    el('wizard-rail').hidden=el('wizard-detail').hidden=true;
    el('wizard-report-status').hidden=false;
    text('wizard-report-status','Loading calibration state...');
    async function advance(action) {
      const step=waitingStep;
      if (!step || !releasedGate(step) && tracker?.stage!==step.stage || !step['can_'+action] || submittedStep===step.token) return;
      const fields={};
      if (releasedGate(step) && sourceManual.has(step.stage) && step.phase==='prepare' && action==='continue') {
        fields.fixture=step.stage==='stop_contact'?'two_stops':step.stage==='lever_load'?'lever':'clamped_output';
        fields.release_supported=el('source-gate-manual-supported').checked;
        let error=!fields.release_supported?'Confirm that the fixture and load are supported while torque is off.':'';
        if (step.stage==='stop_contact') {
          fields.stops_ready=el('source-gate-stops-ready').checked;
          for (const [key,id,low,high] of [
            ['retreat_deg','retreat',1,10],
            ['contact_hold_s','hold',.5,2],['phase_timeout_s','timeout',5,180],['stop_repeats','repeats',2,5]]) {
            fields[key]=Number(el('source-gate-stops-'+id).value);
            if (!Number.isFinite(fields[key]) || fields[key]<low || fields[key]>high)
              error=`${key}: enter a value from ${low} to ${high}.`;
          }
          for (const [key,id,low,high] of [
            ['speed_levels_deg_s','speed',.5,12],['acceleration_levels_deg_s2','acceleration',2,120],['pwm_limits_percent','pwm',1,8]]) {
            const values=el('source-gate-stops-'+id).value.trim().split(/[,;\s]+/).map(Number);
            fields[key]=values;
            if (values.length<2 || values.length>5 || values.some((v,i)=>!Number.isFinite(v) || v<low || v>high || i>0 && v<=values[i-1]))
              error=`${key}: enter 2–5 increasing values from ${low} to ${high}, separated by commas.`;
          }
          if (!Number.isInteger(fields.stop_repeats)) error='Choose a whole number of repeats.';
          if (!fields.stops_ready) error='Confirm the stops are secured and the rod can move between them.';
        } else if (step.stage==='fixed_output') {
          fields.clamped=el('source-gate-clamped').checked;
          fields.output_guard_counts=Number(el('source-gate-output-guard').value);
          if (!fields.clamped) error='Confirm that the output is securely clamped in both directions.';
          else if (![2,3].includes(fields.output_guard_counts)) error='Choose an output movement limit of 2 or 3 counts.';
        } else {
          const bare=el('source-gate-holding-fixture').value==='bare',mode=el('source-gate-holding-mode').value || 'standard';
          fields.fixture=bare?'bare':'lever';
          fields.load_mass_g=bare?0:Number(el('source-gate-lever-mass').value);
          fields.lever_distance_mm=bare?0:Number(el('source-gate-lever-distance').value);
          fields.amplitude_deg=Number(el('source-gate-lever-amplitude').value);
          if (bare) Object.assign(fields,{gain_study:true,gain_confirmation:true,gain_confirmation_condition:mode,unloaded_confirmed:fields.release_supported});
          else if (mode==='compare') {
            fields.gain_study=true;fields.recenter_max_deg=Number(el('source-gate-return-arc').value);
            if (!Number.isFinite(fields.recenter_max_deg) || fields.recenter_max_deg<2 || fields.recenter_max_deg>180) error='Enter the clear return arc from 2 to 180 degrees.';
          }
          if (!bare && ![fields.load_mass_g,fields.lever_distance_mm].every(v=>Number.isFinite(v) && v>0))
            error='Enter positive load mass and shaft-to-load distance.';
          else if (!Number.isFinite(fields.amplitude_deg) || fields.amplitude_deg<=0 || fields.amplitude_deg>10)
            error='Choose travel above zero and at most 10 degrees each side.';
        }
        if (error) {text('source-gate-error',error);el('source-gate-error').hidden=false;el('source-gate-error').focus();return;}
      }
      if (releasedGate(step) && step.stage==='output_map' && step.phase==='prepare' && action==='continue') {
        renderFixtureCalculation();
        fields.fixture='drum';
        fields.load_mass_g=Number(el('source-gate-mass').value);fields.pulley_radius_mm=Number(el('source-gate-diameter').value)/2;
        fields.drum_ready=el('source-gate-supported').checked;
        const error=!Number.isFinite(fields.load_mass_g) || fields.load_mass_g<=0?'Enter the total hanging mass in grams.':
          !Number.isFinite(fields.pulley_radius_mm) || fields.pulley_radius_mm<=0?'Enter the drum winding diameter in millimetres.':
          !fields.drum_ready?'Confirm the checkbox: bottle at the top, clockwise winding, and clear travel.':'';
        if (error) {
          text('source-gate-error',error);el('source-gate-error').hidden=false;el('source-gate-error').focus();return;
        }
      }
      text('source-gate-error','');el('source-gate-error').hidden=true;
      submittedStep=step.token;
      el('wizard-continue').disabled=el('wizard-rerun').disabled=true;
      renderReleasedGate();
      try {
        await api('calibrate_step',{id:step.id,uid:step.uid,stage:step.stage,run_id:step.run_id,token:step.token,action,...fields});
        await refresh();
      } catch (error) {
        submittedStep=null;
        if (releasedGate(step)) {
          text('source-gate-error',error.message);el('source-gate-error').hidden=false;el('source-gate-error').focus();
        } else notice(error.message);
        try { await refresh(); } catch (_) {}
        repaint();
      }
    }
    el('wizard-continue').onclick=()=>advance('continue');
    el('source-gate-ready').onclick=()=>{if (!el('source-gate-ready').disabled) advance('continue');};
    el('source-gate-fixture').onchange=renderReleasedGate;
    el('source-gate-mass').oninput=renderFixtureCalculation;
    el('source-gate-diameter').oninput=renderFixtureCalculation;
    for (const id of ['source-gate-holding-fixture','source-gate-holding-mode']) el(id).onchange=()=>{
      el('source-gate-manual-supported').checked=false;renderHoldingSetup();
    };
    el('source-gate-skip').onclick=()=>{if (!el('source-gate-skip').disabled) advance('skip');};
    el('source-gate-cancel').onclick=()=>{if (!el('source-gate-cancel').disabled) advance('cancel');};
    el('source-stage-gate').oncancel=event=>event.preventDefault();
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
    el('wizard-rerun').onclick=()=>tracker?.active ? advance('repeat') : launch(true);
    el('wizard-setup').onclick=()=>{
      if (tracker?.active) return;
      CalibrationSettings.open({trigger:el('wizard-setup'),focusId:launchDevice?.source_calibration?
        tracker.stage==='output_map'?'guided-source-fixture-type':tracker.stage==='lever_load'?'guided-load-mass':'guided-source-clamped':'guided-use-load',
        onConfirm:()=>launch(true),testTitle:launchDevice?.source_calibration?manualSetupTitles[tracker.stage]:''});
      el('wizard-stage-details').open=true;
      el('guided-options').scrollIntoView?.({block:'nearest'});
    };
    el('guided-open').onclick=()=>launch(false);
    el('wizard-reset').onclick=resetWizard;
    for (const id of ['guided-fixture','guided-use-load','guided-resume-drive','guided-full-turn','guided-source-fixture-type'])
      el(id).onchange=()=>{ if (id==='guided-full-turn') fullTurnPreference=el(id).checked; showError(''); updateLaunchControls(); };
    for (const id of ['guided-load-mass','guided-load-radius']) el(id).oninput=updateLaunchControls;
  }

  document.addEventListener('DOMContentLoaded', init);
  return {render, renderResult, registerPlot,stagePlots,loadHistory,
    isReset:()=>Boolean(resetView),
    inspectArchive:run=>{if (resetView) setResetView(null); archiveFocus=run?{uid:tracker?.uid,stage:tracker?.stage}:null;inspected=tracker?.stage || null;selectedArchive=run;},
    inspectedStage:()=>tracker && !tracker.preview ? tracker.stage : null,
    inspectedRun:()=>{
      const row=tracker?.item.steps.find(s=>s.id===tracker.stage);
      return row?.source_run || row?.plot_artifact?.run_id || (tracker?.raw.manual_result?.id===tracker?.stage ? tracker.raw.archive?.run_id || tracker.raw.run_id : null);
    },
    activeStage:()=>tracker?.current,
    onStageChange:fn=>{redrawScope=fn;}};
})();
