'use strict';
const $ = (id) => document.getElementById(id);
const key = location.hash.slice(1) || sessionStorage.getItem('sts-key') || '';
const pageVersion = document.querySelector('.studio-version')?.textContent.trim();
try {
  const savedId = localStorage.getItem('sts-last-id');
  if (savedId !== null && /^\d+$/.test(savedId) && Number(savedId) <= 253) $('node').value = savedId;
} catch {} // Browsing with storage disabled must still allow a connection.
if (location.hash) {
  sessionStorage.setItem('sts-key', key);
  history.replaceState(null, '', location.pathname + location.search);
}
let state,
  busy = false,
  report = null,
  candidate = null,
  deviceKey = '';
const fmt = (n, d = 2) =>
  (Math.abs(n) < 0.5 * 10 ** -d ? 0 : Number(n)).toLocaleString('en-US', {
    minimumFractionDigits: d,
    maximumFractionDigits: d
  });
let registerKey = '',
  savedGeneration = null,
  adapter = null,
  tuningKey = '',
  analysisKey = '';
let archiveScope = '', archiveData = [];
let registerVisit = '', registerAttempt = '', registerRead = null, registerError = '';
const registerDrafts = new Map();
let registerSaveButtons = [];
const angleMode = 'fit';
function notice(message) {
  $('notification').textContent = message;
  $('notification').hidden = !message;
}
class StudioConnectionError extends Error {}
function showConnectionStatus(message = '') {
  const banner = $('workspace-link');
  if (banner.textContent !== message) banner.textContent = message;
  banner.hidden = !message;
}
async function api(command, args = {}) {
  let res, data;
  const body = JSON.stringify({ command, arguments: args });
  try {
    res = await fetch('/api', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json', 'X-Studio-Key': key },
      body
    });
    data = await res.json();
  } catch (cause) {
    const error=new StudioConnectionError('Response lost for '+command.replaceAll('_',' ')+'.', {cause});
    error.command=command;
    throw error;
  }
  if (!res.ok) throw Error(data.error || res.statusText);
  return data;
}
let stateRequest=0, lastStateResponse=0;
async function refresh() {
  const request=++stateRequest;
  const previous = state?.analysis;
  const known = previous && !previous.deferred ? [previous.run_id,previous.state] : null;
  let next;
  try {
    next = await api('state', {compact:true, known_analysis:known, chart_window:chartDuration()});
  } catch (error) {
    if (request < lastStateResponse) return;
    if (state) {
      state.telemetry_fresh=false;
      for (const node of state.monitor_nodes || []) node.telemetry_fresh=false;
      render();
    }
    if (error instanceof StudioConnectionError) {
      showConnectionStatus(state?.calibration?.state === 'running'
        ? 'Reconnecting to Studio. Calibration status may be out of date.'
        : 'Reconnecting to Studio. Waiting for live status.');
    } else {
      showConnectionStatus(error.message);
    }
    return;
  }
  if (request<lastStateResponse) return;
  lastStateResponse=request;
  if (pageVersion && next.studio_version && pageVersion !== next.studio_version) {
    location.reload();
    return;
  }
  // Running hosts from before chart windows still return the full preview.
  if (next.view!=='chart') next.trace.points = ShaftChart.recentPoints(next.trace.points, next.trace.seconds);
  // An already running host can still report the former register view.
  if (next.view === 'control') next.view = 'devices';
  if (next.analysis?.deferred && known && next.analysis.run_id===known[0] && next.analysis.state===known[1])
    next.analysis=previous;
  state = next;
  render();
  showConnectionStatus();
}
async function action(command, args = {}) {
  try {
    const result = await api(command, args);
    notice('');
    await refresh();
    return result;
  } catch (e) {
    if (e instanceof StudioConnectionError && command==='archive_open')
      showConnectionStatus('Recorded run unavailable. Reconnecting to Studio.');
    else notice(e.message);
  }
}
function showTab(name) {
  const pane=name==='chart'?'monitor':name;
  for (const panel of document.querySelectorAll('.pane')) panel.hidden = panel.id !== pane;
  $('monitor').classList.toggle('focus-chart',name==='chart');
  $('chart-options').hidden=name!=='chart';
  for (const btn of document.querySelectorAll('.nav')) {
    btn.classList.toggle('active', btn.dataset.tab === name);
    if (btn.dataset.tab === name) btn.setAttribute('aria-current', 'page');
    else btn.removeAttribute('aria-current');
  }
  StudioLayout.viewChanged();
}
async function tab(name) {
  try {
    await api('view', { name });
    if (state) {
      state.view = name;
      render();
    } else showTab(name);
  } catch (error) {
    notice(error.message);
  }
}
function fields(el, items) {
  el.replaceChildren();
  for (const [label, value] of items) {
    const dt = document.createElement('dt'),
      dd = document.createElement('dd');
    dt.textContent = label;
    dd.textContent = value;
    el.append(dt, dd);
  }
}
function registerDeviceKey() {
  const device=state?.devices?.find(d=>d.id===state.selected);
  return state?.source==='live' && device?.model==='9.3' ? state.port+':'+device.id+':'+device.uid : '';
}
function canReadRegisters() {
  const cal=state?.calibration || {};
  return Boolean(registerDeviceKey() && !state.scanning && state.maintenance?.state!=='running' &&
    !cal.running && !cal.active && !['running','recording','fitting','applying','validating'].includes(cal.state));
}
async function readRegisters() {
  const scope=registerDeviceKey();
  if (!canReadRegisters() || registerRead) return;
  registerAttempt=scope;
  const request={scope};
  registerRead=request;
  $('read-registers').disabled=true;
  try {
    const result=await api('registers',{id:state.selected,keep_view:true});
    if (registerDeviceKey()!==scope) return;
    state.registers=result;
    if (registerError && $('notification').textContent===registerError) notice('');
    registerError='';
    // The response is a snapshot. Status polling must not initiate another read.
    render();
  } catch (error) {
    if (registerDeviceKey()===scope) {
      registerError=error.message;
      notice(registerError);
    }
  } finally {
    if (registerRead===request) registerRead=null;
    if (registerVisit===scope && registerDeviceKey()===scope) registerAttempt=scope;
    if (state) render();
  }
}
function renderRegisters(nk, allow) {
  const visit=state.view==='devices' ? registerDeviceKey() : '';
  if (visit!==registerVisit) {
    registerVisit=visit;
    registerAttempt='';
  }
  const registers=state.registers?.id===state.selected ? state.registers : null;
  const raw=registers?.raw_hex || '';
  const key=nk+raw+'/'+(registers?.persistence || 'native');
  if (registerKey!==key) {
    registerKey=key;
    registerSaveButtons=[];
    const table=$('register-table').tBodies[0];
    table.replaceChildren();
    for (const field of registers?.rows || []) {
      const row=table.insertRow();
      for (const value of [field.address,field.name,field.value,field.persistence]) row.insertCell().textContent=value;
      const cell=row.insertCell();
      if (field.bounds.length) {
        const input=document.createElement('input'),btn=document.createElement('button');
        input.type='number';
        input.value=registerDrafts.get(field.address)?.value ?? field.value;
        input.min=field.bounds[0];input.max=field.bounds[1];
        input.setAttribute('aria-label','New '+field.name);
        input.oninput=()=>{
          if (String(input.value)===String(field.value)) registerDrafts.delete(field.address);
          else registerDrafts.set(field.address,{value:input.value,expected:registerDrafts.get(field.address)?.expected ?? field.value});
        };
        btn.textContent=registers.persistence==='ram_until_explicit_save'?'Apply in RAM':'Save';btn.className='outline';
        if (registers.persistence==='ram_until_explicit_save') btn.title='Persistent storage requires an explicit profile save.';
        btn.onclick=async()=>{
          if (!canReadRegisters() || registerRead || !input.reportValidity()) return;
          const scope=registerDeviceKey();
          const result=await action('register_set',{id:state.selected,address:field.address,value:Number(input.value),
            expected:registerDrafts.get(field.address)?.expected ?? field.value});
          if (result && registerDeviceKey()===scope) {
            registerDrafts.delete(field.address);
            registerKey='';
            render();
          }
        };
        registerSaveButtons.push(btn);
        cell.append(input,btn);
      } else cell.textContent='Read only';
    }
    $('hex').textContent=raw.match(/.{2}/g)?.join(' ') || '';
    $('raw-registers').hidden=!raw;
  }
  for (const btn of registerSaveButtons) btn.disabled=!allow || Boolean(registerRead);
  $('read-registers').disabled=!allow || Boolean(registerRead);
  if (visit && allow && !registerRead && registerAttempt!==visit) void readRegisters();
}
const monitorCards=new Map();
const chartDuration=()=>state?.view==='chart'?Number($('chart-window').value):30;
try {
  const duration=localStorage.getItem('sts-chart-seconds');
  if (['10','20','30','60'].includes(duration)) $('chart-window').value=duration;
} catch {}
$('chart-window').onchange=()=>{
  try {localStorage.setItem('sts-chart-seconds',$('chart-window').value);} catch {}
  renderMonitorCharts();
};
$('chart-motor').onchange=renderMonitorCharts;
$('chart-id').onchange=()=>action('select',{id:Number($('chart-id').value)});
let chartRecordingPending=false;
function renderChartRecording() {
  const r=state.chart_recording || {}, active=r.state==='recording', saving=r.state==='saving';
  const button=$('record-charts'), status=$('record-charts-status'), link=$('download-chart-recording');
  button.textContent=saving?'Saving…':active?'Stop & save':'Record data';
  button.dataset.recording=String(active);
  button.disabled=chartRecordingPending || saving || (!active && (state.source!=='live' || !state.port || !state.devices.length ||
    state.scanning || state.calibration?.state==='running' || state.maintenance?.state==='running'));
  const seconds=Math.floor(r.elapsed_s || 0), duration=Math.floor(seconds/60)+':'+String(seconds%60).padStart(2,'0');
  const samples=String(r.samples || 0)+' samples';
  const counts=Object.entries(r.samples_by_id || {}).map(([id,n])=>'ID '+id+': '+n+' samples').join(' · ');
  status.textContent=r.error?r.error:active?'Recording · '+duration+' · '+samples:saving?'Saving · '+samples:
    r.state==='saved'?'Saved · '+duration+' · '+samples:'All displayed servos · data only';
  status.title=[counts,r.path,r.reason].filter(Boolean).join('\n');
  link.hidden=!r.name || !['saved','incomplete','failed'].includes(r.state);
  link.disabled=chartRecordingPending;
  link.title=r.path || '';
}
function createMonitorCard(key) {
  const article=$('monitor-chart-template').content.firstElementChild.cloneNode(true);
  const ui=Object.fromEntries([...article.querySelectorAll('[data-chart]')].map(el=>[el.dataset.chart,el]));
  const card={article,ui,hover:null,frozen:null};
  ui.cursor.id='monitor-cursor-'+key;
  ui.canvas.setAttribute('aria-describedby',ui.cursor.id);
  ui.pause.onclick=()=>{card.frozen=card.frozen?null:card.trace;paintMonitorCard(card);};
  ui.canvas.onpointermove=event=>{
    card.hover=ShaftChart.nearest(ui.canvas,(card.frozen || card.trace).points,event.clientX-ui.canvas.getBoundingClientRect().left);
    paintMonitorCard(card);
  };
  ui.canvas.onpointerleave=ui.canvas.onblur=()=>{card.hover=null;paintMonitorCard(card);};
  ui.canvas.onkeydown=event=>{
    const last=(card.frozen || card.trace).points.length-1;
    if (last<0 || !['ArrowLeft','ArrowRight','Home','End'].includes(event.key)) return;
    event.preventDefault();
    card.hover=event.key==='Home'?0:event.key==='End'?last:
      Math.min(last,Math.max(0,(card.hover??-1)+(event.key==='ArrowLeft'?-1:1)));
    paintMonitorCard(card);
  };
  return card;
}
function paintMonitorCard(card) {
  const {ui,live,fresh}=card, t=card.frozen || card.trace, hostTime=t.time_basis==='host_receipt';
  const focus=state.view==='chart', showMotor=!hostTime && (!focus || $('chart-motor').checked);
  ui.motorLegend.hidden=!showMotor;
  ui.targetLegend.hidden=!t.targets?.some(Number.isFinite);
  const status=hostTime?['Host receipt time',card.frozen?'Paused':fresh?'':'Waiting for position'].filter(Boolean).join(' · '):
    card.frozen?'Paused':live?(fresh?'':'Waiting for paired samples'):state.name || 'No recording loaded';
  ui.status.hidden=!status;
  ui.status.textContent=status;
  ui.canvas.setAttribute('aria-label',ui.title.textContent+'. '+(hostTime?'Output angle by host receipt time.':
    showMotor?'Motor and output angles by device time on separate scales.':'Output angle by device time.')+
    (ui.targetLegend.hidden?'':' Target on the output scale.')+' Units: '+AngleUnits.suffix()+'. Use arrow keys to inspect samples.');
  ui.outputLabel.textContent=(t.output_frame==='servo'?'Output':'Output sensor')+(AngleUnits.counts?' · counts':'');
  ui.outputLabel.title=t.output_frame==='servo'?'Same zero as the position dial':'Output encoder zero';
  const plot=ShaftChart.draw(ui.canvas,t.points,card.hover,angleMode,t.seconds,AngleUnits.counts,
    {duration:chartDuration(),targets:t.targets,showMotor,focus});
  const targetText=v=>Number.isFinite(v)?AngleUnits.format(AngleUnits.axisValue(v,1))+(AngleUnits.counts?' counts':'°'):'—';
  ui.target.textContent=targetText(plot?.target);
  [ui.motor,ui.output].forEach((el,index)=>{
    el.textContent=Number.isFinite(plot?.latest[index])?AngleUnits.format(AngleUnits.axisValue(plot.latest[index],index))+
      (AngleUnits.counts?' counts':'°'):'—';
  });
  ui.pause.disabled=!live || !t.count;
  ui.pause.textContent=card.frozen?'Resume view':'Pause view';
  const cursor=plot?.cursor;
  ui.cursor.hidden=!cursor;
  ui.cursor.textContent=cursor?fmt(cursor.find(Boolean).age,3)+' s · '+cursor.map((sample,i)=>
    sample && (i?'Output ':'Motor ')+(AngleUnits.counts?AngleUnits.format(AngleUnits.axisValue(sample.angle,i))+' counts':
      fmt(sample.angle,2)+'° ('+sample.count+' counts)')).filter(Boolean).join(' · ')+
      (Number.isFinite(plot.cursorTarget)?' · Target '+targetText(plot.cursorTarget):''):'';
}
function renderMonitorCharts() {
  renderChartRecording();
  const live=state.source==='live', stack=$('monitor-charts'), files=$('trace-files');
  const nodes=new Map((state.monitor_nodes || []).map(node=>[node.id,node]));
  const devices=live && state.devices.length?[...state.devices].sort((a,b)=>a.id-b.id):[null];
  const focus=state.view==='chart', picker=$('chart-id');
  if (focus) {
    const ids=devices.filter(Boolean).map(d=>d.id);
    if (picker.dataset.ids!==ids.join(',')) {
      picker.replaceChildren(...ids.map(id=>new Option('ID '+id,String(id))));
      picker.dataset.ids=ids.join(',');
    }
    picker.hidden=!ids.length;
    picker.value=String(state.selected);
    picker.disabled=state.scanning || state.calibration?.state==='running' || state.maintenance?.state==='running';
  }
  const wanted=new Set();
  for (const [index,device] of devices.entries()) {
    const key=device?.id ?? 'recording';
    wanted.add(key);
    const selected=!device || device.id===state.selected;
    const node=nodes.get(key) || (selected?state:null);
    const factory=device?.model==='9.3' && !device.timed && !device.source_firmware;
    const trace=node?.output_preview || (!factory && node?.trace) || {points:[],count:0,seconds:0,
      capture_id:node?.trace?.capture_id,time_basis:factory?'host_receipt':'device',output_frame:'servo'};
    let card=monitorCards.get(key);
    if (!card) {card=createMonitorCard(key);monitorCards.set(key,card);}
    const reference=live?state.angle_references?.[key]:null;
    const scope=[state.source,state.port,device?.uid,trace.capture_id,trace.time_basis,state.name,reference?.token].join('/');
    if (card.scope!==scope) {card.scope=scope;card.frozen=null;card.hover=null;}
    const shifted=reference?ShaftChart.referenced(trace,reference):trace;
    const offset=reference?(reference.angle_degrees || 0)-(reference.command_counts ?? reference.counts)*360/4096:0;
    const targets=trace.native_target_deg?.map((v,i)=>Number.isFinite(v)?((v+offset+(trace.request_residual_deg?.[i] ?? 0))%360+360)%360:null);
    Object.assign(card,{trace:{...shifted,targets},live,fresh:node?.telemetry_fresh});
    card.article.hidden=focus && !selected;
    if (selected) $('chart-motor').parentElement.hidden=Boolean(factory);
    card.ui.title.textContent=device?'ID '+key+' · Shaft angles':'Shaft angles';
    const torque=node?.overview?.torque;
    card.ui.torque.hidden=!device || !node?.telemetry_fresh || ![0,1].includes(torque);
    card.ui.torque.textContent=torque?'Torque on':'Torque off';
    if (stack.children[index]!==card.article) stack.insertBefore(card.article,stack.children[index] || null);
    if (selected) {
      if (files.parentElement!==card.ui.pause.parentElement) card.ui.pause.parentElement.append(files);
      $('export').disabled=trace.time_basis==='host_receipt' || !trace.count;
    }
    if (!card.article.hidden) paintMonitorCard(card);
  }
  for (const [id,card] of monitorCards) if (!wanted.has(id)) {
    if (card.article.contains(files)) {$('monitor').append(files);$('export').disabled=true;}
    card.article.remove();monitorCards.delete(id);
  }
}
function rememberSelectedId() {
  if (state.source !== 'live' || !Number.isInteger(state.selected)) return;
  $('node').value = String(state.selected);
  try {
    if (localStorage.getItem('sts-last-id') !== String(state.selected))
      localStorage.setItem('sts-last-id', String(state.selected));
  } catch {}
}
function render() {
  rememberSelectedId();
  if (state.view && document.querySelector('.nav.active')?.dataset.tab!==state.view) showTab(state.view);
  const live = state.source === 'live';
  const names = {
    demo: 'Recorded demo',
    file: 'Imported recording',
    capture: 'Disconnected capture',
    empty: 'Offline',
    live: 'Live port'
  };
  const d = state.devices.find(device => device.id === state.selected);
  const connection = [names[state.source]];
  if (live) {
    connection.push(state.port);
    if (d) connection.push((d.model === '9.3' ? 'STS3215' : 'Model ' + d.model) + ' · ID ' + d.id);
  }
  $('source').textContent = connection.join(' · ');
  $('source').classList.toggle('live', live);
  const busIds = $('bus-ids');
  busIds.hidden = !live || state.devices.length < 2;
  if (busIds.hidden) busIds.open = false;
  else {
    $('bus-count').textContent = state.devices.length + ' IDs';
    $('bus-list').textContent = 'Bus IDs ' + state.devices.map(device => device.id).sort((a,b) => a-b).join(', ');
  }
  if (state.view==='monitor' || state.view==='chart') renderMonitorCharts();
  $('connection').textContent = live ? 'Disconnect' : 'Connect';
  $('port').required = !live;
  $('port').disabled = live;
  $('baud').disabled = live;
  $('node').disabled = live;
  let scanMessage = state.error || '';
  if (!scanMessage && live) {
    if (state.scanning) scanMessage = state.scanning + ' addresses remaining';
    else if (!state.devices.length) scanMessage = 'No reply at the queried addresses';
  }
  const scanStatus = $('scan-status');
  if (scanStatus.textContent !== scanMessage) scanStatus.textContent = scanMessage;
  scanStatus.hidden = !scanMessage;
  $('inventory').replaceChildren();
  for (const d of state.devices) {
    const b = document.createElement('button');
    b.className = 'device-btn ' + (state.selected === d.id ? 'primary' : 'outline');
    b.textContent = 'ID ' + d.id + ' · Model ' + d.model;
    b.onclick = () => action('select', { id: d.id });
    $('inventory').append(b);
  }
  const nk = d ? state.port + ':' + d.id + ':' + d.uid : '';
  if (deviceKey !== nk) {
    $('id-isolated').checked = false;
    $('new-bus-id').value = '';
    report = null;
    candidate = null;
    savedGeneration = null;
    adapter = null;
    registerKey = '';
    registerDrafts.clear();
    deviceKey = nk;
  }
  if (state.profile && state.profile.id === d?.id) report = state.profile;
  const extra = Object.entries(state.details).filter(([k])=>k!=='kinematics').map(([k, v]) => [k.replaceAll('_', ' '), v]);
  const desc = d
    ? [
        ['Bus ID', d.id],
        ['Model', d.model],
        ['Chip', d.chip || 'Not reported'],
        ['Encoder telemetry', d.timed ? 'DS' + d.timed + ' · device timestamps' : 'STS position register'],
        ['Motor sensor', d.motor === 1 ? 'MT6701' : (d.motor ?? 'Not reported')],
        ['Output sensor', d.output === 2 ? 'AS5600' : (d.output ?? 'Not reported')],
        ['Flash / SRAM', d.flash_kib ? d.flash_kib + ' / ' + d.ram_kib + ' KiB' : 'Not reported'],
        ['Device identity', d.uid || 'Not reported'],
        ...extra
      ]
    : [['Device', 'No servo selected']];
  fields($('device-detail'), desc);
  const capable = Boolean(d && d.caps & 2);
  $('cal-state').textContent = d
    ? 'ID ' +
      d.id +
      ' · Model ' +
      d.model +
      (d.timed
        ? ' · Timed encoder feedback detected'
        : ' · Standard STS monitoring available; dual-encoder calibration unavailable.')
    : 'Connect and select a servo to inspect its calibration capabilities.';
  const cal = state.calibration || {},
    maint = state.maintenance || {};
  const active = Boolean(
    cal.running ||
      cal.active ||
      cal.state === 'running' ||
      ['recording', 'fitting', 'applying', 'validating'].includes(cal.state)
  );
  const maintenance = maint.state === 'running';
  Overview.render(state, d, active, maintenance);
  const motion = Boolean(d && d.caps & 16);
  const trials = Boolean(d && d.caps & 32);
  fields($('cal-detail'), [
    ['Timed capture', d && d.timed ? 'Available' : d ? 'Unavailable' : 'Awaiting device'],
    ['Persistent calibration', capable ? 'Supported' : 'Unavailable'],
    ['Device-timed motion', motion ? 'Supported' : d ? 'Unavailable' : 'Awaiting device'],
    ['Temporary profile trials', trials ? 'Supported' : d ? 'Unavailable' : 'Awaiting device']
  ]);
  if ($('profile-actions')) {
    $('profile-box').hidden = !capable;
    $('profile-details').hidden = !report;
    $('profile-save').disabled = !report;
    $('archive-format-option').hidden = !candidate;
    const archiveSchema = candidate && Number.parseInt(candidate.payload_hex.slice(0, 2), 16);
    const targetSchema = $('archive-format').value === 'original' ? archiveSchema : Number($('archive-format').value);
    for (const schema of [2, 3, 4]) {
      $('archive-format').querySelector('[value="' + schema + '"]').disabled = !(report?.max_profile_schema >= schema);
    }
    $('profile-apply').disabled = active || maintenance || !(report && candidate && candidate.uid === d?.uid) ||
      targetSchema > report?.max_profile_schema;
    $('profile-rollback').disabled = active || maintenance || !(
      report &&
      report.previous_generation != null &&
      report.previous_generation !== 0
    );
    $('profile-pending').textContent = candidate && targetSchema > report?.max_profile_schema
      ? 'Choose a profile format supported by this firmware. Maximum schema: ' + report.max_profile_schema + '.'
      : candidate
      ? 'Opened generation ' + candidate.generation + ' · ' + candidate.uid
      : '';
    if (report)
      fields($('profile-details'), [
        ['Active generation', report.generation],
        ['Active profile schema', report.schema],
        ['CRC32', Number(report.crc32).toString(16).padStart(8, '0')],
        ['Previous generation', report.previous_generation ?? 'None'],
      ]);
  }
  $('tuning-box').hidden = false;
  queueMicrotask(() => ControllerSettings.render());
  const precisionMask = report?.precision_mask || 0;
  $('precision-box').disabled = !precisionMask;
  $('precision-position').hidden = !(precisionMask & 1);
  $('precision-velocity').hidden = !(precisionMask & 2);
  $('precision-output').hidden = !(precisionMask & 4);
  $('precision-drive').hidden = !(precisionMask & 8);
  $('tune-output-model').disabled = !(report?.schema >= 3 && report.parameters.output_knots_q4?.some(n => n !== 0));
  $('tune-drive-model').disabled = !(report?.schema >= 3 && report.parameters.drive_pwm_max > report.parameters.drive_pwm_min);
  const model = report?.parameters.observer_model;
  for (const [name, bit, calibrated] of [
    ['observer', 16, model?.kx_q15], ['trajectory', 32, model?.feedforward_limit_pwm],
    ['backlash', 64, model?.slack_q8], ['planner', 128, report?.parameters.mode===1]
  ]) {
    $('precision-' + name).hidden = !(precisionMask & bit);
    $('tune-' + name).disabled = !calibrated;
  }
  $('observer-guidance').hidden = !(precisionMask & 16);
  const nextTuning = report ? report.uid + ':' + report.generation : '';
  if (nextTuning !== tuningKey) {
    tuningKey = nextTuning;
    if (report) {
      const p = report.parameters;
      for (const [key, value] of Object.entries({
        mode: p.mode,
        position: p.position_gain,
        kp: p.velocity_kp,
        ki: p.velocity_ki,
        limit: p.pwm_limit,
        map: p.map_percent,
        bias: Number(p.motor_position || 0),
        'bias-limit': p.bias_limit_counts || 0,
        'bias-rate': p.bias_rate_counts_s || 0,
        ff: Number(p.velocity_feedforward || 0),
        'ff-positive': p.feedforward_positive_gain || 0,
        'ff-negative': p.feedforward_negative_gain || 0,
        'ff-limit': p.feedforward_limit_pwm || 0,
        'output-model': Number(p.output_correction || 0),
        'drive-model': Number(p.drive_compensation || 0),
        observer: Number(p.observer || 0),
        trajectory: Number(p.trajectory_feedforward || 0),
        backlash: Number(p.backlash || 0), planner: Number(p.planner_velocity || 0)
      }))
        $('tune-' + key).value = value;
    }
  }
  const allow=Boolean(live && d && d.model==='9.3' && !active && !maintenance && !state.scanning);
  renderRegisters(nk,allow);
  const canCal = Boolean(
    motion &&
      capable &&
      d.timed === 2 &&
      d.clock === 6000000 &&
      d.motor === 1 &&
      d.output === 2 &&
      d.board === 1 &&
      cal.state !== 'unavailable' &&
      !maintenance
  );
  const sourceCal=Boolean(live && d?.source_calibration?.motion_available && !maintenance && !state.scanning);
  CalibrationGuide.render(state, d, cal, active, sourceCal || canCal && trials, sourceCal || canCal);
  $('stop-run').disabled = !active;
  const progress = Math.max(
    0,
    Math.min(1, Number(cal.progress) || (Number(cal.step) || 0) / (Number(cal.total) || 1))
  );
  $('cal-progress').value = progress;
  $('cal-progress').hidden = !cal.run_id || cal.guided;
  $('run-state').textContent = CalibrationGuide.isReset()?'':cal.run_id ? cal.message || StudioLayout.stageLabel(cal.phase)
    : !canCal ? 'Calibration requires a supported servo with two encoders.'
    : !trials ? 'This servo supports individual tests. The full sequence requires profile trials.' : '';
  $('flash-start').disabled = !allow || (capable && (!report || savedGeneration !== report.generation));
  $('flash-note').textContent = capable
    ? 'Save the currently active profile under Calibration before installing firmware.'
    : 'Use the encoded image for the selected board.';
  $('flash-state').textContent = [
    maint.state === 'idle' ? '' : maint.state,
    maint.error || '',
    maint.result?.acknowledged_blocks ? maint.result.acknowledged_blocks + ' blocks acknowledged' : ''
  ]
    .filter(Boolean)
    .join(' · ');
  $('flash-progress').hidden = !maintenance && !maint.total;
  $('flash-progress').value = maint.total ? maint.sent / maint.total : 0;
  $('adapter-info').disabled = !live || active || maintenance;
  $('adapter-flash').disabled = !adapter || !live || active || maintenance;
  $('connection').disabled = active || maintenance;
  $('apply-bus-id').disabled = !allow || !live;
  $('id-isolation-label').hidden = !d || Boolean(d.uid);
  $('scan-button').disabled = !live || Boolean(state.scanning) || active || maintenance;
  const jointAvailable = Boolean(d?.uid && !active && !maintenance);
  for (const id of ['joint-read', 'joint-save', 'joint-capture']) $(id).disabled = !jointAvailable;
  const joint = state.joint || {};
  $('joint-reset').hidden = !jointAvailable || !Object.keys(joint.captures || {}).length;
  fields($('joint-summary'), [
    ...Object.entries(joint.captures || {}).map(([k, v]) => [
      k.replaceAll('_', ' '),
      v.count + ' counts' + (v.angle_deg == null ? '' : ' · ' + v.angle_deg + '°')
    ]),
    ...(joint.profile
      ? [
          ['Saved joint', joint.profile.name],
          ['Direction', joint.profile.direction],
          ['Travel', joint.profile.min_count + ' – ' + joint.profile.max_count + ' counts']
        ]
      : [])
  ]);
  StudioLayout.update(cal, state.analysis, active);
  if (!$('calibration').hidden) {
    updateHistory(d, cal, active);
    const displayCal=CalibrationGuide.isReset()?{}:cal;
    renderLive(displayCal, active);
    renderCalibrationAngles(displayCal,active);
    $('results-card').hidden = active;
    const a = state.analysis || {};
    if (!active) {
      const selectedAnalysis = CalibrationGuide.isReset() || (a.archive && d && a.archive.uid !== d.uid) ? {} : a;
      CalibrationGuide.renderResult(selectedAnalysis, cal, d?.uid);
      renderAnalysis(selectedAnalysis);
    }
    renderArchiveMenu(d);
  }
}
async function updateHistory(device, cal, active) {
  const finished = cal.run_id && ['completed', 'recorded', 'rejected', 'failed', 'stopped'].includes(cal.state);
  const latest = finished ? cal.run_id : '';
  const scope = [device?.id, device?.uid, active ? 'live-'+(cal.run_id || '') : latest].join(':');
  if (scope === archiveScope) return;
  archiveScope = scope;
  try {
    const { runs } = await api('archive_list');
    if (scope !== archiveScope) return;
    archiveData = runs;
    CalibrationGuide.loadHistory(device?.uid,runs);
    renderArchiveMenu(device);
  } catch (error) {
    if (archiveScope === scope) {
      archiveScope = '';
      notice(error.message);
    }
  }
}
function renderArchiveMenu(device=state.devices?.find(d=>d.id===state.selected)) {
  const stage=CalibrationGuide.inspectedStage?.(),uid=device?.uid || state.analysis?.archive?.uid;
  const runs=archiveData.filter(r=>(!uid || r.uid===uid) && (!stage || (r.recorded_stages || [r.stage]).includes(stage)));
  const seen=CalibrationGuide.inspectedRun?.() || state.analysis?.archive?.run_id;
  const menu=$('archive-run'),key=JSON.stringify([uid,stage,seen,runs.map(r=>[r.run_id,r.outcome])]);
  if (menu.dataset.scope===key)return;
  menu.dataset.scope=key;
  $('archive-run-label').textContent='Recorded run'+(stage?' · '+StudioLayout.stageLabel(stage):'');
  menu.replaceChildren(...runs.map(r=>{
    const date=new Date(r.completed_at).toLocaleString(undefined,{dateStyle:'short',timeStyle:'short'});
    const option=new Option('ID '+r.id+' · '+date+' · '+r.outcome,r.run_id);
    option.title=option.text;return option;
  }));
  const current=runs.some(r=>r.run_id===seen);
  if (!current)menu.add(new Option(runs.length?'Select a recording':'No recordings for this test',''));
  menu.value=current?seen:'';
  menu.disabled=$('archive-show').disabled=!runs.length;
}
const observeCalibration=ShaftChart.calibrationFeed();
let calShaftPaint=null;
function renderCalibrationAngles(cal,active) {
  const trace=observeCalibration(active ? cal : null), card=$('cal-shaft-live'), canvas=$('cal-shaft-chart');
  card.hidden=!trace.points.length;
  if (card.hidden) {calShaftPaint=null; return;}
  const now=performance.now(), size=[canvas.clientWidth,canvas.clientHeight,window.devicePixelRatio].join('/');
  if (calShaftPaint?.scope===trace.scope && calShaftPaint.size===size &&
      (calShaftPaint.tick===trace.tick || now-calShaftPaint.time<250)) return;
  const graph=ShaftChart.draw(canvas,trace.points,null,'fit',trace.end);
  if (!graph) return;
  calShaftPaint={scope:trace.scope,size,tick:trace.tick,time:now};
  $('cal-motor-angle').textContent=fmt(graph.latest[0],2)+'°';
  $('cal-output-angle').textContent=fmt(graph.latest[1],2)+'°';
  $('cal-output-axis').textContent=cal.live_shafts.output_frame==='servo'?'Output':'Output sensor';
}
function renderLive(cal, active) {
  const live = cal.live_plot;
  if (active && (!live?.points?.length || CalibrationGuide.inspectedStage()!==CalibrationGuide.activeStage())) {
    const selected=CalibrationGuide.stagePlots([],true);
    $('cal-run-view').hidden=$('run-live').hidden=$('live-tools').hidden=!selected.length;
    $('live-empty').hidden=true;
    if (selected.length) renderPlots($('live-plots'),selected,[cal.run_id,CalibrationGuide.inspectedStage(),selected.length].join(':'));
    return;
  }
  $('cal-run-view').hidden=$('run-live').hidden = !(active && live?.points?.length);
  if ($('run-live').hidden) return;
  $('live-label').textContent = StudioLayout.stageLabel(live.label || live.stage);
  const line = (name, column, origin=0, stamp=0) => ({name, x:live.points.map(p => (p[stamp] ?? p[0])/1000),
    y:live.points.map(p => p[column] == null ? null : p[column]-origin)});
  const fixed = cal.stage === 'fixed_output';
  const output = [line('Output',1,live.origin_count,6)];
  if (!fixed) output.push(line('Target',2,live.origin_count));
  const plots = [
    {title:fixed ? 'Clamped output displacement' : 'Position from center', x_unit:'s', y_unit:'output counts',
     series:output},
    {title:'Motor travel', x_unit:'s', y_unit:'output counts', series:[line('Motor / ratio',3,0,5)]},
    {title:'Applied drive', x_unit:'s', y_unit:'signed PWM', series:[line('PWM',4)]}
  ];
  if (cal.guided) {
    const first = live.points[0], toDegrees = 360 / 4096;
    const travel = [line('Output',1,first[1],6), line('Motor / gear ratio',3,first[3],5)];
    plots.unshift({title:'Shaft displacement', x_unit:'s', y_unit:'°',
      series:travel.map(s => ({...s, y:s.y.map(value => value === null ? null : value*toDegrees)}))});
  }
  const registerWindow = cal.as5600_live;
  if (registerWindow?.id === live.label) {
    const chart = CalibrationGuide.registerPlot(registerWindow, live.clock_hz);
    if (chart) plots.unshift(chart);
  }
  const registerTick = registerWindow?.points?.at(-1)?.[2];
  const selected=CalibrationGuide.stagePlots(plots,true);
  $('cal-run-view').hidden=$('run-live').hidden=!selected.length;
  if (selected.length) renderPlots($('live-plots'), selected, [live.run_id,live.stage,live.label,live.revision,registerTick,CalibrationGuide.inspectedStage()].join(':'));
}
function renderAnalysis(a) {
  $('analysis-status').classList.toggle('visually-hidden', Boolean(a.archive && !a.error && a.state === 'completed'));
  $('analysis-status').textContent = a.error || (a.restoring && a.state==='running' ? 'Restoring selected report...' : a.archive ?
    'Servo ID ' + a.archive.id + ' · ' + StudioLayout.stageLabel(a.archive.stage) + (a.state === 'running' ? ' · Loading…' : '') :
    a.message || [a.method, a.state].filter(Boolean).join(' · '));
  $('save-analysis').hidden = a.state !== 'completed';
  const selected=a.guided || a.archive ? CalibrationGuide.inspectedStage():null;
  const k = JSON.stringify([a.run_id, a.state, a.method, !!a.deferred, selected]);
  if (k !== analysisKey) {
    analysisKey = k;
    const levels = a.pwm_levels || [];
    $('archive-duty-label').hidden = !levels.length || (selected && selected!=='drive');
    $('archive-duty').replaceChildren(...levels.map(v => new Option(String(v),String(v))));
    if (levels.length) $('archive-duty').value = String(a.summary.selected_pwm);
    const segments = a.segments || [];
    $('archive-segment-label').hidden = !segments.length || Boolean(selected);
    $('archive-segment').replaceChildren(...segments.map(s => new Option(StudioLayout.stageLabel(s.label),String(s.id))));
    if (segments.length) $('archive-segment').value = String(a.segment);
    fields(
      $('analysis-summary'),
      Object.entries(a.summary || {}).map(([key, v]) => [
        key.replaceAll('_', ' '),
        Array.isArray(v)
          ? v.length + ' entries'
          : v && typeof v === 'object'
            ? Object.keys(v).slice(0, 5).join(', ')
            : v
      ])
    );
  }
  StudioLayout.showFacts(a.archive, state.source);
  if (selected) $('result-facts').hidden=true;
  renderPlots($('analysis-plots'), selected?CalibrationGuide.stagePlots(a.plots || []):a.plots || [], k);
}
CalibrationGuide.onStageChange(()=>render());
function renderPlots(container, plots, revision) {
  // An open host session can still serve an archive plot generated by an earlier release.
  plots = StudioLayout.plot(container, plots.map(p => {
    if (p.title !== 'Recorded motion of both shafts') return p;
    const series = p.series.map(s => {
      let name = s.name;
      if (name === 'Output encoder') name = 'Output';
      else if (name === 'Command from starting native position') name = 'Target';
      else if (name.startsWith('Motor /')) name = name.replace(/:1$/, '');
      return {...s, name};
    });
    return {...p, title:'Shaft displacement', x_unit:'s', y_unit:'°', series, note:''};
  }));
  const structure = JSON.stringify(plots.map(p => [p.title,p.note,p.artifact_id,p.series.map(s => s.name)]));
  const size = [container.clientWidth,window.innerHeight,window.devicePixelRatio,structure].join(':');
  if (container._revision === revision && container._size === size) return;
  container._revision = revision;
  container._size = size;
  if (container._structure !== structure) {
    container._structure = structure;
    container.replaceChildren();
    for (const plot of plots) {
      const section = document.createElement('section'),
        h = document.createElement('h4'),
        p = document.createElement('p'),
        c = document.createElement('canvas');
      h.textContent = plot.title;
      p.className = 'plot-legend';
      for (const [n, s] of (plot.series || []).entries()) {
        const label = document.createElement('span');
        let colorIndex = n % 4;
        if (s.name.startsWith('HYST 1 ·')) colorIndex = s.name.endsWith('RAW ANGLE') ? 2 : 3;
        if (s.name === 'Output' || s.name === 'Output encoder') colorIndex = 1;
        else if (s.name.startsWith('Motor /')) colorIndex = 0;
        else if (s.name === 'Target') colorIndex = 2;
        label.className = 'trace-' + colorIndex;
        label.textContent = s.name;
        p.append(label);
      }
      c.setAttribute('role', 'img');
      c.tabIndex=0;
      c.setAttribute('aria-label', plot.title+'. Use the left and right arrow keys to inspect samples.');
      const cursor=document.createElement('output');
      cursor.className='plot-cursor';
      cursor.hidden=true;
      cursor.setAttribute('aria-live','off');
      section.append(h, p, c, cursor);
      if (plot.note) {
        const note = document.createElement('p');
        note.textContent = StudioLayout.describeSegments(plot.note);
        section.append(note);
      }
      container.append(section);
    }
  }
  for (const [i, plot] of plots.entries()) {
    const c = container.querySelectorAll('canvas')[i];
    if (!c) continue;
    const ctx = c.getContext('2d'),
      w = c.clientWidth,
      h = c.clientHeight || 178,
      r = window.devicePixelRatio || 1;
    if (w < 120) continue;
    c.width = w * r;
    c.height = h * r;
    ctx.scale(r, r);
    ctx.font = '11px Consolas, monospace';
    let xmin = Infinity,
      xmax = -Infinity,
      ymin = Infinity,
      ymax = -Infinity;
    for (const s of plot.series || [])
      for (let j = 0; j < s.x.length; j++) {
        const x = s.x[j],
          y = s.y[j];
        if (Number.isFinite(x) && Number.isFinite(y)) {
          xmin = Math.min(xmin, x);
          xmax = Math.max(xmax, x);
          ymin = Math.min(ymin, y);
          ymax = Math.max(ymax, y);
        }
      }
    if (!Number.isFinite(xmin)) continue;
    if (xmin === xmax) { xmin -= .5; xmax += .5; }
    if (ymin === ymax) { const pad = Math.max(.001, Math.abs(ymin)*.05); ymin -= pad; ymax += pad; }
    const lx = 69,
      rx = 12,
      top = 9,
      bm = 30,
      xx = (v) => lx + ((v - xmin) / (xmax - xmin || 1)) * (w - lx - rx),
      yy = (v) => h - bm - ((v - ymin) / (ymax - ymin || 1)) * (h - top - bm);
    const cursor=c.nextElementSibling;
    function inspect(x, announce) {
      const values=[];
      for (const s of plot.series) {
        let index=-1, distance=Infinity;
        for (let j=0;j<s.x.length;j++) {
          if (!Number.isFinite(s.x[j])) continue;
          const d=Math.abs(s.x[j]-x);
          if (d<distance) {index=j; distance=d;}
        }
        if (index>=0 && Number.isFinite(s.y[index])) {
          const unit=plot.y_unit==='°' ? '°' : ' '+plot.y_unit;
          values.push(s.name+' '+Number(s.y[index].toPrecision(5))+unit);
        }
      }
      cursor.setAttribute('aria-live',announce?'polite':'off');
      cursor.textContent=[Number(x.toPrecision(5))+' '+plot.x_unit, ...values].join(' · ');
      cursor.hidden=false;
    }
    c.onpointermove=e=>{
      const fraction=Math.max(0,Math.min(1,(e.offsetX-lx)/(w-lx-rx)));
      inspect(xmin+fraction*(xmax-xmin),false);
    };
    c.onpointerleave=()=>{ if (document.activeElement!==c) cursor.hidden=true; };
    c.onblur=()=>{cursor.hidden=true;};
    c.onkeydown=e=>{
      if (!['ArrowLeft','ArrowRight','Home','End'].includes(e.key)) return;
      const xs=plot.series[0].x.filter(Number.isFinite);
      if (!xs.length) return;
      e.preventDefault();
      let i=c._cursor ?? -1;
      i=e.key==='Home'?0:e.key==='End'?xs.length-1:i+(e.key==='ArrowRight'?1:-1);
      c._cursor=Math.max(0,Math.min(xs.length-1,i));
      inspect(xs[c._cursor],true);
    };
    for (let j = 0; j <= 4; j++) {
      const x = xmin + ((xmax - xmin) * j) / 4,
        y = ymin + ((ymax - ymin) * j) / 4;
      ctx.strokeStyle = '#e2e8e3';
      ctx.beginPath();
      ctx.moveTo(lx, yy(y));
      ctx.lineTo(w - rx, yy(y));
      ctx.stroke();
      ctx.fillStyle = '#516661';
      ctx.textAlign = 'right';
      ctx.fillText(Number(y.toPrecision(4)).toString(), lx - 7, yy(y) + 3);
    }
    const discrete = ['repeat','validation pass','return pair'].includes(plot.x_unit);
    const ticks = discrete ? [...new Set(plot.series.flatMap(s=>s.x))].filter(Number.isInteger).sort((a,b)=>a-b)
      : [0,1,2,3,4].map(j=>xmin+(xmax-xmin)*j/4);
    for (let j=0; j<ticks.length; j++) {
      ctx.textAlign = j===0 ? 'left' : j===ticks.length-1 ? 'right' : 'center';
      ctx.fillText(Number(ticks[j].toPrecision(4)).toString(),xx(ticks[j]),h-15);
    }
    const labels = c.previousElementSibling.children;
    for (const [n, s] of (plot.series || []).entries()) {
      ctx.lineWidth = 2;
      ctx.strokeStyle = getComputedStyle(labels[n]).color;
      ctx.setLineDash(s.dash || []);
      ctx.beginPath();
      let connected = false;
      for (let j = 0; j < s.x.length; j++) {
        if (!Number.isFinite(s.x[j]) || !Number.isFinite(s.y[j])) {
          connected = false;
          continue;
        }
        const x = xx(s.x[j]),
          y = yy(s.y[j]);
        if (s.points_only) continue;
        if (connected) ctx.lineTo(x, y);
        else {
          ctx.moveTo(x, y);
          connected = true;
        }
      }
      ctx.stroke();
      ctx.setLineDash([]);
      if (s.points_only || s.x.length <= 12) {
        ctx.fillStyle = ctx.strokeStyle;
        for (let j=0; j<s.x.length; j++) {
          if (!Number.isFinite(s.x[j]) || !Number.isFinite(s.y[j])) continue;
          ctx.beginPath(); ctx.arc(xx(s.x[j]), yy(s.y[j]), s.points_only ? 1.5 : 3, 0, Math.PI*2); ctx.fill();
        }
      }
    }
    ctx.fillStyle = '#516661';
    ctx.textAlign = 'center';
    ctx.fillText('X · ' + (plot.x_unit || '') + '     Y · ' + (plot.y_unit || ''), w / 2, h - 1);
  }
}
function download(contents, name, type) {
  const url = URL.createObjectURL(new Blob([contents], { type }));
  const a = document.createElement('a');
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
async function listPorts() {
  try {
    const r = await api('ports'),
      selected = $('port').value;
    $('port').replaceChildren(new Option('Select a port', ''));
    for (const p of r.ports) $('port').append(new Option(p, p));
    if (r.ports.includes(selected)) $('port').value = selected;
    else if (r.ports.length === 1) $('port').value = r.ports[0];
  } catch (e) {
    if (e instanceof StudioConnectionError) showConnectionStatus('Reconnecting to Studio. Waiting for live status.');
    else notice(e.message);
  }
}
for (const btn of document.querySelectorAll('.nav')) btn.onclick = () => tab(btn.dataset.tab);
$('cal-devices').onclick = () => tab('devices');
$('demo').onclick = () => action('demo');
$('refresh').onclick = listPorts;
$('file').onchange = async (e) => {
  const file = e.target.files[0];
  if (file) {
    if (file.size > 6 * 1024 * 1024) {
      notice('Choose a CSV smaller than 6 MiB.');
    } else await action('import', { name: file.name, csv: await file.text() });
  }
  e.target.value = '';
};
$('export').onclick = async () => {
  try {
    download((await api('export')).csv, 'shaft-capture.csv', 'text/csv');
  } catch (e) {
    notice(e.message);
  }
};
$('record-charts').onclick=async()=>{
  if ($('record-charts').disabled || chartRecordingPending) return;
  const r=state.chart_recording || {}, stop=r.state==='recording';
  chartRecordingPending=true;renderChartRecording();
  try {
    await api(stop?'chart_recording_stop':'chart_recording_start',stop?{name:r.name}:{});
    notice('');
  } catch(error) { notice(error.message); }
  finally { chartRecordingPending=false;await refresh(); }
};
$('download-chart-recording').onclick=async()=>{
  const r=state.chart_recording;
  if (!r?.name || $('download-chart-recording').disabled) return;
  try {
    const response=await fetch('/recordings/'+encodeURIComponent(r.name),{headers:{'X-Studio-Key':key}});
    if (!response.ok) throw Error((await response.json()).error || 'Recording download failed.');
    download(await response.blob(),r.name,'application/x-ndjson');
  } catch(error) { notice(error.message); }
};
$('connect').onsubmit = (e) => {
  e.preventDefault();
  return state.port
    ? action('disconnect')
    : action('connect', {
        port: $('port').value,
        baud: Number($('baud').value),
        id: Number($('node').value)
      });
};
$('scan').onsubmit = (e) => {
  e.preventDefault();
  return action('scan', { first: Number($('first').value), last: Number($('last').value) });
};
$('change-id').onsubmit = async (e) => {
  e.preventDefault();
  $('bus-id-result').textContent = '';
  const result = await action('servo_id_set', {id: state.selected, new_id: Number($('new-bus-id').value), isolated:$('id-isolated').checked});
  if (result) {
    $('new-bus-id').value = '';
    $('id-isolated').checked = false;
    $('bus-id-result').textContent = 'ID ' + result.previous_id + ' changed to ' + result.id +
      (result.persistence==='ram_until_explicit_save'?'. Applied in RAM; explicit profile save required.':'. EEPROM locked.');
  }
};
async function readProfile() {
  const id = state.selected;
  const result = await api('profile_read', { id });
  if (state.selected !== id) throw Error('Selection changed during the read.');
  report = result;
  render();
}
$('profile-read').onclick = async () => {
  try {
    await readProfile();
    notice('');
  } catch (e) {
    notice(e.message);
  }
};
$('profile-save').onclick = () => {
  if (report) {
    download(
      JSON.stringify(report, null, 2) + '\n',
      'servo-' + report.id + '-generation-' + report.generation + '.json',
      'application/json'
    );
    savedGeneration = report.generation;
    render();
  }
};
$('profile-file').onchange = async (e) => {
  try {
    const f = e.target.files[0];
    if (!f) return;
    if (f.size > 20000) throw Error('Choose a Studio profile archive.');
    const data = JSON.parse(await f.text());
    if (!report) await readProfile();
    if (data.uid !== report.uid || !/^(?:01[0-9a-f]{526}|02[0-9a-f]{542}|03[0-9a-f]{846}|04[0-9a-f]{890})$/i.test(data.payload_hex) ||
        !Number.isInteger(data.crc32))
      throw Error('The profile does not match this device or payload format.');
    candidate = data;
    $('archive-format').value = 'original';
    notice('');
    render();
  } catch (err) {
    candidate = null;
    notice(err.message);
  } finally {
    e.target.value = '';
  }
};
async function changeProfile(kind) {
  try {
    if (!report) return;
    const args = { id: report.id, uid: report.uid, expected_generation: report.generation };
    if (kind === 'apply') {
      if (!candidate) return;
      args.payload_hex = candidate.payload_hex;
      args.archive_crc32 = candidate.crc32;
      if ($('archive-format').value !== 'original') args.target_schema = Number($('archive-format').value);
    }
    await api('profile_' + kind, args);
    await readProfile();
    candidate = null;
    notice('');
    await refresh();
  } catch (e) {
    notice(e.message);
  }
}
$('profile-apply').onclick = () => changeProfile('apply');
$('archive-format').onchange = render;
$('profile-rollback').onclick = () => changeProfile('rollback');
$('tune-form').onsubmit = async (e) => {
  e.preventDefault();
  if (!report) return;
  const bytes = report.payload_hex.match(/../g).map((x) => parseInt(x, 16));
  if (ControllerSettings.section() !== 'precision') bytes[1] = Number($('tune-mode').value);
  if (ControllerSettings.section() === 'dual') [bytes[2], bytes[3], bytes[4], bytes[5], bytes[6]] = [
    'position',
    'kp',
    'ki',
    'limit',
    'map'
  ].map((k, i) => Number($('tune-' + k).value) / (i === 3 ? 10 : 1));
  if (ControllerSettings.section() === 'precision' && report.precision_mask) {
    const val = (key) => Number($('tune-' + key).value);
    if ((report.precision_mask & 128) && val('planner') && bytes[0]<4) {
      bytes.push(...Array(446-bytes.length).fill(0));
      bytes[0]=4;
    }
    let flags = val('bias') | (val('ff') << 1);
    if (bytes[0] >= 3) flags |= (val('output-model') << 2) | (val('drive-model') << 3);
    if (bytes[0] === 4)
      flags |= (val('observer') << 4) | (val('trajectory') << 5) | (val('backlash') << 6) | (val('planner') << 7);
    flags &= report.precision_mask;
    const tail = [val('bias-limit'), val('bias-rate'), val('ff-positive') * 64, val('ff-negative') * 64, val('ff-limit')];
    if (bytes[0] >= 2 || flags || tail.some((n) => n !== 0)) {
      if (bytes[0] === 1) {
        bytes.push(...Array(8).fill(0));
        bytes[0] = 2;
      }
      bytes[7] = flags;
      bytes.splice(264, 5, ...tail);
    }
  }
  await action('profile_apply', {
    id: report.id,
    uid: report.uid,
    expected_generation: report.generation,
    payload_hex: bytes.map((n) => n.toString(16).padStart(2, '0')).join('')
  });
  ControllerSettings.invalidate();
};
$('read-registers').onclick = readRegisters;
$('archive-form').onsubmit = async (e) => {
  e.preventDefault();
  const run_id = $('archive-run').value;
  if (!run_id) return;
  CalibrationGuide.inspectArchive(run_id);
  const args = {run_id};
  if (state.analysis?.archive?.run_id === run_id && !$('archive-duty-label').hidden)
    args.pwm_level = Number($('archive-duty').value);
  if (state.analysis?.archive?.run_id === run_id && !$('archive-segment-label').hidden &&
      args.pwm_level === state.analysis?.summary?.selected_pwm) args.segment=Number($('archive-segment').value);
  await action('archive_open', args);
};
$('archive-run').onchange = () => {
  $('archive-duty-label').hidden = $('archive-run').value !== state.analysis?.archive?.run_id || !state.analysis?.pwm_levels?.length;
  $('archive-segment-label').hidden = $('archive-run').value !== state.analysis?.archive?.run_id || !state.analysis?.segments?.length;
  $('archive-form').requestSubmit();
};
$('archive-duty').onchange = () => $('archive-form').requestSubmit();
$('archive-segment').onchange = () => $('archive-form').requestSubmit();
$('stop-run').onclick = () => action('calibration_stop', { id: state.selected });
$('analysis-method').onchange = () => {
  $('optical-index-label').hidden = $('analysis-method').value !== 'optical';
};
$('joint-read').onclick = () => action('joint_status', { id: state.selected });
$('joint-reset').onclick = () => action('joint_reset', { id: state.selected });
$('joint-role').onchange = () => {
  const angle = $('joint-role').value.startsWith('reference_');
  $('joint-angle-label').hidden = !angle;
  $('joint-angle').required = angle;
};
$('joint-reference').onsubmit = (e) => {
  e.preventDefault();
  const role = $('joint-role').value;
  const args = { id: state.selected, role, supported_load: $('joint-support').checked };
  if (role.startsWith('reference_')) args.angle_deg = Number($('joint-angle').value);
  action('joint_capture', args);
};
$('joint-settings').onsubmit = (e) => {
  e.preventDefault();
  action('joint_save', {
    id: state.selected,
    name: $('joint-name').value,
    payload_kg: Number($('joint-payload').value),
    margin_counts: Number($('joint-margin').value)
  });
};
$('analysis-demo').onclick = () => action('analysis_demo', { method: $('analysis-method').value });
$('save-analysis').onclick = () =>
  download(
    JSON.stringify(state.analysis, null, 2) + '\n',
    'analysis-' + state.analysis.run_id + '.json',
    'application/json'
  );
$('analysis-form').onsubmit = async (e) => {
  e.preventDefault();
  try {
    const files = Array.from($('analysis-files').files);
    if (files.reduce((n, f) => n + f.size, 0) > 6 * 1024 * 1024)
      throw Error('Choose recordings totalling at most 6 MiB.');
    const options =
      $('analysis-method').value === 'optical'
        ? { constant_speed_start: Number($('optical-index').value) }
        : {};
    await action('analysis_import', {
      method: $('analysis-method').value,
      files: await Promise.all(files.map(async (f) => ({ name: f.name, csv: await f.text() }))),
      options
    });
  } catch (err) {
    notice(err.message);
  }
};
async function encoded(file) {
  if (!file || file.size > 4 * 1024 * 1024) throw Error('Select a firmware image smaller than 4 MiB.');
  const data = new Uint8Array(await file.arrayBuffer());
  let text = '';
  for (let i = 0; i < data.length; i += 4096) text += String.fromCharCode(...data.slice(i, i + 4096));
  return btoa(text);
}
$('flash-form').onsubmit = async (e) => {
  e.preventDefault();
  try {
    const args = {
      id: state.selected,
      board: $('flash-board').value,
      physically_isolated: $('isolated').checked,
      sha256: $('flash-sha').value.trim().toLowerCase(),
      build_id: $('flash-build').value.trim().toLowerCase(),
      image_base64: await encoded($('flash-file').files[0])
    };
    if (report) {
      args.archived_generation = report.generation;
      args.archived_crc32 = report.crc32;
    }
    await action('servo_update', args);
  } catch (err) {
    notice(err.message);
  }
};
$('adapter-info').onclick = async () => {
  try {
    adapter = await api('adapter_info');
    $('adapter-status').textContent = JSON.stringify(adapter);
    render();
  } catch (e) {
    adapter = null;
    notice(e.message);
  }
};
$('adapter-form').onsubmit = async (e) => {
  e.preventDefault();
  try {
    const args = {
      id: state.selected,
      target: 'usb-ttl-v1',
      sha256: $('adapter-sha').value.trim().toLowerCase(),
      version: $('adapter-version').value.trim(),
      image_base64: await encoded($('adapter-file').files[0])
    };
    await action('adapter_update', args);
  } catch (err) {
    notice(err.message);
  }
};
async function tick() {
  if (busy) return;
  busy = true;
  try {
    await refresh();
  } catch (e) {
    notice(e.message);
  } finally {
    busy = false;
  }
}
window.addEventListener('resize', () => {
  if (state) render();
});
if (key) {
  listPorts();
  async function pollWorkspace() {
    await tick();
    const live = !document.hidden && state?.calibration?.state === 'running';
    setTimeout(pollWorkspace, live ? 250 : 750);
  }
  pollWorkspace();
} else notice('Open this workspace using the STS Studio launcher.');
