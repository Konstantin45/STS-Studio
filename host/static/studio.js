'use strict';
const $ = (id) => document.getElementById(id);
const key = location.hash.slice(1) || sessionStorage.getItem('sts-key') || '';
if (location.hash) {
  sessionStorage.setItem('sts-key', key);
  history.replaceState(null, '', location.pathname);
}
let state,
  paused = false,
  busy = false,
  hover = null,
  frozen = null,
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
function notice(message) {
  $('notification').textContent = message;
  $('notification').hidden = !message;
}
async function api(command, args = {}) {
  const res = await fetch('/api', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json', 'X-Studio-Key': key },
    body: JSON.stringify({ command, arguments: args })
  });
  const data = await res.json();
  if (!res.ok) throw Error(data.error || res.statusText);
  return data;
}
async function refresh() {
  state = await api('state');
  render();
}
async function action(command, args = {}) {
  try {
    await api(command, args);
    paused = false;
    hover = null;
    frozen = null;
    notice('');
    await refresh();
  } catch (e) {
    notice(e.message);
  }
}
function showTab(name) {
  for (const panel of document.querySelectorAll('.pane')) panel.hidden = panel.id !== name;
  for (const btn of document.querySelectorAll('.nav')) {
    btn.classList.toggle('active', btn.dataset.tab === name);
    if (btn.dataset.tab === name) btn.setAttribute('aria-current', 'page');
    else btn.removeAttribute('aria-current');
  }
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
function graph(canvas, points, k, color) {
  if (!canvas.clientWidth) return;
  const width = canvas.clientWidth,
    height = canvas.clientHeight,
    dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const c = canvas.getContext('2d');
  c.scale(dpr, dpr);
  const lx = width < 490 ? 64 : 81,
    rx = 14,
    top = 10,
    bottom = 21,
    w = width - lx - rx,
    h = height - top - bottom;
  const times = points.flatMap((p) => [p[0], p[2]]),
    vals = points.map((p) => p[k + 1]);
  const x0 = times.length ? Math.min(...times) : 0,
    x1 = times.length ? Math.max(...times) : 1;
  let y0 = vals.length ? Math.min(...vals) : 0,
    y1 = vals.length ? Math.max(...vals) : 1;
  const pad = Math.max((y1 - y0) * 0.12, 0.035);
  y0 -= pad;
  y1 += pad;
  const x = (t) => lx + ((t - x0) / (x1 - x0 || 1)) * w,
    y = (v) => top + ((y1 - v) / (y1 - y0)) * h;
  c.font = '10px Consolas, monospace';
  c.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const a = top + (h * i) / 4;
    c.strokeStyle = '#e2e8e3';
    c.beginPath();
    c.moveTo(lx, a + 0.5);
    c.lineTo(width - rx, a + 0.5);
    c.stroke();
    c.fillStyle = '#516661';
    c.textAlign = 'right';
    c.fillText(vals.length ? fmt(y1 - (i * (y1 - y0)) / 4, y1 - y0 < 2 ? 2 : 1) : '—', lx - 7, a + 3);
  }
  const divisions = width < 500 ? 4 : 7;
  for (let i = 0; i <= divisions; i++) {
    const t = x0 + ((x1 - x0) * i) / divisions,
      a = lx + (i * w) / divisions;
    c.strokeStyle = '#e2e8e3';
    c.beginPath();
    c.moveTo(a + 0.5, top);
    c.lineTo(a + 0.5, top + h);
    c.stroke();
    c.textAlign = i === divisions ? 'right' : i === 0 ? 'left' : 'center';
    c.fillText(fmt(t, 2), a, height - 5);
  }
  if (!points.length) {
    c.fillStyle = '#54645f';
    c.textAlign = 'center';
    c.fillText('No timed samples', lx + w / 2, top + h / 2);
    return;
  }
  c.strokeStyle = color;
  c.lineWidth = 1.8;
  c.beginPath();
  for (let i = 0; i < points.length; i++) {
    const p = points[i],
      xx = x(p[k]),
      yy = y(p[k + 1]);
    if (!i || p[4] !== points[i - 1][4] || (k === 2 && Math.abs(p[3] - points[i - 1][3]) > 180))
      c.moveTo(xx, yy);
    else c.lineTo(xx, yy);
  }
  c.stroke();
  if (hover !== null) {
    const p = points[Math.min(points.length - 1, Math.max(0, hover))];
    c.setLineDash([3, 4]);
    c.strokeStyle = '#72877b';
    c.lineWidth = 1;
    c.beginPath();
    c.moveTo(x(p[k]), top);
    c.lineTo(x(p[k]), top + h);
    c.stroke();
    c.setLineDash([]);
    c.beginPath();
    c.arc(x(p[k]), y(p[k + 1]), 3.5, 0, 2 * Math.PI);
    c.fillStyle = color;
    c.fill();
  }
}
function render() {
  if (state.view && $(state.view).hidden) showTab(state.view);
  const live = state.source === 'live',
    t = paused && frozen ? frozen : state.trace,
    points = t.points,
    p = points.at(-1);
  const names = {
    demo: 'Recorded demo',
    file: 'Imported recording',
    capture: 'Disconnected capture',
    empty: 'Offline',
    live: 'Live port'
  };
  $('source').textContent = names[state.source] + (live ? ' · ' + state.port : '');
  $('source').classList.toggle('live', live);
  $('trace-name').textContent =
    (state.name || 'No recording loaded') +
    (live && state.selected !== null ? ' · ID ' + state.selected : '');
  $('motor').textContent = p ? fmt(p[1], 1) + '°' : '—';
  $('output').textContent = p ? fmt(p[3], 2) + '°' : '—';
  $('duration').textContent = t.count ? fmt(t.seconds, 2) + ' s' : '—';
  $('samples').textContent =
    fmt(t.count, 0) +
    ' samples' +
    (t.retained < t.count ? ' · latest ' + fmt(t.retained, 0) + ' retained' : '');
  $('clock').textContent = 'Device time (s)' + (t.breaks ? ' · ' + t.breaks + ' discontinuities' : '');
  $('pause').disabled = !live || !t.count;
  $('pause').textContent = paused ? 'Resume view' : 'Pause view';
  $('export').disabled = !t.count;
  graph($('motor-chart'), points, 0, '#078571');
  graph($('output-chart'), points, 2, '#b95625');
  const h = hover === null ? null : points[Math.min(hover, points.length - 1)];
  $('cursor').textContent = h
    ? 'Motor ' +
      fmt(h[0], 4) +
      ' s · ' +
      fmt(h[1], 2) +
      '°   Output ' +
      fmt(h[2], 4) +
      ' s · ' +
      fmt(h[3], 2) +
      '°'
    : 'Hover to inspect a sample';
  $('connection').textContent = live ? 'Disconnect' : 'Connect';
  $('port').required = !live;
  $('port').disabled = live;
  $('baud').disabled = live;
  $('node').disabled = live;
  $('scan-button').disabled = !live || Boolean(state.scanning);
  $('port-state').textContent =
    state.error ||
    (live
      ? state.port +
        ' · ' +
        fmt(state.baud, 0) +
        ' bit/s' +
        (state.scanning
          ? ' · ' + state.scanning + ' addresses remaining'
          : state.devices.length
            ? ''
            : ' · No reply at the queried addresses')
      : 'Disconnected');
  $('inventory').replaceChildren();
  for (const d of state.devices) {
    const b = document.createElement('button');
    b.className = 'device-btn ' + (state.selected === d.id ? 'primary' : 'outline');
    b.textContent = 'ID ' + d.id + ' · Model ' + d.model;
    b.onclick = () => action('select', { id: d.id });
    $('inventory').append(b);
  }
  const d = state.devices.find((d) => d.id === state.selected),
    nk = d ? state.port + ':' + d.id + ':' + d.uid : '';
  if (deviceKey !== nk) {
    report = null;
    candidate = null;
    savedGeneration = null;
    adapter = null;
    registerKey = '';
    deviceKey = nk;
  }
  if (state.profile && state.profile.id === d?.id) report = state.profile;
  const extra = Object.entries(state.details).map(([k, v]) => [k.replaceAll('_', ' '), v]);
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
  const motion = Boolean(d && d.caps & 16);
  const trials = Boolean(d && d.caps & 32);
  const mounted = $('fixture').value === 'mounted';
  for (const option of $('stage').options) {
    option.disabled = (mounted && option.value !== 'returns') ||
      (Boolean(d) && !trials && ['sequence', 'rotor'].includes(option.value));
  }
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
    $('archive-format').querySelector('[value="2"]').disabled = report?.max_profile_schema !== 2;
    $('profile-apply').disabled = active || maintenance || !(report && candidate && candidate.uid === d?.uid) ||
      targetSchema > report?.max_profile_schema;
    $('profile-rollback').disabled = active || maintenance || !(
      report &&
      report.previous_generation != null &&
      report.previous_generation !== 0
    );
    $('profile-pending').textContent = candidate && targetSchema > report?.max_profile_schema
      ? 'This firmware supports schema 1. Choose that format to restore the base settings and rotor map.'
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
  $('tuning-box').hidden = !(capable && report);
  $('tune-form').querySelector('button').disabled = active || maintenance;
  const precisionMask = report?.precision_mask || 0;
  $('precision-box').hidden = !precisionMask;
  $('precision-box').disabled = !precisionMask;
  $('precision-position').hidden = !(precisionMask & 1);
  $('precision-velocity').hidden = !(precisionMask & 2);
  if (precisionMask) {
    const status = report.precision_status;
    const running = (bit) => status.active_flags & bit ? 'Regulating' : status.configured_flags & bit ? 'Configured, inactive' : 'Off';
    fields($('precision-status'), status ? [
      ...(precisionMask & 1 ? [['Motor position', running(1)], ['Output bias', status.bias_counts + ' counts'],
        ['Rotor minus output', status.rotor_delta_ticks + ' motor ticks']] : []),
      ...(precisionMask & 2 ? [['Velocity feedforward', running(2)], ['Applied feedforward', status.feedforward_pwm + ' PWM']] : []),
      ['Output tracking error', status.tracking_error_counts + ' counts'],
      ['PWM saturation', status.saturated ? 'Yes' : 'No'],
      ['Motor updates at last read', status.motor_updates]
    ] : [['Operating status', report.precision_error || 'Unavailable']]);
  }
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
        'ff-limit': p.feedforward_limit_pwm || 0
      }))
        $('tune-' + key).value = value;
    }
  }
  const registers = state.registers,
    allow = Boolean(d && d.model === '9.3' && !active && !maintenance && !state.scanning);
  $('control-state').textContent = d
    ? 'Servo ID ' +
      d.id +
      (registers
        ? ' · Last read ' +
          fmt((registers.position * 360) / 4096, 2) +
          '° · Torque ' +
          (registers.torque ? 'enabled' : 'released')
        : ' · Read the control table to inspect its state.')
    : 'Select an STS3215 in Devices.';
  $('release').disabled = !allow;
  $('hold').disabled = !allow || Boolean(registers?.torque);
  $('move').disabled = !allow || registers?.torque !== 1;
  $('read-registers').disabled = !allow;
  const raw = registers?.raw_hex || '';
  if (registerKey !== nk + raw) {
    registerKey = nk + raw;
    const table = $('register-table').tBodies[0];
    table.replaceChildren();
    for (const field of registers?.rows || []) {
      const row = table.insertRow();
      for (const value of [field.address, field.name, field.value, field.persistence])
        row.insertCell().textContent = value;
      const cell = row.insertCell();
      if (field.bounds.length) {
        const input = document.createElement('input');
        input.type = 'number';
        input.value = field.value;
        input.min = field.bounds[0];
        input.max = field.bounds[1];
        input.setAttribute('aria-label', 'New ' + field.name);
        const btn = document.createElement('button');
        btn.textContent = 'Save';
        btn.className = 'outline';
        btn.onclick = async () => {
          if (input.reportValidity())
            await action('register_set', {
              id: state.selected,
              address: field.address,
              value: Number(input.value),
              expected: field.value
            });
        };
        cell.append(input, btn);
      } else cell.textContent = 'Read only';
    }
    $('hex').textContent = raw.match(/.{2}/g)?.join(' ') || '';
    $('raw-registers').hidden = !raw;
    if (registers && !$('goal').value) $('goal').value = ((registers.position * 360) / 4096).toFixed(3);
  }
  $('reg-state').textContent = registers
    ? 'ID ' +
      registers.id +
      ' · ' +
      raw.length / 2 +
      ' bytes · EEPROM ' +
      (registers.lock ? 'locked' : 'unlocked')
    : 'Read the selected servo to inspect settings.';
  const canCal = Boolean(
    motion &&
      capable &&
      d.timed === 2 &&
      d.motor === 1 &&
      d.output === 2 &&
      d.board === 1 &&
      cal.state !== 'unavailable' &&
      !maintenance
  );
  const stageAvailable = !$('stage').selectedOptions[0]?.disabled;
  $('calibrate').disabled = !canCal || !stageAvailable || active || Boolean(state.scanning);
  $('stage').disabled = $('fixture').disabled = $('radius').disabled = active || maintenance;
  $('stop-run').disabled = !active;
  const progress = Math.max(
    0,
    Math.min(1, Number(cal.progress) || (Number(cal.step) || 0) / (Number(cal.total) || 1))
  );
  $('cal-progress').value = progress;
  $('cal-progress').hidden = !cal.run_id;
  $('run-state').textContent =
    [cal.run_id ? 'ID ' + cal.id : null, cal.phase, cal.message].filter(Boolean).join(' · ') ||
    (!canCal
      ? 'Requires firmware with device-timed calibration commands.'
      : !stageAvailable ? 'Choose a stage supported by this servo and fixture.'
      : 'Ready to start from the current position.');
  fields(
    $('run-metrics'),
    Object.entries(cal.metrics || {}).map(([k, v]) => [
      k.replaceAll('_', ' '),
      k === 'motor_model' && v?.status === 'rejected' ? 'Rejected. ' + v.reason :
        typeof v === 'object' ? JSON.stringify(v) : v
    ])
  );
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
  $('travel-description').textContent =
    'From current position: ±' +
    fmt((Number($('radius').value || 0) * 360) / 4096, 2) +
    '° of output travel. Return repeatability target: 0.05°.';
  renderAnalysis(state.analysis || {});
}
function renderAnalysis(a) {
  $('analysis-status').textContent = a.error || a.message || [a.method, a.state].filter(Boolean).join(' · ');
  $('save-analysis').hidden = a.state !== 'completed';
  const k = JSON.stringify([a.run_id, a.state, a.method]);
  if (k !== analysisKey) {
    analysisKey = k;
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
    $('analysis-plots').replaceChildren();
    for (const plot of a.plots || []) {
      const section = document.createElement('section'),
        h = document.createElement('h4'),
        p = document.createElement('p'),
        c = document.createElement('canvas');
      h.textContent = plot.title;
      p.className = 'plot-legend';
      for (const [n, s] of (plot.series || []).entries()) {
        const label = document.createElement('span');
        label.className = 'trace-' + (n % 4);
        label.textContent = s.name;
        p.append(label);
      }
      c.setAttribute('aria-label', plot.title);
      c.setAttribute('role', 'img');
      section.append(h, p, c);
      $('analysis-plots').append(section);
    }
  }
  if ($('calibration').hidden) return;
  for (const [i, plot] of (a.plots || []).entries()) {
    const c = $('analysis-plots').querySelectorAll('canvas')[i];
    if (!c) continue;
    const ctx = c.getContext('2d'),
      w = c.clientWidth,
      h = 178,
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
    const lx = 69,
      rx = 12,
      top = 9,
      bm = 30,
      xx = (v) => lx + ((v - xmin) / (xmax - xmin || 1)) * (w - lx - rx),
      yy = (v) => h - bm - ((v - ymin) / (ymax - ymin || 1)) * (h - top - bm);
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
      ctx.textAlign = j === 4 ? 'right' : 'left';
      ctx.fillText(Number(x.toPrecision(4)).toString(), xx(x), h - 15);
    }
    const colors = ['#078571', '#b95625', '#3d54a1', '#8c418c'];
    for (const [n, s] of (plot.series || []).entries()) {
      ctx.lineWidth = 1.9;
      ctx.strokeStyle = colors[n % colors.length];
      ctx.setLineDash(n % 2 ? [6, 3] : []);
      ctx.beginPath();
      let connected = false;
      for (let j = 0; j < s.x.length; j++) {
        if (!Number.isFinite(s.x[j]) || !Number.isFinite(s.y[j])) {
          connected = false;
          continue;
        }
        const x = xx(s.x[j]),
          y = yy(s.y[j]);
        if (connected) ctx.lineTo(x, y);
        else {
          ctx.moveTo(x, y);
          connected = true;
        }
      }
      ctx.stroke();
    }
    ctx.setLineDash([]);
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
    notice(e.message);
  }
}
for (const btn of document.querySelectorAll('.nav')) btn.onclick = () => tab(btn.dataset.tab);
$('inspect').onclick = $('cal-devices').onclick = () => tab('devices');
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
$('pause').onclick = () => {
  paused = !paused;
  frozen = paused ? state.trace : null;
  render();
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
    if (data.uid !== report.uid || !/^(?:01[0-9a-f]{526}|02[0-9a-f]{542})$/i.test(data.payload_hex) ||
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
  [bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6]] = [
    'mode',
    'position',
    'kp',
    'ki',
    'limit',
    'map'
  ].map((k, i) => Number($('tune-' + k).value) / (i === 4 ? 10 : 1));
  if (report.precision_mask) {
    const val = (key) => Number($('tune-' + key).value);
    const flags = (val('bias') | (val('ff') << 1)) & report.precision_mask;
    const tail = [val('bias-limit'), val('bias-rate'), val('ff-positive') * 64, val('ff-negative') * 64, val('ff-limit')];
    if (bytes[0] === 2 || flags || tail.some((n) => n !== 0)) {
      if (bytes[0] === 1) bytes.push(...Array(8).fill(0));
      bytes[0] = 2;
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
};
$('read-registers').onclick = () => action('registers', { id: state.selected });
$('hold').onclick = () => action('hold', { id: state.selected, speed: Number($('speed').value) });
$('release').onclick = () => action('release', { id: state.selected });
$('motion').onsubmit = (e) => {
  e.preventDefault();
  action('move', {
    id: state.selected,
    position: Math.round((Number($('goal').value) * 4096) / 360),
    speed: Number($('speed').value)
  });
};
$('view-live').onclick = () => tab('monitor');
$('radius').oninput = () => state && render();
$('fixture').onchange = () => {
  const mounted = $('fixture').value === 'mounted';
  for (const opt of $('stage').options) opt.disabled = mounted && opt.value !== 'returns';
  if (mounted) $('stage').value = 'returns';
  $('load-label').hidden = !mounted;
  $('load-supported').required = mounted;
};
$('cal-run').onsubmit = (e) => {
  e.preventDefault();
  action('calibrate', {
    id: state.selected,
    stage: $('stage').value,
    fixture: $('fixture').value,
    supported_load: $('load-supported').checked,
    radius_counts: Number($('radius').value),
    request_id: crypto.randomUUID()
  });
};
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
for (const id of ['motor-chart', 'output-chart']) {
  const el = $(id);
  el.onpointermove = (e) => {
    if (!state) return;
    const pts = (paused && frozen ? frozen : state.trace).points;
    if (!pts.length) return;
    const r = el.getBoundingClientRect(),
      lx = r.width < 490 ? 64 : 81;
    const f = Math.min(1, Math.max(0, (e.clientX - r.left - lx) / (r.width - lx - 14)));
    const k = id === 'motor-chart' ? 0 : 2,
      t = pts[0][k] + (pts.at(-1)[k] - pts[0][k]) * f;
    let nearest = 0;
    for (let i = 1; i < pts.length; i++)
      if (Math.abs(pts[i][k] - t) < Math.abs(pts[nearest][k] - t)) nearest = i;
    hover = nearest;
    render();
  };
  el.onpointerleave = () => {
    hover = null;
    if (state) render();
  };
}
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
  tick();
  setInterval(tick, 750);
} else notice('Open this workspace using the STS Studio launcher.');
