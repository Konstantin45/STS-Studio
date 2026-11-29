'use strict';
const CalibrationGuide = (() => {
  const el = id => document.getElementById(id);
  let available = false, preparation = null, submitting = false;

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
    const gains = metrics.controller_tuning;
    if (gains) {
      const format = g => [g.position_gain, g.velocity_kp, g.velocity_ki].join(' / ');
      const values = gains.baseline_gains && gains.candidate_gains
        ? ' · position P / speed P / speed I: ' + format(gains.baseline_gains) + ' → ' + format(gains.candidate_gains)
        : '';
      lines.push('Controller tuning · ' + gains.state + values + '. ' + (gains.reason || ''));
    }
    for (const [key, label] of [['drive_compensation','Motor drive model'], ['output_correction','Output correction']]) {
      if (metrics[key]) lines.push(label + ' · ' + metrics[key].state + '. ' + (metrics[key].reason || ''));
    }
    for (const [direction, score] of Object.entries(metrics.output_correction?.scores || {})) {
      if (Number.isFinite(score.active_deg) && Number.isFinite(score.candidate_deg))
        lines.push(direction + ' · held-out RMS error ' + score.active_deg.toFixed(4) + '° → ' + score.candidate_deg.toFixed(4) + '°');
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
    el('advanced-tests').hidden = guided;
    el('guided-live').hidden = !guided;
    if (guided) {
      const steps = cal.steps || [];
      text('guided-phase', cal.phase === 'output_map' ? cal.message || 'Measuring output encoder correction' :
        steps.find(s => s.state === 'running')?.label || 'Automatic calibration');
      const timing = [];
      if (Number.isFinite(cal.elapsed_s)) timing.push(duration(cal.elapsed_s) + ' elapsed');
      if (Number.isFinite(cal.remaining_s)) timing.push('~' + duration(cal.remaining_s) + ' left');
      if (cal.max_minutes) timing.push(cal.max_minutes + ' min limit');
      text('guided-time', timing.join(' · '));
      drawSteps('guided-steps', steps, false);
      drawEncoders('guided-live-encoders', cal.encoder_health, cal.as5600);
      drawModels('guided-live-models', cal.metrics || cal);
    }
  }

  function renderResult(analysis, cal, uid) {
    const record = analysis.archive;
    const recent = cal.guided && (!uid || uid === cal.uid) && record?.run_id === cal.run_id;
    const result = analysis.guided ? analysis : recent ? cal : null;
    const panel = el('guided-result');
    panel.hidden = !result;
    if (!result) return;
    const outcome = record?.outcome || cal.state;
    const steps = result.steps || [];
    const rejected = steps.some(step => step.state === 'rejected');
    const headings = {stopped:'Calibration stopped', failed:'Calibration interrupted', rejected:'Calibration rejected'};
    text('guided-outcome', headings[outcome] || (rejected ? 'Finished with a rejected result' : 'Calibration complete'));
    const message = analysis.summary?.decision || result.message || '';
    const decision = result.profile_decision || result.metrics?.profile_decision || '';
    text('guided-decision', [message, decision && !message.includes(decision) ? decision : '']
      .filter(Boolean).join(' · '));
    drawModels('guided-result-models', result.metrics || result);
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
    el('guided-profile').hidden = !facts.length;
    drawEncoders('guided-result-encoders', result.encoder_health || result.metrics?.encoder_health,
      result.as5600 || result.metrics?.as5600);
    drawSteps('guided-final-steps', steps, true);
    el('guided-final-steps').parentElement.hidden = !steps.length;
  }

  function init() {
    const dialog = el('guided-dialog');
    el('guided-open').onclick = () => {
      if (!available || submitting || dialog.open) return;
      const device = state.devices.find(d => d.id === state.selected);
      const key = identity(state, device);
      if (!key) return;
      preparation = {id:device.id, uid:device.uid, key, request:crypto.randomUUID()};
      text('guided-target', 'Servo ID ' + device.id + ' · MT6701 motor encoder · AS5600 output encoder');
      el('guided-form').reset();
      el('guided-full-turn-label').hidden = !device.output_correction;
      el('guided-full-turn').disabled = !device.output_correction;
      el('guided-full-turn').checked = false;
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
      if (device.output_correction && el('guided-full-turn').checked) args.full_turn_output = true;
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
  return {render, renderResult, registerPlot};
})();
