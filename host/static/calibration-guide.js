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
      text('guided-phase', steps.find(s => s.state === 'running')?.label || 'Automatic calibration');
      const timing = [];
      if (Number.isFinite(cal.elapsed_s)) timing.push(duration(cal.elapsed_s) + ' elapsed');
      if (Number.isFinite(cal.remaining_s)) timing.push('~' + duration(cal.remaining_s) + ' left');
      if (cal.max_minutes) timing.push(cal.max_minutes + ' min limit');
      text('guided-time', timing.join(' · '));
      drawSteps('guided-steps', steps, false);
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
  return {render, renderResult};
})();
