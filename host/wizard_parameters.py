"""Recorded calibration numbers for display; never a source of control settings."""
import math
import struct


GAINS = ('position_gain', 'velocity_kp', 'velocity_ki')
FEATURES = {'observer': 16, 'trajectory_feedforward': 32, 'backlash': 64}


def profile_values(stage, encoded):
    from profile_transactions import validate, MODEL_FIELDS, OBSERVER_MODEL
    try:
        raw = bytes.fromhex(encoded)
        validate(raw)
    except (ValueError, TypeError):
        return {}
    if stage == 'controller':
        return dict(zip(GAINS, raw[2:5]))
    if stage == 'rotor':
        knots = struct.unpack_from('<256b', raw, 8)
        return dict(strength=raw[6], force=list(knots[::2]), friction=list(knots[1::2]))
    if stage == 'output_map' and raw[0] >= 3:
        return dict(enabled=bool(raw[7]&4), knots=list(struct.unpack_from('<128b', raw, 272)))
    if stage in FEATURES and raw[0] == 4:
        return dict(zip(MODEL_FIELDS, OBSERVER_MODEL.unpack_from(raw, 424)), enabled=bool(raw[7]&FEATURES[stage]))
    return {}


def comparison(stage, event):
    """Only the exact proposed/stored bytes in the completed checkpoint receipt."""
    return dict(calculated=profile_values(stage, event.get('proposed')),
                applied=profile_values(stage, event.get('stored')))


def hydrate(metrics, load):
    """Read display evidence for old archives without changing their outcomes."""
    metrics = dict(metrics)
    metrics['commissioning'] = dict(metrics.get('commissioning') or {})
    for key, event in list(metrics['commissioning'].items()):
        if (key not in ('controller','rotor','output',*FEATURES)
                or not isinstance(event, dict) or event.get('parameters') or type(event.get('accepted')) is not bool
                or any(type(event.get(field)) is not int for field in ('base_generation', 'generation'))):
            continue
        saved = load(key+'-comparison.json')
        if all(saved.get(field) == event.get(field) for field in ('base_generation', 'generation', 'accepted')):
            metrics['commissioning'][key] = dict(event, parameters=comparison('output_map' if key=='output' else key, saved))
    if not (metrics.get('motor_model') or {}).get('parameters'):
        model = load('motor-model.json')
        if model:
            metrics['motor_model'] = dict(metrics.get('motor_model') or {}, parameters=model_parameters(model))
    return metrics


def model_parameters(model):
    return {key: model[key] for key in ('continuous_a', 'continuous_b', 'friction', 'emf') if key in model}


def table(stage, metrics):
    rows = []
    event = (metrics.get('commissioning') or {}).get('output' if stage=='output_map' else stage, {})
    recorded = event.get('parameters', {})
    calculated, applied = recorded.get('calculated', {}), recorded.get('applied', {})
    def value(item):
        if type(item) is bool: return 'On' if item else 'Off'
        if type(item) in (int, float): return f'{item:.6g}' if math.isfinite(item) else 'Not recorded'
        return str(item) if item is not None else 'Not recorded'
    def add(label, before, after, unit, meaning):
        if before is not None or after is not None:
            rows.append([label, value(before), value(after), unit, meaning])
    def scaled(data, key, divisor=1):
        number = data.get(key)
        return number/divisor if type(number) in (int, float) and math.isfinite(number) else None
    def map_value(data, key, scale):
        numbers = data.get(key)
        if not isinstance(numbers, list) or not numbers or not all(type(n) is int for n in numbers): return None
        return f'{len(numbers)} coefficients; {min(numbers)/scale:g} to {max(numbers)/scale:g}'
    if stage == 'preflight':
        for key, label in (('guarded', 'Motion ceiling'), ('direct_pulse', 'Direct pulse ceiling')):
            add(label, None, scaled(metrics.get('effort_limits', {}), key, 10), '% PWM', 'Applied safety ceiling for this measurement.')
        add('Output zero', None, metrics.get('output_zero_counts'), 'output counts', 'Recorded native angle offset.')
    elif stage == 'encoders':
        for axis, sensor in (metrics.get('encoder_health') or {}).get('sensors', {}).items():
            add(sensor.get('name', axis.title())+' rest span', sensor.get('stationary_span_counts'),
                'Measurement only', axis+' encoder counts', 'Observed variation with torque released; not a filter setting.')
    elif stage == 'output_filter':
        sensor = metrics.get('as5600', {})
        conf, trial = sensor.get('active_conf'), sensor.get('trial_conf')
        add('Hysteresis', (trial>>2)&3 if type(trial) is int else None,
            (conf>>2)&3 if type(conf) is int else None, 'output counts', 'Output sensor hysteresis verified by register readback.')
    elif stage == 'range':
        limits = metrics.get('drive_range', {}).get('working_pwm', [])
        if isinstance(limits, (list, tuple)) and len(limits) == 2 and all(type(n) in (int,float) for n in limits):
            add('Working interval', f'{limits[0]/10:g}–{limits[1]/10:g}', 'Measurement only', '% PWM', 'Measured usable input interval for motor identification; not a saved gain.')
    elif stage == 'drive':
        model = metrics.get('motor_model', {}).get('parameters', {})
        for key, label, unit, meaning in (
            ('continuous_a', 'Damping', '1/s', 'Decay of motor speed without the modeled input.'),
            ('continuous_b', 'Input gain', 'output counts/s² per model PWM', 'Acceleration gain of the identified linearized drive.'),
            ('friction', 'Equivalent friction', 'model PWM units', 'Friction expressed in the identified linearized input units.'),
            ('emf', 'Back-EMF term', '1/(s · model PWM)', 'Additional speed damping per linearized input magnitude.')):
            if key in model: add(label, model[key], 'Host model', unit, meaning)
    elif stage == 'controller':
        tuning = metrics.get('controller_tuning', {})
        calculated = calculated or tuning.get('candidate_gains') or {}
        standing = metrics.get('controller_standing') or {}
        applied = applied or tuning.get('stored_gains') or (standing.get('gains') if standing.get('state')=='verified' else {}) or {}
        for key, label, unit, meaning in (
            ('position_gain', 'Position P', '1/s', 'Position error to requested speed.'),
            ('velocity_kp', 'Speed P', 'register units', '8 units equal 1 raw PWM per output count/s; speed damping.'),
            ('velocity_ki', 'Speed I', 'raw PWM/output count', 'Integral of the speed error; 1 raw PWM is 0.1% duty.')):
            add(label, calculated.get(key), applied.get(key), unit, meaning)
    elif stage in FEATURES:
        proposal = metrics.get(stage, {})
        calculated = calculated or proposal.get('parameters') or proposal.get('validation', {}).get('fit_parameters') or {}
        add('Feature enabled', calculated.get('enabled', True if proposal.get('parameters') else None), applied.get('enabled'), '', 'Whether this correction was stored after the comparison.')
        specs = [('decay_q4','Damping',16,'1/s','Identified speed decay.'),
                 ('input_gain_q4','Input gain',16,'output counts/s² per raw PWM','Identified acceleration gain; 1 raw PWM is 0.1% duty.'),
                 ('speed_limit_counts_s','Model speed limit',1,'output counts/s','Measured range where the model may act.'),
                 ('pwm_min','Minimum model drive',10,'% PWM','Lower measured operating bound.'),
                 ('pwm_max','Maximum model drive',10,'% PWM','Upper measured operating bound.')]
        if stage == 'observer':
            specs += [('kx_q15','Position correction',32768,'ratio','Observer position innovation gain.'),
                      ('kv_q8','Velocity correction',256,'1/s','Observer velocity innovation gain.'),
                      ('kd_q1','Disturbance correction',2,'1/s²','Observer disturbance innovation gain.')]
        elif stage == 'trajectory_feedforward':
            specs += [('feedforward_limit_pwm','Feedforward ceiling',10,'% PWM','Maximum modeled trajectory feedforward contribution.')]
        else:
            specs = [('slack_q8','Gear clearance',256,'output counts','Measured backlash between opposing loads.'),
                     ('force_threshold_pwm','Load threshold',10,'% PWM','Opposing effort needed to identify gear contact.'),
                     ('takeup_rate_counts_s','Take-up speed',1,'output counts/s','Maximum clearance correction rate.')]
        for key, label, scale, unit, meaning in specs:
            candidate, stored = scaled(calculated,key,scale), scaled(applied,key,scale)
            if applied.get('enabled') is False: stored = 'Off'
            add(label,candidate,stored,unit,meaning)
    elif stage == 'rotor':
        add('Map strength',calculated.get('strength'),applied.get('strength'),'%', 'Applied share of the rotor compensation table.')
        for key,label in (('force','Periodic force map'),('friction','Directional friction map')):
            add(label,map_value(calculated,key,10),map_value(applied,key,10),'% PWM','One coefficient per motor-phase knot; table values retain their measured sign.')
    elif stage == 'output_map':
        add('Correction enabled',calculated.get('enabled'),applied.get('enabled'),'','Whether the output correction table was stored enabled.')
        add('Angle correction map',map_value(calculated,'knots',4),map_value(applied,'knots',4),
            'output counts','Quarter-count knots interpolated around the output encoder; correction is subtracted from its angle.')
    elif stage == 'fixed_output':
        result=metrics.get('fixed_output') or {}
        add('Pulse duration', None, result.get('pulse_ms'), 'ms', 'Recorded duration of each clamped-output probe.')
        for block in result.get('levels', []):
            if type(block.get('pwm')) is int:
                samples=block.get('pairs_motor_counts', [])
                add(f"Probe at {block['pwm']/10:g}% PWM", ', '.join(value(n) for n in samples) if samples else None,
                    'Measurement only', 'motor encoder counts', 'Measured travel for each opposing pair; not a saved clearance correction.')
    elif stage == 'returns':
        result=metrics.get('returns', {})
        add('Worst return gap',result.get('worst_gap_deg'),'Assessment only','°','Difference between approaches to the same target.')
        hold=result.get('holding', {})
        add('Holding duration',scaled(hold,'duration_ms',1000),None,'s','Actual motor-clock observation duration.')
    elif stage == 'verify':
        readback=metrics.get('device_readback', {})
        add('Rotor map strength',None,readback.get('map_percent'),'%','Read back from the saved profile.')
        if type(readback.get('torque')) is int:
            add('Motor torque',None,'Released' if readback['torque']==0 else 'Enabled','','Actual final torque readback.')
    return dict(columns=['Parameter','Calculated','Applied / stored','Units','Meaning'], rows=rows,
                note='Values belong to this recorded test. A calculated candidate is not necessarily applied.') if rows else None
