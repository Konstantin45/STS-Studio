"""Display exact ServoProject profile receipts, without calculating control gains.

The schema-5 body is not a legacy STS gain/map format. Names below follow the
pinned source constructors. A Flash readback is not proof of RAM application.
"""
import hashlib
import json
import math

import servoproject_profile as codec


COLUMNS = ['Parameter', 'Proposed / calculated', 'Applied in RAM', 'Saved readback', 'Units', 'Meaning']
KINDS = ('calculated', 'applied', 'stored')
STAGES = {'drive', 'controller', 'observer', 'trajectory_feedforward', 'rotor',
          'output_map', 'backlash', 'verify'}


def record(stage, *, calculated=None, applied=None, stored=None, generator=None):
    """Called by the stage that obtained these bodies, never from live defaults."""
    if stage not in STAGES:
        raise ValueError('This stage does not produce ServoProject profile parameters.')
    result = dict(schema=codec.SCHEMA, upstream_revision=codec.REVISION, stage=stage)
    for key, body in zip(KINDS, (calculated, applied, stored)):
        if body is not None:
            body = bytes(body)
            codec.decode(body)
            result[key] = dict(body_hex=body.hex(), sha256=hashlib.sha256(body).hexdigest())
    if generator is not None:
        if (not isinstance(generator, dict) or stage not in ('drive', 'observer', 'trajectory_feedforward')
                or generator.get('upstream_revision') != codec.REVISION):
            raise ValueError('A matching source model generator artifact is required.')
        # Keep the source artifact: a first model stage does not yet have all
        # maps needed to assemble a complete device profile.
        payload = json.dumps(generator, sort_keys=True, separators=(',', ':'), allow_nan=False)
        result['generator'] = dict(artifact=json.loads(payload), sha256=hashlib.sha256(payload.encode()).hexdigest())
    return result


def record_transaction(stage, receipt):
    """Show sent values and any separately recorded readback; never infer it from ACKs.

    Store the result under metrics['servoproject_parameters'][stage] alongside
    the transaction receipt. The caller still owns the calibration outcome.
    """
    bodies=[bytes.fromhex(receipt[key]) for key in ('intended_profile_hex','stored_profile_hex') if key in receipt]
    if not bodies or 'intended_profile_hex' not in receipt:
        raise ValueError('Missing intended source model receipt.')
    if any(len(body) not in (codec.BODY_BYTES,codec.BODY_BYTES+48) for body in bodies):
        raise ValueError('Unsupported source model receipt size.')
    # Loaded setup is retained in the full receipt, not reinterpreted as model parameters.
    return record(stage, calculated=bodies[0][:codec.BODY_BYTES],
                  stored=bodies[1][:codec.BODY_BYTES] if len(bodies)>1 else None)


def _profile(entry):
    if not isinstance(entry, dict):
        return None
    try:
        body = bytes.fromhex(entry['body_hex'])
        if hashlib.sha256(body).hexdigest() != entry['sha256']:
            return None
        return codec.decode(body)
    except (KeyError, ValueError, TypeError, OverflowError):
        return None


def _generator(entry):
    if not isinstance(entry, dict): return None
    try:
        artifact = entry['artifact']
        if not isinstance(artifact, dict): return None
        payload = json.dumps(artifact, sort_keys=True, separators=(',', ':'), allow_nan=False)
        if (artifact.get('upstream_revision') != codec.REVISION
                or hashlib.sha256(payload.encode()).hexdigest() != entry['sha256']): return None
        return artifact
    except (KeyError, ValueError, TypeError):
        return None


def table(stage, evidence):
    """Only this stage's tagged receipts supply values; never fall back to v4."""
    report = dict(columns=COLUMNS, rows=[], sections=[],
                  note='Recorded ServoProject values. Saved readback does not imply that the running controller applied them.')
    if (not isinstance(evidence, dict) or evidence.get('schema') != codec.SCHEMA
            or evidence.get('upstream_revision') != codec.REVISION or evidence.get('stage') != stage):
        report['note'] = 'ServoProject parameters are unavailable: the recorded format or stage does not match.'
        return report
    profiles = [_profile(evidence.get(key)) for key in KINDS]
    generator = _generator(evidence.get('generator'))
    if generator and profiles[0] is None:
        plant = {}
        for original, name, shape in [('A', 'a', (3, 3)), ('B', 'b', (3, 1)),
                                      ('A_inverse', 'a_inverse', (3, 3)), ('observer_gain_polynomial', 'poly_k', (3, 7))]:
            matrix = generator.get(original)
            if (isinstance(matrix, list) and len(matrix) == shape[0]
                    and all(isinstance(row, list) and len(row) == shape[1] for row in matrix)):
                numbers = [n for row in matrix for n in row]
                if all(type(n) in (int, float) and math.isfinite(n) for n in numbers): plant[name] = numbers
        profiles[0] = dict(plant=plant)
        pwm = generator.get('linearization')
        if isinstance(pwm, list) and len(pwm) == 256 and all(type(n) in (int, float) and math.isfinite(n) for n in pwm):
            profiles[0]['pwm'] = pwm
        current = generator.get('current_model')
        if isinstance(current, list) and len(current) == 2 and all(type(n) in (int, float) and math.isfinite(n) for n in current):
            profiles[0].update(stall_current=current[0], back_emf=current[1])
    if not any(p is not None for p in profiles):
        report['note'] = 'No valid ServoProject parameter body was recorded for this stage.'
        return report

    def values(path):
        result = []
        for profile in profiles:
            item = profile
            for key in path:
                item = item.get(key) if isinstance(item, dict) else None
            result.append(item)
        return result

    def fmt(item):
        if item is None: return 'Not recorded'
        if type(item) is bool: return 'On' if item else 'Off'
        # Nine significant digits distinguish every finite stored float32.
        return format(item, '.9g') if type(item) is float else str(item)

    def scalar(label, path, unit, meaning, mask=None):
        items = values(path)
        if all(v is None for v in items): return
        if mask is not None:
            items = [bool(v & mask) if v is not None else None for v in items]
        report['rows'].append([label, *map(fmt, items), unit, meaning])

    def array(label, path, unit, meaning, columns=None):
        arrays = values(path)
        if all(a is None for a in arrays): return
        count = len(next(a for a in arrays if a is not None))
        summaries = ['Not recorded' if a is None else f'{len(a)} values; {fmt(min(a))} to {fmt(max(a))}' for a in arrays]
        report['rows'].append([label, *summaries, unit, meaning])
        rows = []
        for i in range(count):
            index = f'[{i // columns}, {i % columns}]' if columns else f'[{i}]'
            rows.append([index, *[fmt(a[i]) if a is not None else 'Not recorded' for a in arrays]])
        report['sections'].append(dict(title=f'{label} · {count} values',
                                      columns=['Index', *COLUMNS[1:4]], rows=rows))

    all_values = stage == 'verify'
    if generator and stage == 'drive':
        def measured(label, number, unit, meaning):
            if type(number) in (int, float) and math.isfinite(number):
                report['rows'].append([label, fmt(number), 'Not recorded', 'Not stored directly', unit, meaning])
        parameters = generator.get('model_parameters') or []
        if isinstance(parameters, list) and len(parameters) >= 4:
            for number, (label, unit, meaning) in zip(parameters, [
                ('a', '1/s', 'Fitted speed damping.'),
                ('b', 'source position units/s² per linearized effort', 'Fitted acceleration gain.'),
                ('friction', 'linearized effort units', 'Fitted Coulomb friction before the source reduction.'),
                ('emf', '1/(s · linearized effort)', 'Fitted speed damping per input magnitude.')]):
                measured(label, number, unit, meaning)
        measured('reducedFriction', generator.get('reduced_friction'), 'model effort units', 'Source reduced friction used when building the control model.')
        measured('controlPeriod', generator.get('control_period_s'), 's', 'Period supplied to the original discrete model generator.')
    if stage in ('drive', 'observer', 'trajectory_feedforward') or all_values:
        array('A', ('plant', 'a'), 'source state coordinates', 'Discrete state transition matrix, stored row by row.', 3)
        array('B', ('plant', 'b'), 'source state / model effort', 'Discrete response to the model effort command.', 1)
    if stage in ('drive', 'observer') or all_values:
        array('AInv', ('plant', 'a_inverse'), 'source state coordinates', 'Inverse transition matrix used by the original observer.', 3)
        array('polyK', ('plant', 'poly_k'), 'source polynomial coefficients',
              'Three rows of seven coefficients, highest power first. These are not the active K vector.', 7)
    if stage == 'drive' or all_values:
        array('pwmCompLookUp', ('pwm',), 'source PWM units', 'Full unsigned PWM linearization table; no percent conversion.')
        scalar('pwmToStallCurrent', ('stall_current',), 'model effort / source PWM', 'Coefficient of the current model; not a measured current in amperes.')
        scalar('backEmfCurrent', ('back_emf',), 'model effort / (source PWM · source velocity)', 'Velocity-dependent coefficient of the current model.')
        scalar('maxVelocity', ('maximum_velocity',), 'source position units/s', 'Velocity limit supplied to the original control configuration.')
    if stage == 'controller' or all_values:
        for key, name, unit, meaning in (
            ('position_speed', 'controlSpeed', '1/s', 'Position response setting passed to setControlSpeed; not the resulting position gain.'),
            ('velocity_speed', 'velControlSpeed', '1/s', 'Velocity response setting passed to setControlSpeed.'),
            ('filter_speed', 'filterSpeed', '1/s', 'Requested observer response; the original controller may raise its effective value.'),
            ('inertia', 'inertiaMarg', 'ratio', 'Inertia margin used by the original gain calculation.')):
            scalar(name, ('initial_gains', key), unit, meaning)
    if stage == 'observer':
        scalar('filterSpeed', ('initial_gains', 'filter_speed'), '1/s', 'Requested filter response; active K must come from a runtime receipt, not a display-side estimate.')
    if stage == 'trajectory_feedforward' or all_values:
        scalar('internalFeedForwardEnabled', ('flags',), '', 'Recorded internal feedforward flag.', codec.INTERNAL_FF)
    if stage == 'rotor' or all_values:
        array('posDepForceCompVec', ('force',), 'model effort units', '512 signed motor-phase force values; these are not physical PWM percentages.')
        array('posDepFrictionCompVec', ('friction',), 'model effort units', '512 signed motor-phase friction values used by the original controller.')
    if stage == 'output_map' or all_values:
        array('Output encoder compensation', ('output',), 'source encoder counts (4096/rev)', '1025 signed values including the endpoint; no quarter-count legacy scaling.')
        scalar('outputScaling', ('output_scaling',), 'source position units / upscaled encoder count', 'Original output coordinate scale after the source encoder internally multiplies 4096-count coordinates by 16.')
    if stage == 'backlash' or all_values:
        for key, name, unit, meaning in (
            ('outer_speed', 'backlashControlSpeed', '1/s', 'Response of output-encoder correction.'),
            ('outer_velocity_gain', 'backlashControlSpeedVelGain', 'source setting (0–255)', 'Original velocity-dependent correction setting; shown before its internal conversion.'),
            ('backlash_size', 'backlashSize', 'source position units', 'Original reversal correction size.')):
            scalar(name, ('initial_gains', key), unit, meaning)
    return report
