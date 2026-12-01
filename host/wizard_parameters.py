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
    """The new wizard displays only stage-owned ServoProject receipts."""
    from servoproject_parameters import table as source_table
    source = metrics.get('servoproject_parameters') or {}
    return source_table(stage, source[stage]) if stage in source else None
