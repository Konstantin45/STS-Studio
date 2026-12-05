"""Studio working origins. Native registers and calibration records stay unchanged."""
import json
import math
import time
import uuid

import device
import overview


def load(path):
    try:
        values = json.loads(path.read_text(encoding='utf8'))
        return {key: ref for key, ref in values.items() if isinstance(ref, dict) and
                type(ref.get('counts')) in (int,float) and math.isfinite(ref['counts']) and 0 <= ref['counts'] < 4096}
    except (OSError, ValueError, AttributeError):
        return {}


def key(session, node):
    dev = session.devices[node]
    return 'uid:' + dev['uid'] if dev.get('uid') else f"port:{session.port_name}/id:{node}/model:{dev.get('model')}"


def get(session, node):
    if node not in session.devices:
        return None
    return getattr(session, 'angle_references', {}).get(key(session, node))


def native(session, node, value, low, high):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('Target counts must be finite.')
    ref = get(session, node)
    if ref is not None:
        value += ref['counts'] - ref.get('angle_degrees', 0)*4096/360
    value = math.floor(value + .5)
    return value % 4096 if (low, high) == (0, 4095) else value


def limits(bounds, state, ref):
    if ref is None or not bounds.get('mode_options') or (state.get('min_position'), state.get('max_position')) == (0, 4095):
        return bounds
    shift = ref['counts'] * 360 / 4096 - ref.get('angle_degrees', 0)
    return dict(bounds, position_min_deg=bounds['position_min_deg']-shift,
                position_max_deg=bounds['position_max_deg']-shift)


def capture(session, args, path):
    degrees = args.get('degrees')
    if type(degrees) not in (int, float) or not math.isfinite(degrees) or not 0 <= degrees < 360:
        raise ValueError('Reference angle must be at least 0 and less than 360 degrees.')
    ids = args.get('ids')
    if (session.serial is None or session.scanning or not isinstance(ids, list) or not ids or
            any(type(node) is not int or node not in session.devices for node in ids) or len(set(ids)) != len(ids)):
        raise ValueError('Choose the connected servos for the reference angle.')
    pending, samples = {}, []
    for node in ids:
        dev = session.devices[node]
        state = overview.read(session.serial, dev)
        if (state['mode'] != 0 or state['resolution'] != 1 or state['config'] & 16 or
                not 0 <= state['position'] < 4096):
            raise ValueError(f'ID {node}: set the reference in single-turn position mode.')
        row, details = device.sample(session.serial, dev)
        position=overview.measured_position(dev,state,row,details)
        if position is None:
            raise ValueError(f'ID {node}: output encoder coordinate is unavailable; refresh the device before setting its reference.')
        ref = dict(counts=position, angle_degrees=degrees, frame='output',
                   sensor_degrees=row[4]*360/4096 if row is not None else None,
                   output_turns=session.output_turns(details, state),
                   token=uuid.uuid4().hex, set_at=time.time())
        pending[key(session, node)] = ref
        samples.append((dev, state, row, details, time.monotonic()))
    updated = dict(session.angle_references, **pending)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(updated, indent=2), encoding='utf8')
    tmp.replace(path)
    session.angle_references = updated
    for dev, state, row, details, received in samples:
        monitor = session.monitor_node(dev)
        monitor['overview'] = state
        monitor['next_overview'] = 0
        if dev['id'] == session.selected:
            session.overview = state
            session.error = ''
        session.record_sample(dev, row, details, received)
    session.revision += 1
    return dict(ids=ids, references={node: get(session, node) for node in ids})
