"""Explicit, archived reset of one released servo's calibration profile."""
import json
import os
from pathlib import Path
import re
import secrets
import time
import uuid
import zlib

import device
import profile_transactions as profiles


METHOD = 'initial_dual_profile_v1'


def initial_profile(current):
    """Seed coefficients are initial conditions, never a calibrated result."""
    old=bytes.fromhex(current['payload_hex'])
    profiles.validate(old)
    if current.get('max_profile_schema',0)<4 or current.get('precision_mask',0)&129!=129:
        raise ValueError('Calibration reset requires schema 4 and motor-position/planner support.')
    new=bytearray(profiles.SIZES[4])
    new[:8]=bytes((4,1,6,12,5,min(old[5],12),0,129))
    # Native zero, gear geometry, travel and persistent STS settings are not in
    # this payload. Preserve the existing sensor preference, not old corrections.
    new[264:272]=bytes((4,2,0,0,0,old[269] if len(old)>269 else 0,0,0))
    profiles.validate(new)
    return bytes(new)


def _save(path, value):
    from calibration_workflow import _save as atomic_save
    atomic_save(path,value)
    with path.open('r+b') as stream:
        os.fsync(stream.fileno())


def _sensor(port,node,required):
    if not required:
        return None
    from as5600_trial import PACKET,decode,fresh
    end=time.monotonic()+.8
    while True:
        result=decode(device.read_registers(port,node,0xAB,PACKET.size))
        if fresh(result) and not result['flags']&6:
            return result['conf']
        if time.monotonic()>=end:
            raise ValueError('Fresh, unleased AS5600 configuration could not be verified.')
        time.sleep(.004)


def _released(port,node):
    native=device.read_registers(port,node,0,71)
    guard=device.read_registers(port,node,0xA5,32)
    if (len(native)!=71 or len(guard)!=32 or guard[:3]!=b'SM\1'
            or guard[10] not in (0,4) or native[40] or native[55]!=1 or native[64] or native[65]):
        raise ValueError('Release the motor and clear any active motion or alarm before resetting calibration.')
    return native


def _native_tail(port,node):
    result=device.read_registers(port,node,78,9)
    if len(result)!=9:
        raise ValueError('The persistent native timing and velocity settings could not be read.')
    return result.hex()


def _live_controller(port,node):
    live=device.read_registers(port,node,0xA0,40)
    if len(live)!=40 or live[:3]!=b'DF\1':
        raise ValueError('The live controller configuration could not be read.')
    return live


def _runtime_matches(live,profile,expected):
    return (live[4:9]==expected[1:6] and not live[9] and not live[11] and live[36]==expected[6]
            and profile.get('precision_status',{}).get('configured_flags')==expected[7])


def _needs_apply(before,expected):
    return (before['profile']['payload_hex']!=expected.hex()
            or not _runtime_matches(bytes.fromhex(before['live_controller_hex']),before['profile'],expected))


def _verify(port,node,before,expected,target_generation,transaction=None,*,verify_runtime=True):
    saved=profiles._read(port,node)
    if (saved['uid']!=before['profile']['uid'] or saved['generation']!=target_generation
            or saved['payload_hex']!=expected.hex() or saved['crc32']!=zlib.crc32(expected)):
        raise ValueError('Calibration reset was not confirmed by exact profile readback.')
    status=profiles._status(port,node)
    if (status['flags']&11 or status['generation']!=saved['generation'] or status['crc32']!=saved['crc32']
            or transaction is not None and status['active_tx']!=transaction):
        raise ValueError('The saved reset is not the released, committed profile transaction.')
    native=_released(port,node)
    if (native[:40].hex()!=before['native_settings_hex'] or native[55]!=before['settings_lock']
            or _native_tail(port,node)!=before['native_tail_hex']):
        raise ValueError('Native identity, geometry or settings changed during calibration reset.')
    conf=_sensor(port,node,saved.get('as5600_diagnostics'))
    if conf!=before['sensor_conf']:
        raise ValueError('The output sensor configuration changed during calibration reset.')
    if verify_runtime:
        if not _runtime_matches(_live_controller(port,node),saved,expected):
            raise ValueError('The initial saved coefficients were not confirmed in the released live controller.')
    return saved


def execute(session,args,root):
    """Session.run holds the serial-owner lock for this complete transaction."""
    fields={'id','uid','expected_generation','expected_crc32','request_id'}
    if set(args)!=fields:
        raise ValueError('Reset needs the selected UID, current profile generation/checksum and a request UUID.')
    node,uid=args['id'],args['uid']
    try:
        request=uuid.UUID(args['request_id']).hex
    except (ValueError,TypeError,AttributeError):
        raise ValueError('Provide a unique reset request UUID.') from None
    if (type(node) is not int or not 0<=node<=253 or session.serial is None or session.selected!=node
            or getattr(session,'scanning',False) or not isinstance(uid,str) or not re.fullmatch('[a-f0-9]{24}',uid)
            or any(type(args[k]) is not int or not 0<=args[k]<=device.MASK for k in ('expected_generation','expected_crc32'))):
        raise ValueError('Select the original connected servo and read its current profile before resetting.')
    port=session.serial
    folder=Path(root)/uid/f'id-{node}'/request
    journal=folder/'reset.json'
    previous=json.loads(journal.read_bytes()) if journal.is_file() else None
    if previous and previous['request']!=args:
        raise ValueError('This reset request UUID already belongs to different profile conditions.')
    current=profiles._read(port,node)
    if current['uid']!=uid:
        raise ValueError('The addressed physical servo changed before calibration reset.')
    if previous:
        before=json.loads((folder/'profile-before.json').read_bytes())
        expected=bytes.fromhex(previous['initial_payload_hex'])
        target=previous['target_generation']
        original=before['profile']
        needs_apply=_needs_apply(before,expected)
        if (previous.get('method')!=METHOD or original['uid']!=uid or original['id']!=node
                or original['generation']!=args['expected_generation'] or original['crc32']!=args['expected_crc32']
                or zlib.crc32(bytes.fromhex(original['payload_hex']))!=original['crc32']
                or expected!=initial_profile(original)
                or target!=((original['generation']+needs_apply)&device.MASK)):
            raise ValueError('The reset backup or intent is inconsistent; no write was sent.')
        transaction=previous.get('transaction') if needs_apply else None
        if current['generation']==target and current['payload_hex']==expected.hex():
            if needs_apply and (not previous.get('attempted') or type(transaction) is not int or not 0<transaction<=device.MASK):
                raise ValueError('The reset commit has no original transaction receipt; no write was sent.')
            saved=_verify(port,node,before,expected,target,transaction)
            previous.update(state='verified',profile=saved)
            previous.pop('error',None)
            _save(folder/'profile-after.json',saved)
            _save(journal,previous)
            return dict(previous,backup_path=str(folder/'profile-before.json'))
        if previous.get('attempted'):
            # An ambiguous COMMIT must never be replayed. A later identical
            # request may confirm it, but cannot erase another generation.
            raise ValueError('The previous reset was not confirmed. Its backup is preserved; no second write was sent. '+previous.get('error',''))
    else:
        if (current['generation']!=args['expected_generation'] or current['crc32']!=args['expected_crc32']):
            raise ValueError('The saved profile changed. Read the servo profile again before resetting calibration.')
        status=profiles._status(port,node)
        if status['flags']&11:
            raise ValueError('A profile trial or staging transaction is still active. Finish it before resetting calibration.')
        native=_released(port,node)
        before=dict(profile=current,native_settings_hex=native[:40].hex(),settings_lock=native[55],
                    native_tail_hex=_native_tail(port,node),
                    live_controller_hex=_live_controller(port,node).hex(),
                    sensor_conf=_sensor(port,node,current.get('as5600_diagnostics')))
        expected=initial_profile(current)
        needs_apply=_needs_apply(before,expected)
        target=(current['generation']+needs_apply)&device.MASK
        previous=dict(version=1,method=METHOD,request=args,state='prepared',attempted=False,
                      initial_payload_hex=expected.hex(),target_generation=target,
                      calibrated_stages=[],stage_provenance='Initial seed only; no completed calibration is claimed.')
        folder.mkdir(parents=True,exist_ok=True)
        _save(folder/'profile-before.json',before)
        _save(journal,previous)
    # The complete backup and intent are durable before the first flash write.
    if current['generation']!=args['expected_generation'] or current['crc32']!=args['expected_crc32']:
        raise ValueError('The saved profile changed before applying the prepared reset.')
    _verify(port,node,before,bytes.fromhex(before['profile']['payload_hex']),args['expected_generation'],verify_runtime=False)
    previous.update(attempted=True,state='applying',transaction=secrets.randbelow(device.MASK)+1)
    _save(journal,previous)
    transaction=previous['transaction'] if needs_apply else None
    try:
        if needs_apply:
            tx=profiles.stage_candidate(port,node,uid,current['generation'],expected,tx=previous['transaction'])
            profiles.commit_candidate(port,node,tx,uid,current['generation'],expected)
        saved=_verify(port,node,before,expected,target,transaction)
    except (OSError,ValueError) as error:
        # A lost acknowledgement can follow a successful durable COMMIT.
        try:
            saved=_verify(port,node,before,expected,target,transaction)
        except (OSError,ValueError):
            previous.update(state='unconfirmed',error=str(error))
            _save(journal,previous)
            raise ValueError('Calibration reset was not confirmed. The backup is preserved. '+str(error)) from error
    previous.update(state='verified',profile=saved)
    previous.pop('error',None)
    _save(folder/'profile-after.json',saved)
    _save(journal,previous)
    return dict(previous,backup_path=str(folder/'profile-before.json'))
