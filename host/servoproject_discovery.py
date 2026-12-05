"""Explicit source-firmware discovery, separate from the old SC/DS features."""
from dataclasses import asdict
import math
import re
import struct
from zlib import crc32

try:
    from .servoproject_endpoint import STATUS, decode_status, APPLICATION_BAUD, require_source_baud, STSProfileEndpoint
except ImportError:
    from servoproject_endpoint import STATUS, decode_status, APPLICATION_BAUD, require_source_baud, STSProfileEndpoint


def stage_metadata(raw):
    """Revision-one provenance/flags tail, identical in 4844/4892-byte models."""
    if len(raw)!=36:raise ValueError('Incomplete saved stage metadata.')
    mask,revision,chain,reserved,flags,padding=struct.unpack('<II16s8sB3s',raw)
    if revision!=1 or mask&~511 or any(reserved+padding) or flags&~3:
        raise ValueError('Unsupported saved stage metadata.')
    return dict(stage_metadata_valid=True,completed_stage_mask=mask,method_revision=revision,
                chain_id=chain.hex(),internal_feedforward=bool(flags&1))


def decode_identity(raw):
    if len(raw)!=44 or raw[:4]!=b'FW1\0':
        raise ValueError('Expected the 44-byte source firmware identity.')
    version,separator,padding=raw[32:].partition(b'\0')
    if not separator or any(padding) or not re.fullmatch(rb'0\.5\.[0-9]+',version):
        raise ValueError('Expected source firmware version 0.5.x.')
    return dict(uid=raw[4:16].hex(),build_id=raw[16:32].hex(),version=version.decode('ascii'))


def capabilities(available):
    """Host integration availability, never a physical calibration verdict."""
    return dict(state='not_qualified',preflight_available=available,
        neutral_preparation_available=available,motion_available=available,
        configuration_required='source-calibration.json',supported_native_modes=[0,1,2,3],current_control=False,
        temporary_gain_upload=False,gain_changes='requires_profile_save',
        gain_change_reason='Changed gains require a direct profile save and reboot; no A5/SV01 upload.',
        as5600_diagnostics=False,hysteresis_trial=False,hysteresis_persistence=False,
        reason='Source recipes require the expected firmware identity, source calculator and explicit physical limits before motion.',
        sequence=['preflight','encoders','range','drive','controller','rotor','output_map','returns','verify'],
        output_map_fixture_required=True,final_control_qualification=True,manual_tests=['lever_load','fixed_output','stop_contact'],
        unavailable_stages=['output_filter','observer','trajectory_feedforward','backlash'])


def raw_output_matches_native(output_map,scaling):
    if len(output_map)!=2050 or len(scaling)!=4:return False
    scale,=struct.unpack('<f',scaling)
    return math.isfinite(scale) and scale>0 and not any(output_map)


def output_frame_metadata(output_map, scaling):
    if len(output_map) != 2050 or len(scaling) != 4:
        raise ValueError('Incomplete output encoder transform.')
    scale, = struct.unpack('<f', scaling)
    identity = raw_output_matches_native(output_map, scaling)
    transform = None
    if not identity and math.isfinite(scale) and scale != 0:
        transform = dict(reversed=scale < 0, knots=struct.unpack('<1025h', output_map),
                         crc32=crc32(output_map + scaling))
    return dict(raw_output_matches_native=identity, output_map_present=any(output_map), output_transform=transform)


def output_phase_q4(raw, zero, transform):
    """Board-corrected physical phase at the AS5600 tick, in 1/16 native count."""
    # board_output_position / native_scale cancels |scale|. Keep the exact
    # integer interpolation before the controller's temporal filter and R56 truncation.
    sensor = 65535 - raw*16 if transform['reversed'] else raw*16
    location = ((sensor//16)*1025 + 32)//64
    index = min(location//64, 1023)
    fraction = location-index*64
    knots = transform['knots']
    weighted = knots[index]*(64-fraction) + knots[index+1]*fraction
    correction = (abs(weighted)+2)//4
    if weighted < 0:
        correction = -correction
    return (sensor-correction-zero*16) % 65536


def read_source(read,port,node):
    """Read A0/A1 only. Invalid SP4 is never interpreted as an old profile."""
    require_source_baud(port)
    identity=decode_identity(read(port,node,0xa0,44,allow_alarm_status=True))
    return _describe(read,port,node,identity)


def _describe(read,port,node,identity):
    result=dict(uid=identity['uid'],source_firmware=identity,
                source_paired_snapshot=int(identity['version'].rsplit('.',1)[1])>=19,
                native_settings_persistence='ram_until_explicit_save',
                source_transport=dict(application_baud=APPLICATION_BAUD,fixed_baud=True,loader_baud=500000))
    try:
        status,last_result=decode_status(read(port,node,0xa1,STATUS.size,allow_alarm_status=True),identity['uid'])
        writable=int(identity['version'].rsplit('.',1)[1])>=18
        result['source_profile']=dict(protocol='SP4',available=True,runtime_upload=writable,
            save_transport='sts_begin_block_finish' if writable else 'unavailable',
            **asdict(status),last_result=last_result)
    except (OSError,ValueError) as error:
        result['source_profile']=dict(protocol='SP4',available=False,error=str(error))
    result['source_calibration']=capabilities(result['source_profile']['available'])
    return result


def discover(read,port,node):
    """Return None when A0 does not identify the selected 0.5 source firmware."""
    try:
        raw=read(port,node,0xa0,44,allow_alarm_status=True)
        identity=decode_identity(raw)
    except (OSError,ValueError):
        return None
    result=_describe(read,port,node,identity)
    saved=result['source_profile']
    if saved.get('valid'):
        try:
            # A2 only selects a read window. A1 binds this compact read to the
            # CRC/marker-validated boot profile; no capture or Flash write occurs.
            endpoint=STSProfileEndpoint(port,node,identity['uid'])
            raw=endpoint.read(16+4808,36)
            frame = dict(raw_output_matches_native=False, output_map_present=None)
            if result['source_paired_snapshot']:
                scaling=endpoint.read(16+4792,4)
                output_map=b''.join(endpoint.read(16+2048+offset,min(120,2050-offset)) for offset in range(0,2050,120))
                frame = output_frame_metadata(output_map, scaling)
            after,last_result=decode_status(read(port,node,0xa1,STATUS.size,allow_alarm_status=True),identity['uid'])
            if last_result or any(saved[k]!=v for k,v in asdict(after).items()):
                raise ValueError('Profile changed while reading saved stages.')
            saved.update(stage_metadata(raw))
            saved.update(frame)
        except (OSError,ValueError) as error:
            saved.update(stage_metadata_valid=False,stage_metadata_error=str(error))
    return result
