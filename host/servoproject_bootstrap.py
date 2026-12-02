"""Uncalibrated STS bootstrap from pinned ServoProject DS3225 model literals.

Adam Backstrom's source retains CC BY 3.0 US attribution under the adjacent
upstream LICENSE.txt. Only its model and current-model constants are reused:
this is not a DS3225 calibration or a measured model of the user's STS servo.
No serial I/O, previous-profile conversion, fitting or hardware acceptance.
"""
import hashlib
import math
from pathlib import Path
import re

try:
    from . import servoproject_profile as codec
except ImportError:
    import servoproject_profile as codec


SOURCE = Path(__file__).resolve().parents[1] / 'research/servoproject_sts/upstream/defaultDS3225.h'
SOURCE_SHA256 = '2ade45e300b57e9899fad97b34a9a485bd1a67264b027d416e211eec126130e1'
NUMBER = r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?f'


def bootstrap_profile(*, maximum_velocity, chain_id, output_direction=1, pwm_invert=False):
    """Return (4844-byte body, provenance), with no completed calibration stages.

    maximum_velocity is an explicit positive bound in source output counts/s.
    The STS mapping is 4096 source counts/output revolution, AS12 scale +/-1/16
    and MT14 divided by 4*345. Source current model is dimensionless (1, 0).
    """
    if (type(maximum_velocity) not in (int, float) or not math.isfinite(maximum_velocity)
            or maximum_velocity <= 0 or codec.source_float32(maximum_velocity) <= 0):
        raise ValueError('Supply a positive finite maximum velocity in source output counts/s.')
    if type(output_direction) is not int or output_direction not in (-1, 1):
        raise ValueError('Output direction must be explicitly +1 or -1.')
    if type(pwm_invert) is not bool:
        raise ValueError('PWM inversion must be boolean.')
    raw = SOURCE.read_bytes()
    if hashlib.sha256(raw).hexdigest() != SOURCE_SHA256:
        raise ValueError('The pinned defaultDS3225 source changed.')
    source = raw.decode('utf-8')

    def matrix(function, symbol, count):
        body = re.search(r'\b' + function + r'\(\)\s*\{(.*?)\n\s*\}', source, re.S).group(1)
        values = re.search(r'\b' + symbol + r'\s*<<\s*(.*?);', body, re.S).group(1).split(',')
        if len(values) != count or any(not re.fullmatch(NUMBER, value.strip()) for value in values):
            raise ValueError('Unexpected original model literal layout.')
        return [value.strip()[:-1] for value in values]

    def current(name):
        return re.search(r'\b' + name + r'\{(' + NUMBER + r')\}', source).group(1)[:-1]

    profile = dict(force=[0]*512, friction=[0]*512, output=[0]*1025,
        pwm=[(i*1023+127)//255 for i in range(256)],
        plant=dict(a=matrix('getAMatrix', 'A', 9), b=matrix('getBVector', 'B', 3),
                   a_inverse=matrix('getAInvMatrix', 'AInv', 9), poly_k=matrix('getKVector', 'K', 21)),
        maximum_velocity=maximum_velocity, stall_current=current('pwmToStallCurrent'),
        back_emf=current('backEmfCurrent'), output_scaling=output_direction/16,
        # Original Helper setup: speed20 => velocity80/filter640, backlash(0,3,0).
        initial_gains=dict(inertia=1, velocity_speed=80, filter_speed=640, position_speed=20,
                           outer_speed=0, outer_velocity_gain=1, backlash_size=0),
        provenance=dict(stage_mask=0, method_revision=1, chain_id=chain_id),
        flags=codec.PWM_INVERT if pwm_invert else 0)
    body = codec.encode(profile)
    codec.validate(body)
    provenance = dict(kind='uncalibrated_source_bootstrap', upstream_revision=codec.REVISION,
        source_path='ArduinoSketch/config/defaultDS3225.h', source_sha256=SOURCE_SHA256,
        setup_source='Python/ServoProjectModules/CalibrationAnalyzers/Helper.py:46-50',
        source_url=f'https://github.com/adamb314/ServoProject/blob/{codec.REVISION}/ArduinoSketch/config/defaultDS3225.h',
        model_origin='Original DS3225 example coefficients; not measured STS calibration.',
        modifications='STS encoder units; explicit velocity bound; Helper initial gains; zero feedforward/friction/maps; identity PWM.',
        output_counts_per_revolution=4096, gear_ratio=345, output_direction=output_direction,
        maximum_velocity_source_counts_s=maximum_velocity, completed_stage_mask=0,
        body_sha256=hashlib.sha256(body).hexdigest(), body_crc32=codec.crc32(body),
        accepted_for_hardware=False)
    return body, provenance
