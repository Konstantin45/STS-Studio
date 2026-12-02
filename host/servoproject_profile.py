"""Offline codec for the experimental full raw ServoProject profile.

No serial transport, legacy-profile conversion, fitting, clipping or acceptance.
The frozen C layout is sp_profile in research/servoproject_runtime/profile_store.h.
Source generator attribution: Adam Bäckström, ServoProject 7a80c914, CC BY 3.0 US.
"""
from fractions import Fraction
import hashlib
import json
import math
import struct
import zlib

SCHEMA=5
BODY_BYTES=4844
CHUNK_BYTES=64
INTERNAL_FF=1
PWM_INVERT=2
REVISION='7a80c914be54e71f6d608ed3854188e269883d7c'
OFFSETS=dict(force=0,friction=1024,output=2048,pwm=4098,alignment=4610,
             plant=4612,maximum_velocity=4780,stall_current=4784,back_emf=4788,
             output_scaling=4792,initial_gains=4796,provenance=4808,flags=4840,reserved=4841)
PLANT_OFFSETS=dict(a=0,b=36,a_inverse=48,poly_k=84)
GAIN_OFFSETS=dict(inertia=0,velocity_speed=4,filter_speed=6,position_speed=8,outer_speed=9,outer_velocity_gain=10,backlash_size=11)
PROVENANCE_OFFSETS=dict(stage_mask=0,method_revision=4,chain_id=8,reserved=24)


def _integer(value,low,high,name):
    if isinstance(value,bool) or not isinstance(value,int) or not low<=value<=high:
        raise ValueError(f'{name} must be an integer in [{low}, {high}].')
    return value


def _rounded_ratio(n,d):
    q,r=divmod(n,d)
    return q+int(2*r>d or (2*r==d and q&1))


def source_float32_bits(value):
    """Round original ``str(j)+'f'`` decimal directly to IEEE binary32.

    Going through a binary64 midpoint and struct.pack can double-round a source
    decimal literal differently from GCC. Fractions preserve the emitted decimal
    exactly, including halfway, subnormal, and signed-zero cases.
    """
    if isinstance(value,bool):raise ValueError('A float coefficient cannot be boolean.')
    text=str(value).strip()
    try:
        if not math.isfinite(float(text)):raise ValueError('A finite source float is required.')
        exact=Fraction(text)
    except (ValueError,OverflowError,ZeroDivisionError) as exc:
        raise ValueError('A finite decimal source coefficient is required.') from exc
    sign=0x80000000 if text.startswith('-') else 0
    if not exact:return sign
    n,d=abs(exact.numerator),exact.denominator
    exponent=n.bit_length()-d.bit_length()
    below_power=(n < d<<exponent) if exponent>=0 else (n<<-exponent < d)
    if below_power:exponent-=1
    if exponent < -126:
        significand=_rounded_ratio(n<<149,d)
        return sign|significand
    shift=23-exponent
    significand=_rounded_ratio(n<<shift,d) if shift>=0 else _rounded_ratio(n,d<<-shift)
    if significand==1<<24:significand>>=1;exponent+=1
    if exponent>127:raise ValueError('Source coefficient overflows finite float32.')
    return sign|((exponent+127)<<23)|(significand-(1<<23))


def source_float32(value):return struct.unpack('<f',struct.pack('<I',source_float32_bits(value)))[0]


def _float_bytes(value):return struct.pack('<I',source_float32_bits(value))


def _sequence(value,count,name):
    if isinstance(value,(str,bytes,bytearray)):raise ValueError(f'{name} must be a numeric sequence.')
    value=list(value)
    if len(value)!=count:raise ValueError(f'{name} requires exactly {count} entries.')
    return value


def _chain(value):
    if isinstance(value,str):
        if len(value)!=32:raise ValueError('chain_id must contain exactly 32 hexadecimal digits.')
        try:value=bytes.fromhex(value)
        except ValueError as exc:raise ValueError('Invalid chain_id.') from exc
    if not isinstance(value,bytes) or len(value)!=16:raise ValueError('chain_id must be exactly 16 bytes.')
    return value


def encode(profile):
    """Serialize source-meaning values; reject rather than clip or resize."""
    body=bytearray(BODY_BYTES)
    for name,count,signed in [('force',512,True),('friction',512,True),('output',1025,True),('pwm',256,False)]:
        values=_sequence(profile[name],count,name)
        for value in values:_integer(value,-32768 if signed else 0,32767 if signed else 65535,name)
        struct.pack_into('<'+str(count)+('h'if signed else'H'),body,OFFSETS[name],*values)
    for name,count in [('a',9),('b',3),('a_inverse',9),('poly_k',21)]:
        start=OFFSETS['plant']+PLANT_OFFSETS[name]
        body[start:start+4*count]=b''.join(_float_bytes(v)for v in _sequence(profile['plant'][name],count,name))
    for name in ['maximum_velocity','stall_current','back_emf','output_scaling']:
        body[OFFSETS[name]:OFFSETS[name]+4]=_float_bytes(profile[name])
    gain=profile['initial_gains'];base=OFFSETS['initial_gains']
    body[base:base+4]=_float_bytes(gain['inertia'])
    for name in ['velocity_speed','filter_speed']:
        struct.pack_into('<H',body,base+GAIN_OFFSETS[name],_integer(gain[name],0,65535,name))
    for name in ['position_speed','outer_speed','outer_velocity_gain','backlash_size']:
        body[base+GAIN_OFFSETS[name]]=_integer(gain[name],0,255,name)
    proof=profile['provenance'];base=OFFSETS['provenance']
    for name in ['stage_mask','method_revision']:
        struct.pack_into('<I',body,base+PROVENANCE_OFFSETS[name],_integer(proof[name],0,0xffffffff,name))
    body[base+8:base+24]=_chain(proof['chain_id'])
    body[OFFSETS['flags']]=_integer(profile['flags'],0,INTERNAL_FF|PWM_INVERT,'flags')
    return bytes(body)


def decode(body):
    if len(body)!=BODY_BYTES:raise ValueError('Wrong full raw profile size.')
    if body[4610:4612]!=b'\0\0' or any(body[4832:4840]) or any(body[4841:4844]):
        raise ValueError('Nonzero alignment/reserved bytes in full raw profile.')
    result={}
    for name,count,code in [('force',512,'h'),('friction',512,'h'),('output',1025,'h'),('pwm',256,'H')]:
        result[name]=list(struct.unpack_from('<'+str(count)+code,body,OFFSETS[name]))
    result['plant']={name:list(struct.unpack_from('<'+str(count)+'f',body,OFFSETS['plant']+PLANT_OFFSETS[name]))for name,count in [('a',9),('b',3),('a_inverse',9),('poly_k',21)]}
    for name in ['maximum_velocity','stall_current','back_emf','output_scaling']:result[name]=struct.unpack_from('<f',body,OFFSETS[name])[0]
    gain={};base=OFFSETS['initial_gains'];gain['inertia']=struct.unpack_from('<f',body,base)[0]
    for name in ['velocity_speed','filter_speed']:gain[name]=struct.unpack_from('<H',body,base+GAIN_OFFSETS[name])[0]
    for name in ['position_speed','outer_speed','outer_velocity_gain','backlash_size']:gain[name]=body[base+GAIN_OFFSETS[name]]
    result['initial_gains']=gain;base=OFFSETS['provenance']
    result['provenance']=dict(stage_mask=struct.unpack_from('<I',body,base)[0],method_revision=struct.unpack_from('<I',body,base+4)[0],chain_id=bytes(body[base+8:base+24]).hex())
    result['flags']=body[OFFSETS['flags']]
    # The same structural rules apply on import. No stability qualification is
    # inferred from successful decoding or a matching CRC.
    if encode(result)!=bytes(body):raise ValueError('Invalid/noncanonical full raw profile.')
    return result


def validate(body):
    """Numerically validate a source body before any normal device operation.

    Successful validation establishes representable source arithmetic domains,
    not a calibrated physical model, stability or permission for motion.
    """
    try:
        from .servoproject_validation import validate_decoded
    except ImportError:
        from servoproject_validation import validate_decoded
    result=decode(body)
    validate_decoded(result)
    return result


def _generated_table(values,count,signed,name):
    out=[]
    for value in _sequence(values,count,name):
        if isinstance(value,bool) or not math.isfinite(float(value)):raise ValueError('Finite generated table values required.')
        # This is the original Helper.intArrayToString conversion, including
        # Python's ties-to-even. No interpolation, shrinking, or clipping.
        integer=int(round(value))
        out.append(_integer(integer,-32768 if signed else 0,32767 if signed else 65535,name))
    return out


def _flatten(matrix,rows,columns,name):
    out=[]
    for row in _sequence(matrix,rows,name):out.extend(_sequence(row,columns,name))
    return out


def from_artifacts(generator,*,force,friction,output,maximum_velocity,output_scaling,
                   initial_gains,internal_ff,pwm_invert,stage_mask,method_revision,chain_id):
    """Materialize the full original tables and constructor's friction fallback.

    Gains, maximum speed and output-sensor scaling are required source-config
    inputs; this function does not infer them from the currently connected servo.
    Returns body plus sidecar provenance, not hardware approval.
    """
    if generator.get('upstream_revision')!=REVISION:raise ValueError('Unrecognized source generator revision.')
    if type(internal_ff)is not bool or type(pwm_invert)is not bool:raise ValueError('Explicit boolean source flags required.')
    table_inputs=dict(force=list(force),friction=list(friction),output=list(output))
    f=_generated_table(table_inputs['force'],512,True,'force');fr=_generated_table(table_inputs['friction'],512,True,'friction')
    fallback=not any(fr)
    if fallback:
        average=source_float32(generator['reduced_friction'])
        value=math.floor(abs(average)+.5)*(1 if average>=0 else -1)
        fr=[_integer(value,-32768,32767,'default friction')]*512
    current=_sequence(generator['current_model'],2,'current_model')
    profile=dict(force=f,friction=fr,output=_generated_table(table_inputs['output'],1025,True,'output'),
        pwm=_generated_table(generator['linearization'],256,False,'pwm'),
        plant=dict(a=_flatten(generator['A'],3,3,'A'),b=_flatten(generator['B'],3,1,'B'),a_inverse=_flatten(generator['A_inverse'],3,3,'A_inverse'),poly_k=_flatten(generator['observer_gain_polynomial'],3,7,'observer_gain_polynomial')),
        maximum_velocity=maximum_velocity,stall_current=current[0],back_emf=current[1],output_scaling=output_scaling,
        initial_gains=initial_gains,provenance=dict(stage_mask=stage_mask,method_revision=method_revision,chain_id=chain_id),flags=int(internal_ff)|int(pwm_invert)<<1)
    body=encode(profile)
    canonical=json.dumps(generator,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
    sidecar=dict(schema=SCHEMA,upstream_revision=REVISION,generated_control_period_s=generator.get('control_period_s'),body_bytes=BODY_BYTES,body_crc32=crc32(body),body_sha256=hashlib.sha256(body).hexdigest(),generator_sha256=hashlib.sha256(canonical).hexdigest(),
        generator_environment={key:generator.get(key)for key in ['numpy','scipy']},
        table_input_sha256={name:hashlib.sha256(json.dumps(values,separators=(',',':'),allow_nan=False).encode()).hexdigest()for name,values in table_inputs.items()},
        full_table_counts=dict(force=512,friction=512,output=1025,pwm=256),float_conversion='direct nearest-even binary32 from original str(value)+f decimal literal',table_conversion='original int(round(value)) without clipping',
        default_friction_filled=fallback,friction_fill_value=fr[0]if fallback else None,
        pwm_lookup=dict(first=profile['pwm'][0],last=profile['pwm'][-1],maximum=max(profile['pwm']),
            above_nominal_range=[i for i,v in enumerate(profile['pwm'])if v>1023],
            method='Original uint16 lookup retained; the board independently limits physical duty.'),
        explicit_source_config=dict(maximum_velocity=maximum_velocity,output_scaling=output_scaling,initial_gains=initial_gains,internal_ff=internal_ff,pwm_invert=pwm_invert),
        provenance=decode(body)['provenance'],accepted_for_hardware=False)
    return body,sidecar


def crc32(body):return zlib.crc32(body)&0xffffffff


def chunks(body):
    """Offline offset/payload plan only; never sends a legacy A2 transaction."""
    decode(body)
    return [(offset,bytes(body[offset:offset+CHUNK_BYTES]))for offset in range(0,BODY_BYTES,CHUNK_BYTES)]
