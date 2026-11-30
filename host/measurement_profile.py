"""Lease a measurement profile without committing its temporary settings."""
from contextlib import contextmanager
from itertools import groupby
import struct
import zlib

import device
import profile_transactions as profiles


def upstream(payload, *, controller=False, identified_drive=False):
    result=bytearray(payload)
    result[6]=0
    # Preserve the motor-position loop. Test an identified drive transform only
    # when comparing controllers. Both measurements exclude directional FF.
    result[7]&=9 if controller and identified_drive else 1
    if not controller and result[1]:
        # Previously qualified on this board and encoder pair (6 P, 24 P, 5 I).
        # Preserve the selected loop, motor position feedback and effort ceiling.
        result[2:5]=bytes((6,24,5))
    return bytes(result)


def first_dual_profile(native):
    """Build the first bounded motor-position trial without activating dormant tables."""
    if native[1]:
        raise ValueError("The initial Dual feedback trial requires a saved Native profile.")
    trial=bytearray(profiles.convert(native,max(2,native[0])))
    trial[1:5]=bytes((1,6,12,5))
    trial[5]=min(trial[5],12)
    trial[6:8]=bytes((0,1))
    # Board-1 measured bounds for slow output trim, in counts and counts/s.
    trial[264:266]=bytes((4,2))
    profiles.validate(trial)
    return bytes(trial)


def _port(run):
    if run.session.serial is not run.start_port or run.session.selected!=run.node:
        raise OSError("Reconnect the prepared servo to verify the measurement profile.")
    return run.start_port


def _released(run,setup):
    port=_port(run)
    uid,_=profiles._identity(port,run.node)
    status=profiles._status(port,run.node)
    if (uid.hex()!=run.uid or status['generation']!=setup['generation'] or status['crc32']!=setup['base_crc32']
            or status['flags']&8 or (status['flags']&1 and status['stage_tx']!=run.tx)
            or device.read_registers(port,run.node,40,1)!=b'\0'):
        raise ValueError("Measurement requires the original released servo, saved profile and exclusive staging slot.")
    _verify_live(lambda address,size:device.read_registers(port,run.node,address,size),setup['base'],setup['generation'])


def stage_released(guard,setup):
    """Finish any flash operation and prove encoder recovery while torque is off."""
    run=guard.run
    with run.session.lock:
        guard.check()
        _released(run,setup)
        if not setup['entered']:
            # Read before the first ARM. These conditions belong to this specific acquisition.
            data=device.read_registers(_port(run),run.node,56,8)
            setup['record'].update(position_counts=int.from_bytes(data[:2],'little'),
                                   supply_v=data[6]/10,temperature_c=data[7])
            run.metrics.setdefault('measurement_profiles',{}).setdefault(setup['label'],[]).append(setup['record'])
            setup['entered']=True
        if setup['payload']!=setup['base'] and run.tx is None:
            run.tx=profiles.stage_candidate(_port(run),run.node,run.uid,setup['generation'],setup['payload'])
    if run.tx is not None and run.tx!=getattr(run,'ready_profile_tx',None):
        guard.wait_after_staging(run.tx)


def prepare(guard,setup):
    run=guard.run
    stage_released(guard,setup)
    if run.tx is not None:
        with run.session.lock:
            guard.check()
            receipt=profiles.preview_candidate(_port(run),run.node,run.tx)
            if receipt!=dict(generation=setup['generation'],crc32=setup['crc32']):
                raise ValueError("The measurement preview does not match its expected CRC and generation.")


def _verify_live(read,payload,generation):
    data=read(0xA7,16)
    status=read(0xA0,40)
    if (len(data)!=16 or data[:4]!=b'PX\1\0' or
            struct.unpack_from('<I',data,4)[0]!=zlib.crc32(payload) or
            struct.unpack_from('<I',data,12)[0]!=generation or
            len(status)!=40 or status[:3]!=b'DF\1' or status[9] or status[4:9]!=payload[1:6] or status[36]!=payload[6]):
        raise ValueError("Live measurement profile, controller, map strength or generation differs from the prepared condition.")
    if payload[0]>=2:
        flags=read(0xA8,24)
        if len(flags)!=24 or flags[:4]!=b'MP\1\0' or flags[4]!=payload[7]:
            raise ValueError("The live measurement features did not match the prepared condition.")


def verify(guard,setup):
    """Read back both live CRC and runtime overrides directly after ARM, before MOVE/PULSE."""
    _verify_live(guard.read,setup['payload'],setup['generation'])
    setup['record']['leases']+=1


@contextmanager
def using(run,payload,label,*,direct_pwm_only=False):
    if getattr(run,'measurement_setup',None) or run.tx is not None:
        raise ValueError("Finish the current profile trial before preparing another measurement condition.")
    base=bytes.fromhex(run.active['payload_hex'])
    record=dict(generation=run.active['generation'],base_crc32=zlib.crc32(base),crc32=zlib.crc32(payload),mode=payload[1],
                gains=list(payload[2:5]),map_percent=payload[6],features=payload[7],leases=0,restored=False)
    if direct_pwm_only:
        if payload!=base:
            raise ValueError("Direct PWM uses the verified saved profile without staging.")
        record["drive_path"]="A5 direct PWM with released starts"
    setup=dict(record,base=base,payload=payload,entered=False,record=record,label=label,direct_pwm_only=direct_pwm_only)
    previous=getattr(run,'expected_profile',None)
    run.measurement_setup=setup
    run.expected_profile=payload
    try:
        yield setup
    finally:
        run.measurement_setup=None
        run.expected_profile=previous
        if setup['entered'] or run.tx is not None:
            with run.session.lock:
                if run.tx is not None:
                    profiles.discard_candidate(_port(run),run.node,run.tx,run.uid)
                    run.tx=None
                    run.ready_profile_tx=None
                _released(run,setup)
            record['restored']=True


def compare_controllers(run,candidate):
    """ABBA under identical downstream settings, keeping the same center and direction order."""
    base=bytes.fromhex(run.active['payload_hex'])
    if len(candidate)<len(base):
        raise ValueError('A controller trial cannot downgrade the saved profile.')
    first_dual=not base[1] and candidate[1]==1
    starting=first_dual_profile(base) if first_dual else base
    allowed=bytearray(profiles.convert(starting,candidate[0]))
    allowed[2:5]=candidate[2:5]
    if candidate[0]>=3 and candidate[7]&8:
        allowed[7]|=8
        allowed[400:423]=candidate[400:423]
    if candidate!=allowed:
        raise ValueError('Controller trials can change only the gains and the identified drive transform.')
    measured_drive=run.metrics.get('drive_compensation',{}).get('state')=='candidate'
    if not measured_drive and (candidate[7]&8)!=(starting[7]&8):
        raise ValueError('A new drive correction requires a qualified motor model from this run.')
    if not measured_drive and candidate[400:423]!=profiles.convert(starting,candidate[0])[400:423]:
        raise ValueError('The unverified drive coefficients changed before the controller comparison.')
    results={'active':[],'candidate':[]}
    order=enumerate(('active','candidate','candidate','active'))
    previous_cap=run.cap
    try:
        # Native ignores the durable Dual effort setting. Enforce the same
        # ceiling in the addressed motion guard on all four first-use returns.
        if first_dual:
            run.cap=min(previous_cap,candidate[5]*10)
        for name,group in groupby(order,key=lambda entry:entry[1]):
            payload=upstream(candidate if name=='candidate' else base,controller=True,
                             identified_drive=name=='candidate' and measured_drive)
            with using(run,payload,'controller-'+name):
                for i,_ in group:
                    run.progress('compare',i,4,f'Matched returns with {name} controller')
                    label=f'compare-controller-{i+1}-{name}'
                    recording=label if not getattr(run,"controller_fallback",False) else f'{label}-fallback'
                    results[name].append(run.recorded_returns(recording,i>=2,False))
                    if recording!=label:
                        # Archive readers use this mapping to locate the final, independently acquired ABBA.
                        aliases=run.metrics["accepted_return_recordings"]
                        aliases[label]=aliases[recording]
    finally:
        run.cap=previous_cap
    return results
