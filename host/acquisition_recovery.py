"""Discard one interrupted measurement and prove a new released acquisition epoch."""
from copy import deepcopy
import struct
import zlib

import device
from calibration_attempts import AcquisitionIncomplete

ERRORS=('motor_errors','output_errors')


def delta(later,earlier):
    return (later-earlier)&device.MASK


def counts(row):
    return {key:row[key] for key in ERRORS}


def one_error(before,after):
    return sorted(delta(after[key],before[key]) for key in ERRORS)==[0,1]


def advancing(before,after):
    if not 0<=delta(after['tick'],before['tick'])<1<<31:
        return False
    for axis in ('motor','output'):
        dt=delta(after[axis+'_tick'],before[axis+'_tick'])
        dn=delta(after[axis+'_sample_count'],before[axis+'_sample_count'])
        if not 0<=dt<1<<31 or not 0<=dn<1<<31 or (dt==0)!=(dn==0):
            return False
    return True


class AcquisitionInterrupted(AcquisitionIncomplete):
    def __init__(self, message, *, kind, before, after, context, guard_event=None):
        super().__init__(message)
        self.kind,self.before,self.after=kind,deepcopy(before),deepcopy(after)
        self.context=deepcopy(context)
        self.guard_event=deepcopy(guard_event)
        self.release_proof=None


def context(guard,label):
    run=guard.run
    base=bytes.fromhex(run.active['payload_hex'])
    setup=getattr(run,'measurement_setup',None)
    payload=(setup['payload'] if setup else getattr(guard,'capture_profile',None)
             or getattr(run,'expected_profile',None) or base)
    return dict(run_id=run.id,uid=run.uid,node=run.node,segment=label,token=guard.token,
                generation=run.active['generation'],base_crc32=zlib.crc32(base),payload_hex=bytes(payload).hex(),
                tx=getattr(run,'tx',None),output_zero=run.output_zero,travel=[run.lo,run.hi],
                geometry=geometry(run),
                guard_ack_hex=guard.last_guard_ack[0].hex() if getattr(guard,'last_guard_ack',None) else None,
                basis=deepcopy(run.metrics.get('commissioning_basis')))


def geometry(run):
    return {key:deepcopy(getattr(run,key,None)) for key in ('cap','center','amplitude','radius','precision_workload')}


def counter_error(guard,before,after,label):
    if not before or not one_error(before,after) or not advancing(before,after):
        return None
    try:
        bound=context(guard,label)
    except (AttributeError,KeyError,TypeError):
        return None  # Missing identity evidence never grants automatic recovery.
    error=AcquisitionInterrupted(f'One encoder acquisition failed during {label}; the incomplete recording was discarded.',
        kind='counter_changed',before=before,after=after,context=bound)
    # A counter can first be observed during the passive tail after a successful
    # STOP. Reuse that exact receipt; never send a second, now-unowned STOP.
    receipt=getattr(guard,'release_receipt',None)
    if (not getattr(guard,'armed',True) and receipt and len(receipt)==32 and receipt[:4]==b'SM\1\0'
            and struct.unpack_from('<IH',receipt,4)==(guard.token,guard.seq) and receipt[10]==4):
        error.release_proof=bytes(receipt)
    return error


def completed_pulse(context,proof):
    """A normal PWM deadline is not a position keepalive expiry."""
    try:
        ack=bytes.fromhex(context.get('guard_ack_hex') or '')
        return (len(ack)==32 and ack[:4]==b'SM\1\0' and ack[10:12]==b'\3\0'
                and ack[4:10]==proof[4:10] and ack[28:32]==proof[28:32]
                and ack[16:20]==proof[16:20]
                and 0<delta(int.from_bytes(ack[16:20],'little'),int.from_bytes(ack[12:16],'little'))<=360_000
                and delta(int.from_bytes(proof[24:28],'little'),int.from_bytes(proof[16:20],'little'))<=12_000)
    except (TypeError,ValueError):
        return False


def sensor_error(guard,event):
    before=getattr(guard,'last_good_sample',None)
    if (not before or event.get('token')!=guard.token or event.get('state')!=4 or event.get('reason') not in (3,5)
            or event.get('sequence') not in (guard.seq,guard.seq-1) or event.get('sequence',0)<=0
            or event.get('result') not in (0,4)):
        return None
    if event.get('reason')==5:
        # AS completion can raise its I2C alarm just before publishing the error
        # counter. Correlate a new decoded +1 AS failure; no other alarm qualifies.
        try:
            alarm=guard.read(65,1)
        except device.STSReadError as exc:
            if not (exc.node==guard.node and (exc.address,exc.length)==(65,1) and exc.data_reply and exc.status==2):
                raise
            alarm=exc.frame[5:-1]
        if len(alarm)!=1 or alarm[0]&~2:
            return None
        try:
            guard.sample(guard.segment,'',0)
        except AcquisitionInterrupted as exc:
            if delta(exc.after['output_errors'],exc.before['output_errors'])==1:
                exc.guard_event=deepcopy(event)
                return exc
            return None
        return None
    try:
        bound=context(guard,guard.segment)
    except (AttributeError,KeyError,TypeError):
        return None
    return AcquisitionInterrupted('The owned motion guard stopped after a stale sensor acquisition.',kind='sensor_stop',
        before=before,after=None,context=bound,guard_event=event)


def status_alarm(guard,error):
    if (not isinstance(error,device.STSReadError) or error.node!=guard.node or
            error.address!=0xA5 or error.length not in (32,33) or not error.data_reply or error.status!=2):
        return None
    raw=error.frame[5:-1][:32]
    _,event=guard._guard_event(raw,'A5 I2C alarm reply')
    interrupted=sensor_error(guard,event)
    if interrupted is not None:
        return interrupted
    pulse=(event.get('state')==4 and event.get('reason')==2 and
           completed_pulse(context(guard,guard.segment),raw))
    if (event.get('token')!=guard.token or (event.get('state') not in (1,2,3) and not pulse)
            or not getattr(guard,'last_good_sample',None)):
        return None
    try:
        guard.sample(guard.segment,'',0)
    except AcquisitionInterrupted as exc:
        if delta(exc.after['output_errors'],exc.before['output_errors'])==1:
            exc.guard_event=event
            return exc
    return None


def released_alarm_data(guard,error,address,length):
    cause=getattr(guard,'acquisition_interruption',None)
    if (not isinstance(cause,AcquisitionInterrupted) or cause.kind!='counter_changed'
            or delta(cause.after['output_errors'],cause.before['output_errors'])!=1
            or error.node!=guard.node or (error.address,error.length)!=(address,length)
            or not error.data_reply or error.status!=2):
        raise error
    return error.frame[5:-1]


def _validate_context(run,error,expected_profile):
    c=error.context
    base=bytes.fromhex(run.active['payload_hex'])
    if (c['run_id']!=run.id or c['uid']!=run.uid or c['node']!=run.node
            or c['generation']!=run.active['generation'] or c['base_crc32']!=zlib.crc32(base)
            or c['output_zero']!=run.output_zero or c['basis']!=run.metrics.get('commissioning_basis')
            or c.get('geometry')!=geometry(run)
            or c['tx']!=getattr(run,'tx',None) or not c['basis']
            or (expected_profile is not None and bytes(expected_profile).hex()!=c['payload_hex'])):
        raise ValueError('The interrupted measurement identity, profile or coordinate frame changed.')
    proof=error.release_proof
    reasons=(1,3,5) if (error.kind=='counter_changed' and
                        delta(error.after['output_errors'],error.before['output_errors'])==1) else (1,3)
    if proof and len(proof)==32 and completed_pulse(c,proof):
        reasons=(*reasons,2)
    if (not proof or len(proof)!=32 or proof[:4]!=b'SM\1\0' or proof[10]!=4
            or proof[11] not in reasons or int.from_bytes(proof[4:8],'little')!=c['token']
            or list(struct.unpack_from('<HH',proof,28))!=c['travel']):
        raise ValueError('Acquisition recovery requires the interrupted lease\'s verified torque release.')
    return base


def _released_identity(run,error,base,*,final=False):
    c=error.context
    with run.session.lock:
        run.check()
        if run.session.serial is not run.start_port or run.session.selected!=run.node:
            raise ValueError('The connected servo changed during acquisition recovery.')
        reader=_recovery_reader(run,error)
        caps=reader.read(0xA2,40)
        status=reader.read(0xA3,32)
        banks=reader.read(0xA7,16)
        dual=reader.read(0xA0,40)
        if (len(caps)!=40 or caps[:4]!=b'SC\1\0' or caps[4:16].hex()!=run.uid or caps[35]!=run.node
                or len(status)!=32 or status[:3]!=b'SP\1' or status[4:12]!=struct.pack('<II',c['generation'],c['base_crc32'])
                or status[22]&8 or (status[22]&1 and int.from_bytes(status[16:20],'little')!=run.tx)
                or len(banks)!=16 or banks[:4]!=b'PX\1\0' or int.from_bytes(banks[4:8],'little')!=c['base_crc32']
                or int.from_bytes(banks[12:16],'little')!=c['generation']
                or (run.tx is not None and int.from_bytes(banks[8:12],'little')!=zlib.crc32(bytes.fromhex(c['payload_hex'])))
                or len(dual)!=40 or dual[:3]!=b'DF\1' or dual[9] or dual[4:9]!=base[1:6] or dual[36]!=base[6]):
            raise ValueError('Saved/live profile, identity, staging or controller fault changed during recovery.')
        if base[0]>=2:
            precision=reader.read(0xA8,24)
            if len(precision)!=24 or precision[:4]!=b'MP\1\0' or precision[4]!=base[7]:
                raise ValueError('Live controller features changed during acquisition recovery.')
        regs=reader.read(0,71)
        build=reader.read(0xA6,32)
        if (len(regs)!=71 or bytes(regs[9:40]+regs[48:54]).hex()!=c['basis']['native_settings']
                or len(build)!=32 or build[:4]!=b'SF\1\0' or build[16:].hex()!=c['basis']['build']):
            raise ValueError('Native settings or firmware changed after the interrupted acquisition.')
        _released_status(regs[40:67],error,final=final)
        owned=reader.read(0xA5,32)
        proof=error.release_proof
        if (len(owned)!=32 or owned[:3]!=b'SM\1' or owned[4:12]!=proof[4:12]
                or owned[24:32]!=proof[24:32]):
            raise ValueError('The interrupted motion guard owner or released STOP changed during recovery.')
        return dict(native_settings=bytes(regs[9:40]+regs[48:54]).hex(),build=build[16:].hex(),guard_hex=owned.hex())


def _recovery_reader(run,error):
    reader=run.arm()
    original=reader.read
    def read(address,length):
        try:
            return original(address,length)
        except device.STSReadError as exc:
            allowed=(error.kind=='counter_changed' and delta(error.after['output_errors'],error.before['output_errors'])==1)
            if not (allowed and exc.node==run.node and exc.address==address and exc.length==length
                    and exc.data_reply and exc.status==2 and length!=2):
                raise
            raw=exc.frame[5:-1]
            if address==0xA1:
                device.decode_snapshot(raw)
                if int.from_bytes(raw[44:48],'little')%16384!=int.from_bytes(raw[48:50],'little'):
                    raise ValueError('Motor phase disagrees with its unwrapped acquisition during recovery.')
            return raw
    reader.read=read
    return reader


def _released_status(raw,error,*,final=False):
    allowed=0
    if error.kind=='counter_changed' and delta(error.after['output_errors'],error.before['output_errors'])==1:
        allowed=2  # AS5600 I2C flag self-clears on its next successful read; never write it clear.
    if (len(raw)!=27 or raw[0] or raw[15]!=1 or raw[24] or raw[26]
            or raw[25]&~allowed or (final and raw[25])):
        raise ValueError('Torque, lock, pending motion or an alarm prevents acquisition recovery.')


def recover(run,error,label,*,expected_profile=None):
    """Read only. The caller owns its existing whole-measurement attempt budget."""
    import encoder_health
    import drive_range
    from encoder_positioning import same_release
    if not isinstance(error,AcquisitionInterrupted):
        raise TypeError('Only a typed interrupted acquisition can establish a new epoch.')
    if run.fixture!='bare':
        raise ValueError('Automatic acquisition recovery is limited to the free-shaft fixture.')
    base=_validate_context(run,error,expected_profile)
    previous_travel=run.lo,run.hi
    run.lo,run.hi=error.context['travel']
    record=dict(id=len(run.metrics.setdefault('acquisition_epochs',[]))+1,run_id=run.id,uid=run.uid,
                label=label,kind=error.kind,context=error.context,previous_errors=counts(error.before),
                interrupted_sample=error.after,guard_event=error.guard_event,
                release_hex=bytes(error.release_proof).hex(),state='checking',verified=False)
    run.metrics['acquisition_epochs'].append(record)
    try:
        record['identity']=_released_identity(run,error,base)
        reader=_recovery_reader(run,error)
        def observe(row):
            _released_status(reader.read(40,27),error)
        rows=encoder_health.rest_frames(run,label+'-acquisition-rest',.42,observe=observe,reader=reader)
        if not rows:
            raise ValueError('No released encoder observations after acquisition failure.')
        target=counts(error.after) if error.after is not None else counts(rows[0])
        if error.kind=='sensor_stop' and target!=counts(error.before) and not one_error(error.before,target):
            raise ValueError('More than one acquisition failed before the released recovery window.')
        previous=error.after or error.before
        for row in rows:
            if counts(row)!=target or not advancing(previous,row):
                raise ValueError('Another acquisition failed or an encoder clock/counter restarted during recovery.')
            previous=row
        same_release(rows[0],rows)
        checks={axis:encoder_health.stationary(rows,axis) for axis in ('motor','output')}
        record['checks']=checks
        duration=min(delta(rows[-1][axis+'_tick'],rows[0][axis+'_tick']) for axis in checks)/6000
        motor=[drive_range.delta(row['rotor'],rows[0]['rotor']) for row in rows]
        positions=[drive_range.canonical_output(run,row['output_raw']) for row in rows]
        if (any(c['state']!='ok' for c in checks.values()) or duration<400
                or max(motor)-min(motor)>drive_range.start_noise_limit(run.metrics)
                or max(positions)-min(positions)>1
                or not run.lo<=min(positions)<=max(positions)<=run.hi):
            raise ValueError('Both released shafts did not establish a fresh 400 ms stationary acquisition epoch.')
        _validate_context(run,error,expected_profile)
        record['final_identity']=_released_identity(run,error,base,final=True)
        stop=int.from_bytes(error.release_proof[24:28],'little')
        if any(delta(row[axis+'_tick'],stop)>=1<<31 for row in rows for axis in checks):
            raise ValueError('Recovery observations predate the interrupted lease STOP.')
        record.update(state='verified',verified=True,errors=target,released_counts=[min(positions),max(positions)],
            released_tick=rows[-1]['tick'],motor_tick=rows[-1]['motor_tick'],output_tick=rows[-1]['output_tick'],
            released_stop=dict(stop_tick=stop,window_ms=duration,token=error.context['token'],
                               first_tick=rows[0]['tick'],last_tick=rows[-1]['tick']))
        return record
    except Exception as exc:
        record.update(state='failed',reason=str(exc))
        raise
    finally:
        run.lo,run.hi=previous_travel


def current_errors(run,fallback):
    """Follow only verified same-run links; leave historical encoder proofs intact."""
    result=dict(fallback)
    base=zlib.crc32(bytes.fromhex(run.active['payload_hex']))
    for epoch in run.metrics.get('acquisition_epochs',[]):
        c=epoch.get('context',{})
        if (epoch.get('verified') is True and epoch.get('run_id')==run.id and epoch.get('uid')==run.uid
                and c.get('generation')==run.active['generation'] and c.get('base_crc32')==base
                and c.get('output_zero')==run.output_zero and c.get('basis')==run.metrics.get('commissioning_basis')
                and result==epoch.get('previous_errors')):
            result=dict(epoch['errors'])
    return result
