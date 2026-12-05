"""Bounded two-stop diagnostic; an explicit gain study restores the original profile."""
from dataclasses import asdict
import math
import statistics
import servoproject_archive as archive
import servoproject_profile as profile
import servoproject_slot as slot

from servoproject_runner import Observe,delta
from servoproject_profile import REVISION

CLOCK=6_000_000
COUNT_DEG=360/4096
STABLE_S=.2
CONTACT_LAG_DEG=.5


class RangeBoundary(ValueError):
    """A bounded condition did not move/contact; device faults are not caught here."""


def settings(args):
    if args.get('stops_ready') is not True:
        raise ValueError('Confirm two secured stops, a free arc between them, and the rod starting between the stops.')
    result={}
    for key,default,low,high in (
        ('retreat_deg',2.,1.,10.),('contact_hold_s',1.,.5,2.),('phase_timeout_s',90.,5.,180.)):
        value=args.get(key,default)
        if type(value) not in (int,float) or not math.isfinite(value) or not low<=value<=high:
            raise ValueError(f'{key}: enter a value from {low:g} to {high:g}.')
        result[key]=value
    for key,default,low,high in (
        ('speed_levels_deg_s',[1.,3.,6.],.5,12.),
        ('acceleration_levels_deg_s2',[10.,30.,60.],2.,120.),
        ('pwm_limits_percent',[3.,5.,8.],1.,8.)):
        values=args.get(key,default)
        if (not isinstance(values,list) or not 2<=len(values)<=5 or
            any(type(v) not in (int,float) or not math.isfinite(v) or not low<=v<=high for v in values) or
            values!=sorted(set(values))):
            raise ValueError(f'{key}: enter 2 to 5 increasing, distinct values from {low:g} to {high:g}.')
        result[key]=list(values)
    repeats=args.get('stop_repeats',2)
    if type(repeats) is not int or not 2<=repeats<=5:raise ValueError('Choose 2 to 5 repeats per condition.')
    study=args.get('gain_study',False)
    if type(study) is not bool:raise ValueError('Gain comparison must be explicitly selected.')
    return dict(result,stop_repeats=repeats,stops_ready=True,gain_study=study)


def trajectory(distance,speed,acceleration,t):
    """Rest-to-rest trapezoid; short distances produce a triangular speed profile."""
    sign=1 if distance>=0 else -1;length=abs(distance)
    peak=min(speed,math.sqrt(length*acceleration));ramp=peak/acceleration
    cruise=max(0.,length/peak-ramp) if peak else 0.
    end=2*ramp+cruise
    if t>=end:return distance,0.,True
    if t<ramp:return sign*acceleration*t*t/2,sign*acceleration*t,False
    if t<ramp+cruise:return sign*(peak*ramp/2+peak*(t-ramp)),sign*peak,False
    left=end-t
    return sign*(length-acceleration*left*left/2),sign*acceleration*left,False


def conditions(f,pwm):
    """One factor at a time around the qualified slow reference condition."""
    base=dict(axis='baseline',speed_deg_s=f['speed_levels_deg_s'][len(f['speed_levels_deg_s'])//2],
        acceleration_deg_s2=f['acceleration_levels_deg_s2'][0],pwm_limit_percent=pwm,
        retreat_deg=f['retreat_deg'],hold_s=f['contact_hold_s'])
    rows=[base]
    for axis,key,values in (
        ('speed','speed_deg_s',[v for v in f['speed_levels_deg_s'] if v!=base['speed_deg_s']]),
        ('acceleration','acceleration_deg_s2',f['acceleration_levels_deg_s2'][1:]),
        ('distance','retreat_deg',[f['retreat_deg']/2,1.5*f['retreat_deg']]),
        ('preload','hold_s',[.25,min(3.,2*f['contact_hold_s'])])):
        rows.extend(dict(base,axis=axis,**{key:v}) for v in values)
    return rows


def trial_order(index,repeats):
    """Two local repeats, alternating which side starts the next condition."""
    first=1 if index%2 else -1
    return [(repeat,side) for side in (first,-first) for repeat in range(repeats)]


def gain_conditions(f,pwm,gains):
    base=conditions(f,pwm)[0];velocity=gains['velocity_speed']
    variants=[('baseline before',velocity),('velocity lower',max(4,round(velocity*.8/4)*4)),
              ('velocity higher',min(1020,round(velocity*1.2/4)*4)),('baseline after',velocity)]
    return [dict(base,axis=label,hold_s=dwell,gains=dict(gains,velocity_speed=value))
            for label,value in variants for dwell in (.25,2.)]


def raw_delta(a,b,mod=4096):return (a-b+mod//2)%mod-mod//2


def mapped_output(raw,profile):
    """Board output-map arithmetic, before source reference-time compensation."""
    scale=profile['output_scaling'];sensor=raw*16 if scale>=0 else 65535-raw*16
    t=((sensor//16)*1025+32)//64;i=min(t//64,1023);t-=i*64
    correction=profile['output'][i]*(64-t)+profile['output'][i+1]*t
    correction=math.trunc((correction+(-2 if correction<0 else 2))/4)
    return (sensor-correction)*abs(scale)


class AcquisitionAngles:
    """Physical sensor coordinates, independent of getPosition's interpolation offset."""
    def __init__(self,profile,receipt,output,motor,scaling,reversed_motor=False):
        self.profile=profile;self.previous_raw=receipt.output_raw;self.turns=0
        self.origin_map=mapped_output(receipt.output_raw,profile);self.origin_motor=receipt.motor_unwrapped
        self.output,self.motor=output,motor;self.origin_output,self.motor_start=output,motor
        self.scaling=scaling;self.motor_scale=4*profile['output_scaling']/345*scaling*(-1 if reversed_motor else 1)

    def update(self,receipt):
        raw=receipt.output_raw
        self.turns+=raw_delta(raw,self.previous_raw)-(raw-self.previous_raw);self.previous_raw=raw
        mapped=mapped_output(raw,self.profile)+self.turns*16*self.profile['output_scaling']
        self.output=self.origin_output+(mapped-self.origin_map)*self.scaling
        self.motor=self.motor_start+(receipt.motor_unwrapped-self.origin_motor)*self.motor_scale
        return self.output,self.motor


def stationary_tail(rows):
    tail=[]
    for row in reversed(rows):
        tail.append(row)
        if delta(rows[-1]['receipt']['output_tick'],row['receipt']['output_tick'])>=STABLE_S*CLOCK:break
    if len(tail)<5 or delta(tail[0]['receipt']['output_tick'],tail[-1]['receipt']['output_tick'])<STABLE_S*CLOCK:return []
    counts=[raw_delta(r['receipt']['output_raw'],tail[0]['receipt']['output_raw']) for r in tail]
    return list(reversed(tail)) if max(counts)-min(counts)<=2 else []


def summarize(trial):
    """Use the MCU applied-reference event and each encoder's acquisition clock."""
    rows=trial['rows'];pre=[r for r in rows if r['phase']=='preload']
    if not pre:return
    pre=pre[-max(5,round(STABLE_S/trial['period_s'])):]
    out=statistics.median(r['output_rad'] for r in pre)
    motor=statistics.median(r['motor_rad'] for r in pre)
    reverse=next((r for r in rows if r.get('applied_phase')=='retreat'),None)
    onset=None;consecutive=[]
    if reverse:
        start=reverse['receipt']['applied_tick']
        for row in rows:
            if row['phase'] not in ('retreat','settle'):continue
            if (row['receipt']['output_tick']-start)%2**32>=2**31:continue
            if -trial['side']*math.degrees(row['output_rad']-out)>2*COUNT_DEG:
                consecutive.append(row)
                if len(consecutive)==3:onset=consecutive[0];break
            else:consecutive=[]
        trial['release_applied_tick']=start
    holds=[r for r in rows if r['phase']=='settle' and r.get('applied_phase')=='settle']
    errors=[math.degrees(r['output_rad']-r['target_rad']) for r in holds]
    trial.update(contact_deg=math.degrees(out),preload_pwm_percent=statistics.median(abs(r['receipt']['physical_pwm'])/10 for r in pre),
        commanded_peak_speed_deg_s=max(abs(r['command_velocity_deg_s']) for r in rows if r['phase'] in ('approach','retreat')),
        release_delay_ms=delta(onset['receipt']['output_tick'],start)/6000 if onset else None,
        release_relative_travel_deg=abs(math.degrees((onset['motor_rad']-motor)-(onset['output_rad']-out))) if onset else None,
        peak_after_retreat_deg=max(map(abs,errors)) if errors else None,
        final_error_deg=statistics.median(errors[-5:]) if errors else None,
        output_sample_gap_ms=max((delta(b['receipt']['output_tick'],a['receipt']['output_tick'])/6000 for a,b in zip(rows,rows[1:])),default=None),
        settling_s=None)
    if holds:
        # A stable suffix, not the first brief crossing of the target band.
        last_bad=next((i for i in range(len(errors)-1,-1,-1) if abs(errors[i])>2*COUNT_DEG),-1)
        good=holds[last_bad+1:]
        if len(good)>=5 and delta(good[-1]['receipt']['output_tick'],good[0]['receipt']['output_tick'])>=STABLE_S*CLOCK:
            trial['settling_s']=delta(good[0]['receipt']['output_tick'],holds[0]['receipt']['output_tick'])/CLOCK


def measure(run,report,p):
    if not report['fixture'].get('gain_study'):return _measure(run,report,p)
    rt=run.runtime;before=dict(rt.current);native=bytes(rt.native)
    archive.durable_bytes(run.directory/'gain-study-before.bin',slot.encode(before['body'],native49=native,generation=before['generation']))
    report.update(gain_study=True,profile_restore_verified=False,
        gain_activation='Complete profile plus exact host-derived ARM setup, followed by reboot and readback.')
    try:return _measure(run,report,p)
    finally:
        rt.released()
        if rt.install_pending:
            run.metrics['restoration_required']='Interrupted gain-profile write; restore gain-study-before.bin before more motion.'
        else:
            try:
                rt.save(before['body'][:profile.BODY_BYTES],'gain-study-restore',native49=native)
                rt.snapshot()
                if rt.current['body']!=before['body'] or rt.native!=native:
                    raise ValueError('Gain study did not restore the original model, setup and native settings.')
                report.update(profile_restore_verified=True,profile_changed=False,restored_generation=rt.current['generation'])
            except Exception as error:
                run.metrics['restoration_required']=str(error)
                raise


def _measure(run,report,p):
    rt=run.runtime;f=report['fixture']
    if not p['initial_gains']['outer_speed']:raise ValueError('Enable and qualify output feedback before the two-stop test.')
    maximum=min(round(max(f['pwm_limits_percent'])*10),rt.config['arm']['pwm_max']);cap=maximum
    effort_levels=sorted({min(round(v*10),maximum)/10 for v in f['pwm_limits_percent']})
    period=min(run.config['acquisition_period_s'],run.config['drive_acquisition_period_s'])
    report.update(trials=[],segments=[],stops={},physical_pwm_limit=cap,range_complete=False,effective_pwm_limits_percent=effort_levels,
        measurement_revision=2,geometry='device_acquisitions_with_saved_output_map',
        transit_settings=dict(speed_deg_s=10,acceleration_deg_s2=20,reuse_profile=True),
        trial_schedule='local_repeats_alternating_start_side',
        assessment='Diagnostic only. Contact is inferred from motion, tracking lag and applied PWM; no contact-force sensor is present.')
    center=None;raw_origin=None;servo=None;segment=None;commands={};command=0.;velocity=0.;angles=None

    active_gains=dict(p['initial_gains'])
    def arm(pwm_percent):
        nonlocal servo,segment,commands,command,velocity,center,raw_origin,cap,angles
        cap=min(round(pwm_percent*10),maximum)
        rt.arm(Observe(active_gains),period,pwm_max=cap,reuse_profile=True)
        rt.source.bus.lease_ticks=min(rt.source.bus.lease_ticks,round(.15*CLOCK))
        servo=rt.source.servo;command=servo.getPosition(True);velocity=0.;commands={}
        angles=AcquisitionAngles(p,rt.source.bus.last_receipt,command,servo.getPosition(False),servo.getScaling(),bool(rt.native[18]&128))
        if center is None:
            center=command;raw_origin=rt.source.bus.last_receipt.output_raw
            report['center_rad']=center
        segment=[];report['segments'].append(segment)

    def sample(target,speed,phase):
        servo.setReference(target,speed,0)
        quantized=servo.refPos/servo.positionUpscaling*servo.getScaling()+servo.getOffset()
        r=rt.cycle();commands[r.sequence]=(quantized,phase)
        applied=commands.get(r.applied_sequence)
        output,motor=angles.update(r)
        row=dict(receipt=asdict(r),phase=phase,command_rad=quantized,
            target_rad=applied[0] if applied else None,applied_phase=applied[1] if applied else None,
            output_rad=output,motor_rad=motor,source_output_rad=servo.getPosition(True),source_motor_rad=servo.getPosition(False),
            command_velocity_deg_s=math.degrees(speed),pwm_limit_percent=cap/10)
        row['outer_correction_deg']=raw_delta(r.ints[11],0,65536)/32*360/4096
        segment.append(row)
        if not all(math.isfinite(row[k]) for k in ('output_rad','motor_rad','command_rad')):
            raise ValueError('Nonfinite feedback during the stop test; partial data retained.')
        if abs(r.physical_pwm)>cap:raise ValueError('Observed PWM exceeded the temporary contact limit.')
        return row

    def seconds(start):return delta(rt.source.bus.last_receipt.cycle_tick,start)/CLOCK

    def approach(side,speed,acceleration,known=None,allow_initial_contact=False):
        nonlocal command,velocity
        start=rt.source.bus.last_receipt.cycle_tick;origin=angles.output;rows=[];velocity=0.;ref_start=command
        run.progress('stop_contact',None,message=f'Approaching {"positive" if side>0 else "negative"} stop at {speed:g}°/s; PWM ceiling {cap/10:g}%.')
        while seconds(start)<f['phase_timeout_s']:
            t=seconds(start)+rt.period;v=math.radians(speed);a=math.radians(acceleration);ramp=v/a
            if known is None:
                offset=side*(a*t*t/2 if t<ramp else v*(t-ramp/2))
                velocity=side*min(v,a*t)
            else:
                limit=known+side*math.radians(CONTACT_LAG_DEG+.15)
                offset,velocity,_=trajectory(limit-ref_start,v,a,t)
            # Keep a bounded target lead even if an unexpected obstacle is encountered.
            candidate=ref_start+offset
            ahead=angles.output+side*math.radians(CONTACT_LAG_DEG+.25)
            target=min(candidate,ahead) if side>0 else max(candidate,ahead)
            row=sample(target,velocity if target==candidate else 0.,'approach');command=target;rows.append(row)
            tail=stationary_tail(rows)
            if not tail:continue
            lag=statistics.median(side*math.degrees(r['command_rad']-r['output_rad']) for r in tail)
            effort=statistics.median(abs(r['receipt']['physical_pwm']) for r in tail)
            if lag<CONTACT_LAG_DEG or effort<5:continue
            position=statistics.median(r['output_rad'] for r in tail)
            if side*(position-origin)<math.radians(3*COUNT_DEG):
                # The previous stop can remain loaded while the controller unwinds.
                # A stationary window there is not contact with the opposite stop.
                if not allow_initial_contact:
                    if known is not None and seconds(start)>=3 and effort>=.9*cap:
                        raise RangeBoundary(f'No free output movement after 3 s at the {cap/10:g}% PWM ceiling.')
                    continue
                report['stationary_start_contact']=True
            if known is not None and abs(position-known)>math.radians(.5):
                raise RangeBoundary('Contact was more than 0.5° from the located stop; this condition did not qualify. Check fixture movement or insufficient effort.')
            return position
        moved=math.degrees(angles.output-origin)
        raise RangeBoundary(f'No contact confirmed within {f["phase_timeout_s"]:g} s; output moved {moved:+.2f}°. Search has no preset angular endpoint. Check fixture contact or the selected effort. Recorded data are retained.')

    def hold(duration,phase):
        start=rt.source.bus.last_receipt.cycle_tick
        while seconds(start)<duration:sample(command,0,phase)

    run.progress('stop_contact',None,fraction=0,message='Locating both stops at low speed.')
    arm(max(f['pwm_limits_percent']))
    locate_speed=min(3.,max(f['speed_levels_deg_s']));locate_acceleration=20.
    for side in (1,-1):
        contact=approach(side,locate_speed,locate_acceleration,allow_initial_contact=side==1)
        report['stops'][str(side)]=contact;hold(.25,'locate')
    if report.get('stationary_start_contact'):
        report['stops']['1']=approach(1,locate_speed,locate_acceleration,report['stops']['1'])
    rt.released()
    gap=math.degrees(report['stops']['1']-report['stops']['-1'])
    report['free_arc_deg']=gap
    if gap<3*f['retreat_deg']+1:
        raise ValueError(f'Located arc is {gap:.2f}°. Provide at least {3*f["retreat_deg"]+1:g}° or reduce retreat distance.')

    study=gain_conditions(f,maximum/10,p['initial_gains']) if f.get('gain_study') else None
    total=(len(study) if study else len(effort_levels)+len(conditions(f,maximum/10)))*2*f['stop_repeats']
    def execute_trial(condition,repeat,side):
        nonlocal command
        speed=condition['speed_deg_s'];acceleration=condition['acceleration_deg_s2']
        distance=condition['retreat_deg'];dwell=condition['hold_s']
        arm(max(f['pwm_limits_percent']))
        trial=dict(condition,repeat=repeat+1,side=side,period_s=rt.period,rows=segment,complete=False,
            effective_pwm_limit_percent=min(condition['pwm_limit_percent'],maximum/10))
        report['trials'].append(trial)
        run.progress('stop_contact',None,fraction=(len(report['trials'])-1)/total,message=f'Preparing trial {len(report["trials"])}: {condition["axis"]}, side {side:+d}.')
        # Move into the free arc first, including after the initial stop search.
        inside=report['stops'][str(side)]-side*math.radians(distance)
        def travel(target,phase,travel_speed=speed,travel_acceleration=acceleration):
            nonlocal command
            origin=command;start=rt.source.bus.last_receipt.cycle_tick
            while seconds(start)<f['phase_timeout_s']:
                offset,v,done=trajectory(target-origin,math.radians(travel_speed),math.radians(travel_acceleration),seconds(start)+rt.period)
                command=origin+offset
                sample(command,v,phase)
                if done:return
            raise RangeBoundary('Reference trajectory did not finish within the phase limit.')
        try:
            # Transit is not a measured approach: use the located free arc and
            # full selected contact ceiling, then begin a separate low-effort ARM.
            travel(inside,'positioning',10.,20.)
            start=rt.source.bus.last_receipt.cycle_tick;positioning=[]
            while seconds(start)<8:
                positioning.append(sample(command,0,'positioning'))
                achieved=angles.output
                inside_arc=report['stops']['-1']+math.radians(3*COUNT_DEG)<achieved<report['stops']['1']-math.radians(3*COUNT_DEG)
                if inside_arc and stationary_tail(positioning):break
            else:raise RangeBoundary('Positioning did not settle inside the free arc within 8 s; this trial was not started.')
            achieved=angles.output
            trial['prepared_output_rad']=achieved
            if not report['stops']['-1']+math.radians(3*COUNT_DEG)<achieved<report['stops']['1']-math.radians(3*COUNT_DEG):
                raise RangeBoundary('Positioning did not reach the free arc; this trial was not started.')
            rt.released();trial['preparation_rows']=trial['rows']
            arm(condition['pwm_limit_percent']);trial['rows']=segment
            contact=approach(side,speed,acceleration,report['stops'][str(side)])
            hold(dwell,'preload')
            travel(contact-side*math.radians(distance),'retreat');hold(2.,'settle')
            trial['complete']=True
        except RangeBoundary as error:trial['boundary']=str(error)
        rt.released();summarize(trial)
        # Table construction and publication happen only after native torque-off.
        run.view['manual_result']=dict(presentation(report),state='running')
        return trial

    if study:
        report.update(gain_study=True,reference_pwm_limit_percent=maximum/10,
            temporary_gain_scope='Matched model/setup saved between candidate groups; original restored after the study.')
        for index,condition in enumerate(study):
            if condition['gains']!=active_gains:
                rt.released()
                candidate=profile.decode(rt.current['body'][:profile.BODY_BYTES])
                candidate['initial_gains']=dict(condition['gains'])
                base=profile.encode(candidate)
                rt.save(base,'gain-study-'+str(index));rt.snapshot()
                if rt.current['body'][:profile.BODY_BYTES]!=base:
                    raise ValueError('Gain candidate readback does not match the requested model.')
                active_gains=dict(condition['gains'])
            for repeat,side in trial_order(index,f['stop_repeats']):execute_trial(condition,repeat,side)
        report['range_complete']=all(t['complete'] for t in report['trials'])
        report['assessment']='Gain comparison with baseline before and after; original profile restored at the end. Improvement at contact is not external-load qualification.'
        return

    # Locate at the largest selected ceiling, then qualify each lower ceiling
    # at the slowest motion. Only ordinary range boundaries are recoverable.
    qualified=[]
    for pwm in effort_levels:
        base=dict(conditions(f,pwm)[0],axis='effort',speed_deg_s=f['speed_levels_deg_s'][0])
        trials=[]
        for repeat in range(f['stop_repeats']):
            pair=[execute_trial(base,repeat,side) for side in (1,-1)];trials.extend(pair)
            if any(not t['complete'] or t.get('release_delay_ms') is None for t in pair):break
        if all(t['complete'] and t.get('release_delay_ms') is not None for t in trials):qualified.append(pwm)
    report['qualified_pwm_limits_percent']=qualified
    if not qualified:
        report['assessment']='No selected PWM limit completed contact and release in both directions. Recorded boundaries are retained; speed and acceleration sweeps were not attempted.'
        return
    selected=qualified[-1];report['reference_pwm_limit_percent']=selected
    matrix=conditions(f,selected)
    total=len(report['trials'])+len(matrix)*2*f['stop_repeats']
    for index,condition in enumerate(matrix):
        for repeat,side in trial_order(index,f['stop_repeats']):execute_trial(condition,repeat,side)
        run.progress('stop_contact',None,fraction=len(report['trials'])/total,message=f'Recorded {condition["axis"]} comparison.')
    report['range_complete']=True
    report['assessment']='Measured effort, speed, acceleration, distance and preload separately. Unreached conditions are range boundaries, not calibrated operating points. No coefficients changed.'


def presentation(report):
    f=report['fixture']
    fields=('speed_deg_s','acceleration_deg_s2','commanded_peak_speed_deg_s','effective_pwm_limit_percent','retreat_deg','hold_s','preload_pwm_percent','release_delay_ms',
            'release_relative_travel_deg','peak_after_retreat_deg','settling_s')
    def display(value):return '—' if value is None else f'{value:.3f}'.rstrip('0').rstrip('.')
    rows=[[[t['axis']+' '+('+' if t['side']>0 else '−')+str(t['repeat']),t.get('boundary','') if not t.get('complete') else
            (f"Velocity response {t['gains']['velocity_speed']}" if t.get('gains') else '')],
            *[[display(t.get(k)),''] for k in fields]] for t in report.get('trials',[])]
    return dict(id='stop_contact',title='Approach to stops',state='recorded',uid=report['uid'],
        profile_generation=report['profile_generation'],profile_body_crc32=report['profile_body_crc32'],fixture=dict(f),
        plot_artifact=report.get('plot_artifact'),
        facts=[['Fixture','Two stops with a free arc'],['Located arc',display(report.get('free_arc_deg'))+'°'],
            ['Maximum PWM ceiling',display(report.get('physical_pwm_limit',round(max(f['pwm_limits_percent'])*10))/10)+'%'],
            ['Reference PWM ceiling',display(report.get('reference_pwm_limit_percent'))+'%'],
            ['Profile changes',('Original restored' if report.get('profile_restore_verified') else 'Gain study in progress; original backed up') if report.get('gain_study') else 'None; saved gains and maps used'],['Output resolution',f'{COUNT_DEG:.5f}° per raw count']],
        trial_report=dict(title='Contact and release',completed_moves=sum(t.get('complete',False) for t in report.get('trials',[])),
            columns=['Condition / side / repeat','Speed limit (°/s)','Acceleration limit (°/s²)','Reference peak (°/s)','PWM limit (%)','Retreat (°)','Preload (s)','Measured PWM (%)','Release delay (ms)',
                     'Relative travel (°)','Peak after retreat (°)','Settling (s)'],rows=rows,
            note=report.get('assessment','')+' Release requires three samples beyond two output counts. Relative travel includes compliance. A dash means not observed; settling uses a two-count band for at least 200 ms.'))


def plots(report):
    names=('Motor / gearbox','Output','Target','Error','Relative travel','PWM','PWM ceiling','Reference velocity','Outer correction')
    series={n:dict(label=n,style='-',x=[],y=[]) for n in names}
    elapsed=0.;previous=None;generation=None
    for segment in report.get('segments',[]):
        if not segment:continue
        origin=segment[0]
        # A committed candidate reboots the MCU. Never subtract clocks across boots.
        current_generation=origin['receipt'].get('generation')
        if current_generation!=generation:previous=None
        generation=current_generation
        for s in series.values():
            if s['x']:s['x'].append(None);s['y'].append(None)
        for row in segment:
            r=row['receipt']
            if previous is not None:elapsed+=delta(r['cycle_tick'],previous)/CLOCK
            previous=r['cycle_tick']
            def add(name,tick,value):
                series[name]['x'].append(elapsed+raw_delta(tick,r['cycle_tick'],2**32)/CLOCK)
                series[name]['y'].append(value)
            out=math.degrees(row['output_rad']-report['center_rad'])
            add('Output',r['output_tick'],out)
            add('Motor / gearbox',r['motor_tick'],math.degrees(row['motor_rad']-origin['motor_rad']+origin['output_rad']-report['center_rad']))
            add('PWM',r['cycle_tick'],r['physical_pwm']/10)
            add('PWM ceiling',r['cycle_tick'],row['pwm_limit_percent'])
            add('Reference velocity',r['cycle_tick'],row['command_velocity_deg_s'])
            add('Outer correction',r['cycle_tick'],row.get('outer_correction_deg'))
            add('Relative travel',r['cycle_tick'],math.degrees(row['motor_rad']-origin['motor_rad']-row['output_rad']+origin['output_rad']))
            target=row.get('target_rad')
            add('Target',r['cycle_tick'],math.degrees(target-report['center_rad']) if target is not None else None)
            add('Error',r['output_tick'],math.degrees(row['output_rad']-target) if target is not None else None)
    def chart(title,unit,labels,lines=()):
        data=[series[n] for n in labels]
        if previous is not None:
            data += [dict(label=label,style='--',x=[0,elapsed],y=[value,value]) for label,value in lines]
        return dict(title=title,x_unit='s',y_unit=unit,series=data)
    result=[]
    if previous is not None:
        stops=[('Stop '+side,math.degrees(pos-report['center_rad'])) for side,pos in report.get('stops',{}).items()]
        result=[chart('Contact and release · shafts and target','°',('Motor / gearbox','Output','Target'),stops),
            chart('Tracking after contact','°',('Error',),(('Zero',0),('+2 counts',2*COUNT_DEG),('−2 counts',-2*COUNT_DEG))),
            chart('Relative motor/output displacement','°',('Relative travel',)),
            chart('Contact and release · physical PWM','%',('PWM','PWM ceiling')),
            chart('Contact and release · reference velocity','°/s',('Reference velocity',))]
        if any(v is not None for v in series['Outer correction']['y']):
            result.append(chart('Accumulated output-reference correction · not shaft movement','°',('Outer correction',)))
        trials=[t for t in report.get('trials',[]) if t.get('release_delay_ms') is not None]
        result.append(dict(title='Contact and release · observed delay',x_unit='trial',y_unit='ms',series=[
            dict(label='Positive stop' if side==1 else 'Negative stop',style='o',
                 x=[i+1 for i,t in enumerate(trials) if t['side']==side],
                 y=[t['release_delay_ms'] for t in trials if t['side']==side]) for side in (1,-1)]))
    return dict(schema=1,stage='stop_contact',upstream_revision=REVISION,plots=result,
        time_axis='Device time; reboot intervals between profile generations are omitted. Gaps separate ARM sessions. Motor is referred to the output and aligned once per session; relative travel includes compliance. Reference is matched by applied sequence. Sensor acquisition skew remains in the relative trace; it is not an exact dynamic backlash measurement.')
