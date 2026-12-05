"""Bounded final dual-feedback qualification using the original ARM setup and moves."""
from dataclasses import asdict
import copy
import math
import statistics
import struct

import servoproject_archive as archive
import servoproject_profile as profile
from servoproject_runner import Observe,cadence,delta
from research.servoproject_sts.capture import source_tree,_definition,_compile
from research.servoproject_sts.adapter import DeviceClock,SourceLeaseExpired


MAX_INERTIA=1+255/128
DEFAULTS=dict(inertia_margin=2.0,outer_speed=2,automatic=True,
              position_span_deg=30.0,max_position_span_deg=120.0,speed_mode='measured',
              speeds_deg_s=[5.0,20.0,50.0],maximum_pwm=1000)
GUARDED_BUILD='31463ae3a6115827264d133361b0e0e4'
GUARDED_BUILDS={GUARDED_BUILD,'5aaac48cadf345845365db5659f12b36','370657d0d3d3ca9eec9b6b7e37e49e8f','6146dab727867fb1eccca1ddb629e80c','47fad58054af79341779ae6896179012','34bdf0268fc45b7ce0a0afab74f1bb77','57e2d15eac9298a2cd62ad129b44a3cb'}


class QualityRejected(ValueError):
    """Measured hold quality, distinct from a transport or live safety failure."""


class EnvelopeRejected(ValueError):
    """The requested motion envelope was not attained; do not tune gains around it."""


def options(value=None):
    if value is not None and (not isinstance(value,dict) or set(value)-DEFAULTS.keys()):
        raise ValueError('Unsupported final-control settings.')
    out=dict(DEFAULTS,**(value or {}))
    def number(v):return type(v) in (int,float) and math.isfinite(v)
    if not number(out['inertia_margin']) or not 1<=out['inertia_margin']<=MAX_INERTIA:
        raise ValueError('Inertia margin must be in 1..2.9921875.')
    out['inertia_margin']=math.ceil(out['inertia_margin']*128)/128
    if type(out['outer_speed']) is not int or not 1<=out['outer_speed']<=50:
        raise ValueError('Outer-loop speed must be an original GUI integer in 1..50.')
    if type(out['automatic']) is not bool:raise ValueError('Select automatic qualification explicitly.')
    if type(out['maximum_pwm']) is not int or not 1<=out['maximum_pwm']<=1000:
        raise ValueError('Maximum physical PWM allowance must be an integer in 1..1000.')
    if not number(out['position_span_deg']) or not 0<out['position_span_deg']<=360:
        raise ValueError('Qualification position span must be in (0,360] degrees.')
    if not number(out['max_position_span_deg']) or not out['position_span_deg']<=out['max_position_span_deg']<=360:
        raise ValueError('Maximum adaptive span must be between the position span and 360 degrees.')
    if out['speed_mode'] not in ('measured','requested'):raise ValueError('Select measured or requested speeds.')
    speeds=out['speeds_deg_s']
    if (not isinstance(speeds,list) or not 2<=len(speeds)<=8 or any(not number(v) or not 0<v<=1000 for v in speeds)
            or speeds!=sorted(set(speeds))):
        raise ValueError('Supply two to eight increasing qualification speeds in (0,1000] degrees/s.')
    if out['speed_mode']=='measured':out.pop('speeds_deg_s')
    else:out['speeds_deg_s']=list(speeds)
    return out


def range_seed(bounds):
    """A bidirectional short-burst tail is a search seed, never a qualified maximum."""
    trials=bounds.get('trials',[])
    for level in sorted({t['level'] for t in trials},reverse=True):
        groups=[[abs(t['motion']['tail_motor_speed_deg_s']) for t in trials
                 if t['level']==level and t['sign']==sign and t.get('speed_evidence_complete')
                 and t.get('complete') and t.get('moved') and math.isfinite(t.get('motion',{}).get('tail_motor_speed_deg_s',math.nan))]
                for sign in (-1,1)]
        if all(len(g)>=3 for g in groups):
            seed=min(statistics.median(g) for g in groups)
            if seed>0:return seed,level
    raise ValueError('Measured qualification needs completed bidirectional Range tail evidence.')


def sweep_plan(speed,selected,quantum_deg):
    """Small local sweeps at slow speeds; enough full-leg distance for original .4 timing."""
    half=selected['position_span_deg']/2
    if speed<=5:
        span=max(4*quantum_deg,2*speed)
        anchors=(-half+span/2,0,half-span/2) if span<2*half else (0,)
        return [(anchor-span/2,anchor+span/2) for anchor in anchors]
    span=max(selected['position_span_deg'],1.2*speed*.8/math.pi)
    return [(-span/2,span/2)]


def next_speed(tested,seed,ceiling):
    """At most eight deterministic points, with bounded refinement at the first upper miss."""
    if len(tested)>=8:return None
    seen=[x['requested_speed_deg_s'] for x in tested]
    initial=sorted(set(min(ceiling,x) for x in (.2,1,max(1,seed/2),seed)))
    passed=[x['requested_speed_deg_s'] for x in tested if x['attained']]
    upper=[x['requested_speed_deg_s'] for x in tested if not x['attained'] and passed and x['requested_speed_deg_s']>max(passed)]
    if upper:
        lo,hi=max(passed),min(upper)
        if hi-lo<=max(.2,.05*lo):return None
        return (lo+hi)/2
    for value in initial:
        if value not in seen:return value
    value=min(ceiling,max(seen)*1.5)
    return value if value>max(seen) else None


def candidates(body,selected,derive):
    p=profile.decode(body);g=p['initial_gains']
    if selected['outer_speed']>=g['position_speed']:
        raise ValueError('Outer-loop speed must remain below the original position-loop speed.')
    margin=selected['inertia_margin'];higher=min(MAX_INERTIA,margin+.5)
    pairs=[(margin,selected['outer_speed'])]
    if selected['automatic']:pairs.extend(((higher,selected['outer_speed']),(higher,max(1,selected['outer_speed']//2))))
    result=[]
    for inertia,outer in dict.fromkeys(pairs):
        candidate=profile.decode(body)
        candidate['initial_gains'].update(inertia=inertia,outer_speed=outer)
        candidate['provenance']['stage_mask']&=~(64|128)
        raw=profile.encode(candidate);setup=derive(raw)
        if not isinstance(setup,bytes) or len(setup)!=48:raise ValueError('Exact original ARM setup is required.')
        values=struct.unpack('<10fIi',setup)
        if not all(math.isfinite(v) for v in values[:10]) or values[4]<=0 or not 0<values[11]<512:
            raise ValueError('Original setup did not enable the outer/complementary feedback.')
        result.append(dict(body=raw,gains=candidate['initial_gains'],setup_hex=setup.hex(),
                           outer_coefficient=values[4],complementary_a=values[11],cycle_us=values[10]))
    return result


def _rms(values):return math.sqrt(statistics.fmean(v*v for v in values))


def actuator_ceiling(table,cap):
    """Exact board_pwm_value integers, for classifying its reachable capped duty."""
    values=[]
    for nominal in range(1024):
        t=nominal*255;i=min(t//1023,254);t-=i*1023
        value=(table[i]*(1023-t)+table[i+1]*t+511)//1023
        duty=(value*1000+511)//1023
        if duty<=min(cap,970):values.append(duty)
    return max(values)


def assess_hold(samples,target,quantum,pwm_cap):
    if len(samples)<20 or any(not math.isfinite(s[k]) for s in samples for k in
            ('output_rad','motor_rad','motor_control_error_rad','velocity_rad_s','physical_pwm')):
        raise ValueError('Finite paired hold measurements are required.')
    errors=[s['output_rad']-target for s in samples]
    motor=[s['motor_rad']-target for s in samples]
    raw=[0]
    for a,b in zip(samples,samples[1:]):raw.append(raw[-1]+((b['output_raw']-a['output_raw']+2048)%4096-2048))
    bound=2*quantum;median=statistics.median(errors);span=max(errors)-min(errors)
    raw_span=max(raw)-min(raw)
    return dict(output_median_error_rad=median,output_rms_error_rad=_rms(errors),
        output_maximum_error_rad=max(map(abs,errors)),output_span_rad=span,raw_output_span_counts=raw_span,
        uncompensated_motor_target_offset_rad=statistics.median(motor),
        original_motor_control_rms_rad=_rms([s['motor_control_error_rad'] for s in samples]),
        velocity_rms_rad_s=_rms([s['velocity_rad_s'] for s in samples]),
        physical_pwm_peak=max(abs(s['physical_pwm']) for s in samples),
        physical_pwm_rms=_rms([s['physical_pwm'] for s in samples]),
        saturation_fraction=statistics.fmean(abs(s['physical_pwm'])>=pwm_cap for s in samples),
        median_limit_rad=bound,span_limit_rad=bound,raw_span_limit_counts=2,
        passed=abs(median)<=bound and span<=bound and raw_span<=2)


def _extend_hold(item,hold,read,target,quantum,pwm_cap):
    first_end=hold[-1]['time_s'];start=0;last_check=first_end
    settling=item['settling']=dict(extra_observation_s=0.,maximum_extra_s=6.,reason=None)
    if item['hold']['passed']:return
    settling.update(reason='Initial full six-second window exceeded the unchanged hold limits.',
        initial_hold=dict(begin_s=hold[0]['time_s'],end_s=first_end,samples=len(hold),assessment=item['hold']))
    while hold[-1]['time_s']-first_end<6:
        row=read();hold.append(row)
        settling['extra_observation_s']=row['time_s']-first_end
        # Retain the sample at/before the boundary: never assess a shorter suffix.
        while start+1<len(hold) and row['time_s']-hold[start+1]['time_s']>=6:start+=1
        if row['time_s']-last_check<.25 and settling['extra_observation_s']<6:continue
        last_check=row['time_s']
        item.update(hold=assess_hold(hold[start:],target,quantum,pwm_cap),
                    hold_begin_s=hold[start]['time_s'],hold_end_s=row['time_s'])
        if item['hold']['passed']:break


def assess_motion(samples,requested,pwm_cap,motor_rad_per_count,output_rad_per_count,velocity_quantum=0):
    if len(samples)<2:raise ValueError('Motion measurements are missing.')
    peak=max(abs(s['commanded_velocity_rad_s']) for s in samples)
    near=[s for s in samples if s['matched_reference_velocity_rad_s'] is not None
          and abs(s['matched_reference_velocity_rad_s'])>=.8*peak]
    if len(near)<2 or peak<=0:raise ValueError('The source trajectory has no measured high-speed window.')
    duration=delta(near[-1]['receipt']['motor_tick'],near[0]['receipt']['motor_tick'])/6_000_000
    if duration<=0:raise ValueError('Raw motor acquisitions did not advance in the speed window.')
    motor_delta=((near[-1]['receipt']['motor_unwrapped']-near[0]['receipt']['motor_unwrapped']+2**31)%2**32)-2**31
    measured=motor_delta*motor_rad_per_count/duration
    reference=sum((a['matched_reference_velocity_rad_s']+b['matched_reference_velocity_rad_s'])/2*
                  delta(b['receipt']['motor_tick'],a['receipt']['motor_tick'])/6_000_000
                  for a,b in zip(near,near[1:]))/duration
    if reference==0:raise ValueError('A speed window cannot mix opposing references.')
    output_delta=sum((b['output_raw']-a['output_raw']+2048)%4096-2048 for a,b in zip(near,near[1:]))
    output_duration=delta(near[-1]['receipt']['output_tick'],near[0]['receipt']['output_tick'])/6_000_000
    if output_duration<=0:raise ValueError('Raw output acquisitions did not advance in the speed window.')
    quantized=round(requested/velocity_quantum)*velocity_quantum if velocity_quantum else requested
    return dict(requested_peak_speed_deg_s=math.degrees(requested),quantized_requested_peak_speed_deg_s=math.degrees(quantized),commanded_peak_speed_deg_s=math.degrees(peak),
        measured_near_peak_speed_deg_s=math.degrees(measured),commanded_near_peak_speed_deg_s=math.degrees(reference),
        raw_output_near_peak_speed_deg_s=math.degrees(output_delta*output_rad_per_count/output_duration),
        observer_near_peak_speed_deg_s=math.degrees(statistics.fmean(s['velocity_rad_s'] for s in near)),
        original_output_tracking_rms_rad=_rms([s['output_control_error_rad'] for s in samples]),
        original_output_tracking_max_rad=max(abs(s['output_control_error_rad']) for s in samples),
        speed_ratio=measured/reference,minimum_speed_ratio=.88,maximum_speed_ratio=1.12,
        near_peak_samples=len(near),near_peak_saturation_fraction=statistics.fmean(abs(s['physical_pwm'])>=pwm_cap for s in near),
        actuator_pwm_ceiling=pwm_cap,
        physical_pwm_peak=max(abs(s['physical_pwm']) for s in samples),
        saturation_fraction=statistics.fmean(abs(s['physical_pwm'])>=pwm_cap for s in samples),
        attained=quantized>0 and peak>=.88*quantized and .88<=measured/reference<=1.12)


class ControlObserve(Observe):
    def send(self):
        super().send();self.servo.getControlError(False);self.servo.getControlError(True)


def measure(rt,selected,name,*,search_seed=None):
    """Same source trajectory/feedback runner for one immutable profile; no saves."""
    p=profile.decode(rt.current['body'][:4844]);rows=[];receipts=[];legs=[];failure=None
    result=dict(legs=legs,passed=False,fixture=rt.run.args.get('fixture','bare'),
        hold_seconds=6.0,settle_seconds=rt.config['settle_time_s'],
        mechanical_accuracy='Internal encoder feedback only; no external angular reference.',
        loaded_verification='not_tested',position_span_deg=selected['position_span_deg'])
    helper,path=source_tree('Helper.py');ns={'math':math}
    _compile([_definition(helper,'SmoothMoveHandler')],ns,path)
    try:
        rt.arm(ControlObserve(p['initial_gains']),min(rt.config['acquisition_period_s'],rt.config['drive_acquisition_period_s']))
        servo=rt.source.servo;center=servo.getPosition(True)
        first=rt.source.bus.last_receipt
        scale=p['output_scaling'];source_scale=servo.getScaling()
        motor_per_rad=1/(4*scale/345*source_scale)*(-1 if rt.native[18]&128 else 1)
        source_center=(center-servo.getOffset())/source_scale
        estimate=source_center/(16*scale) if scale>0 else (65535*abs(scale)-source_center)/(16*abs(scale))
        raw_output=first.output_raw+round((estimate-first.output_raw)/4096)*4096
        limits=[]
        for key,anchor,factor in (('motor_limits',first.motor_unwrapped,motor_per_rad),
                                  ('output_limits',raw_output,1/(16*scale*source_scale))):
            lo,hi=rt.config['arm'][key]
            limits.append(sorted(((lo-anchor)/factor,(hi-anchor)/factor)))
        allowed_lo=max(v[0] for v in limits);allowed_hi=min(v[1] for v in limits)
        result.update(center_rad=center,arm_limits=rt.config['arm'],gains=p['initial_gains'])
        quantum=abs(16*scale*source_scale);cap=actuator_ceiling(p['pwm'],rt.config['arm']['pwm_max'])
        seed,level=range_seed(rt.run.metrics.get('source_range',{})) if selected['speed_mode']=='measured' else (min(selected['speeds_deg_s']),None)
        if search_seed is not None:seed=max(seed,search_seed)
        ceiling=math.degrees(min(p['maximum_velocity']*abs(source_scale),32767/servo.velocityUpscaling*abs(source_scale)))
        identity=getattr(rt,'identity',{})
        guarded=identity.get('build_id') in GUARDED_BUILDS
        # The conservative age bound is not a measurement of every internal acquisition gap.
        gap_s=.0015 if guarded else rt.config['arm'].get('sensor_age_ticks',18000)/6_000_000
        alias_ceiling=180/345/gap_s
        ceiling=min(ceiling,math.nextafter(alias_ceiling,0))
        seed=min(seed,ceiling)
        envelope=result['envelope']=dict(attained_requested_speeds_deg_s=[],measured_speed_range_deg_s=[],
            boundaries=[],tested_position_span_deg=0,full_physical_range_verified=False,
            coverage='Discrete bidirectional speed points, not every intervening speed.',
            search_seed_deg_s=seed,search_seed_pwm=level,source_request_ceiling_deg_s=ceiling,
            search_seed_origin='Prior measured closed-loop point' if search_seed is not None else 'Range short-burst tail',
            effective_pwm_max=rt.config['arm']['pwm_max'],maximum_pwm=selected['maximum_pwm'],actuator_pwm_ceiling=cap,
            acquisition_guard=dict(build_id=identity.get('build_id'),ticks=9000 if guarded else None,
                kind='enforced_window' if guarded else 'not_identified',measured_max_gap_s=None),
            seed_limitation='Short-burst Range tail is only the initial search point, not a sustainable maximum.')
        tested=result['speed_points']=[];boundaries=envelope['boundaries']
        clock=DeviceClock(6_000_000);clock.observe(first.cycle_tick)
        move=ns['SmoothMoveHandler'](center,.4);commands={}
        def cycle(pos,vel,phase):
            servo.setReference(pos,vel,0);r=rt.cycle();receipts.append(r)
            command_velocity=servo.refVel/servo.velocityUpscaling*source_scale
            row=dict(time_s=clock.observe(r.cycle_tick),phase=phase,
                requested_target_rad=pos,commanded_target_rad=servo.refPos/servo.positionUpscaling*source_scale+servo.getOffset(),
                commanded_velocity_rad_s=command_velocity,matched_reference_velocity_rad_s=commands.get(r.applied_sequence),
                output_rad=servo.getPosition(True),motor_rad=servo.getPosition(False),
                motor_control_error_rad=servo.getControlError(False),output_control_error_rad=servo.getControlError(True),velocity_rad_s=servo.getVelocity(),
                physical_pwm=r.physical_pwm,output_raw=r.output_raw,receipt=asdict(r))
            if any(not math.isfinite(row[k]) for k in ('output_rad','motor_rad','motor_control_error_rad','output_control_error_rad','velocity_rad_s')):
                raise ValueError('Nonfinite source feedback during qualification.')
            commands[r.sequence]=command_velocity
            rows.append(row);return row
        def leg(offset,speed_deg,qualifying):
            target=center+math.radians(offset);speed=math.radians(speed_deg)
            rt.run.progress('returns',None,message=f"Final control: PWM ceiling {rt.config['arm']['pwm_max']}/1000, {speed_deg:g} degrees/s, target {math.degrees(target):.2f} degrees.")
            motion=[];move.set(target,speed)
            for _ in range(math.ceil(120/rt.period)):
                pos,vel=move.getNextRef(rt.period);motion.append(cycle(pos,vel,'motion' if qualifying else 'positioning'))
                if pos==target and abs(vel)<1e-12:break
            else:raise EnvelopeRejected('Requested source trajectory did not finish inside 120 seconds.')
            commanded=motion[-1]['commanded_target_rad'];hold=[];hold_start=motion[-1]['time_s']
            while True:
                row=cycle(target,0,'settle' if not hold else 'hold')
                if row['time_s']-hold_start>=rt.config['settle_time_s']:hold.append(row);row['phase']='hold'
                if hold and row['time_s']-hold[0]['time_s']>=6:break
            item=dict(target_rad=target,commanded_target_rad=commanded,qualifying_motion=qualifying,
                hold=assess_hold(hold,commanded,quantum,cap),hold_begin_s=hold[0]['time_s'],hold_end_s=hold[-1]['time_s'])
            legs.append(item)
            _extend_hold(item,hold,lambda:cycle(target,0,'hold'),commanded,quantum,cap)
            if qualifying:item['motion']=assess_motion(motion,speed,cap,1/motor_per_rad,16*scale*source_scale,abs(source_scale)/servo.velocityUpscaling)
            rt.run.progress('returns',None,trial_report=report(dict(gains=p['initial_gains'],measurements=result)),
                message=f"Returns: {len(legs)} measured moves; {speed_deg:g} degrees/s, hold recorded.")
            return item
        positioning_speed=min(20,max(1,seed/2),ceiling)
        while True:
            speed_deg=(next_speed(tested,seed,ceiling) if selected['speed_mode']=='measured' else
                selected['speeds_deg_s'][len(tested)] if len(tested)<len(selected['speeds_deg_s']) else None)
            if speed_deg is None:break
            if speed_deg>ceiling:
                boundaries.append(dict(requested_speed_deg_s=speed_deg,kind='source_limit',reason='Original model, wire velocity or acquisition-window request ceiling.'));break
            pairs=sweep_plan(speed_deg,selected,math.degrees(quantum))
            offsets=[v for pair in pairs for v in pair]
            if (max(offsets)-min(offsets)>selected['max_position_span_deg'] or
                    not allowed_lo<math.radians(min(offsets))<math.radians(max(offsets))<allowed_hi):
                boundaries.append(dict(requested_speed_deg_s=speed_deg,kind='travel',reason='Full reciprocal leg needs more than the configured adaptive window or available ARM headroom.'));break
            envelope['tested_position_span_deg']=max(envelope['tested_position_span_deg'],max(offsets)-min(offsets))
            point=dict(requested_speed_deg_s=speed_deg,attained=False,leg_indices=[]);tested.append(point)
            hold_failed=False
            for left,right in pairs:
                if not leg(left,positioning_speed,False)['hold']['passed']:hold_failed=True;break
                for target in (right,left):
                    item=leg(target,speed_deg,True);point['leg_indices'].append(len(legs)-1)
                    if not item['hold']['passed']:hold_failed=True;break
                if hold_failed:break
            if hold_failed:break
            point['attained']=all(legs[i]['motion']['attained'] for i in point['leg_indices'])
            if not point['attained']:
                boundaries.append(dict(requested_speed_deg_s=speed_deg,kind='tracking',reason='Signed raw speed outside the visible 88..112% Studio reference or requested peak not reached.'))
            if not leg(0,positioning_speed,False)['hold']['passed']:break
        envelope['attained_requested_speeds_deg_s']=[x['requested_speed_deg_s'] for x in tested if x['attained']]
        attained=[abs(legs[i]['motion']['measured_near_peak_speed_deg_s']) for x in tested if x['attained'] for i in x['leg_indices']]
        if attained:envelope['measured_speed_range_deg_s']=[min(attained),max(attained)]
        if len(tested)==8:boundaries.append(dict(requested_speed_deg_s=tested[-1]['requested_speed_deg_s'],kind='budget',reason='Eight requested speeds tested; higher speeds remain unqualified.'))
        elif tested and max(x['requested_speed_deg_s'] for x in tested)>=ceiling:
            boundaries.append(dict(requested_speed_deg_s=ceiling,kind='source_limit',reason='Reached the model, wire or acquisition-window request ceiling; no higher-speed claim.'))
        result['cadence']=cadence(receipts,rt.period,rt.config['cadence_tolerance'])
        result['speed_reference']='Signed raw MT displacement / motor acquisition time, compared with quantized velocity of receipt.applied_sequence in the matched high-speed window. Observer velocity is diagnostic.'
        stable=bool(legs) and all(x['hold']['passed'] for x in legs)
        result['passed']=stable and len(envelope['attained_requested_speeds_deg_s'])>=2
        result['assessment']=('qualified_limited' if boundaries else 'qualified') if result['passed'] else 'operating_envelope' if stable else 'hold_quality'
        return result
    except BaseException as error:
        failure=error;result.update(error=str(error));raise
    finally:
        rt._cleanup(name,failure,(name+'-capture.json',lambda:archive.durable_json(
            rt.run.directory/(name+'-capture.json'),dict(result=result,samples=rows))))


def saturation_boundary(measured):
    """Raise power only for a measured upper deficit at the actual actuator ceiling."""
    if not measured.get('passed'):return None
    highest=max(measured.get('envelope',{}).get('attained_requested_speeds_deg_s',[]),default=0)
    for point in measured.get('speed_points',[]):
        if point['attained'] or point['requested_speed_deg_s']<=highest:continue
        for index in point['leg_indices']:
            m=measured['legs'][index]['motion']
            if (0<m['speed_ratio']<.88 and m['commanded_peak_speed_deg_s']>=.88*m['quantized_requested_peak_speed_deg_s']
                    and m['near_peak_samples']>=3 and m['near_peak_saturation_fraction']>=.5):
                return dict(requested_speed_deg_s=point['requested_speed_deg_s'],leg_index=index,
                    speed_ratio=m['speed_ratio'],saturation_fraction=m['near_peak_saturation_fraction'],
                    actuator_pwm_ceiling=m['actuator_pwm_ceiling'])
    return None


def qualify(run):
    rt=run.runtime;before=rt.current['body'][:4844];native_before=rt.native
    selected=options(run.args.get('control_qualification'));entry_cap=rt.config['arm']['pwm_max']
    environment_before=copy.deepcopy(run.metrics.get('effective_environment'))
    if selected['maximum_pwm']<entry_cap:raise ValueError('Maximum PWM allowance is below the saved effective ceiling.')
    prior=run.metrics.get('source_control_qualification',{}).get('measurements',{}).get('envelope',{})
    seed=max(prior.get('attained_requested_speeds_deg_s',[]),default=None)
    if rt.setup is None:raise ValueError('Final dual feedback requires the pinned original ARM setup calculator.')
    choices=candidates(before,selected,rt.setup)
    evidence=run.metrics['source_control_qualification']=dict(settings=selected,candidates=[],qualified=False,
        method='Fixed bounded candidate order, exact original ARM gain setup, original SmoothMoveHandler.',
        claim='Only the measured bare-shaft position/speed envelope; not every parameter optimized or loaded stability.',
        loaded_verification='not_tested',original_profile_hex=before.hex(),original_native49_hex=native_before.hex(),
        original_pwm_max=entry_cap,maximum_pwm=selected['maximum_pwm'],
        power_extension='Only an upper tracking deficit with at least half the high-speed samples at the reachable duty ceiling. Higher PWM uses original extrapolated LUT/model until measured.')
    accepted=False;failure=None
    def install(raw,purpose,cap):
        native=bytearray(native_before);native[16:18]=cap.to_bytes(2,'little')
        rt.released();rt.save(raw,purpose,native49=bytes(native))
        rt.config['arm']['pwm_max']=cap
        if environment_before is not None or cap!=entry_cap:
            old=environment_before or {}
            run.metrics['effective_environment']=dict(base_configuration_sha256=rt.config['sha256'],
                base_pwm_max=old.get('base_pwm_max',entry_cap),effective_pwm_max=cap,
                native_fields=['R16_R17_maximum_torque'],current_limit_native=int.from_bytes(native[28:30],'little'),
                method='Acknowledged whole SP4 write/reboot; next snapshot reconciles saved native and effective ARM ceiling.')
        else:run.metrics.pop('effective_environment',None)
    try:
        for i,choice in enumerate(choices):
            item={k:v for k,v in choice.items() if k!='body'};item.update(index=i+1,result='not_measured',cap_trials=[])
            evidence['candidates'].append(item)
            cap=entry_cap;candidate_seed=seed
            while True:
                name=f'final-control-{i+1}-pwm-{cap}'
                trial=dict(requested_pwm_max=cap,result='write_pending');item['cap_trials'].append(trial)
                run.begin_stage('returns')
                install(choice['body'],name,cap)
                trial.update(effective_pwm_max=cap,result='not_measured')
                for attempt in range(2):
                    capture_name=name if not attempt else name+'-attempt-2'
                    cleanup_count=len(run.metrics.get('cleanup_errors',[]))
                    try:
                        measured=measure(rt,selected,capture_name,search_seed=candidate_seed)
                        break
                    except SourceLeaseExpired as error:
                        trial.setdefault('interrupted_attempts',[]).append(dict(
                            capture=capture_name+'-capture.json',elapsed_s=error.elapsed,lease_s=error.lease))
                        if attempt or run.stop.is_set() or len(run.metrics.get('cleanup_errors',[]))!=cleanup_count:raise
                        rt.check();rt.released()
                        run.begin_stage('returns')
                trial.update(measurements=measured,result=measured['assessment'])
                item.update(measurements=measured,result=measured['assessment'])
                run.steps['returns']['trial_report']=report(dict(gains=choice['gains'],measurements=measured))
                bundle=plots(measured)
                if bundle['plots']:run.plots('returns',bundle)
                cause=saturation_boundary(measured)
                next_caps=[min(v,selected['maximum_pwm']) for v in (500,700,1000) if min(v,selected['maximum_pwm'])>cap]
                if not cause or not next_caps:break
                if measured['envelope']['acquisition_guard']['build_id'] not in GUARDED_BUILDS:
                    trial['extension_blocked']='No identified acquisition-window guard.';break
                trial['extension_reason']=cause
                candidate_seed=cause['requested_speed_deg_s'];cap=min(next_caps)
            if measured['assessment']=='operating_envelope':
                raise EnvelopeRejected('Fewer than two bidirectional speeds qualified; the recorded boundary is not a gain-tuning result.')
            if not measured['passed']:continue
            evidence.update(qualified=True,selected_candidate=i+1,gains=choice['gains'],
                outer_coefficient=choice['outer_coefficient'],complementary_a=choice['complementary_a'],measurements=measured)
            accepted=True;return measured
        raise QualityRejected('No bounded candidate met the visible output hold criteria; no candidate accepted.')
    except BaseException as error:
        failure=error;evidence['error']=str(error);raise
    finally:
        rt._cleanup('final-control',failure)
        if not accepted:
            if not rt.install_pending and not run.stop.is_set():
                try:
                    rt.save(before,'final-control-restore',native49=native_before)
                    rt.config['arm']['pwm_max']=entry_cap
                    if environment_before is None:run.metrics.pop('effective_environment',None)
                    else:run.metrics['effective_environment']=environment_before
                except Exception as error:
                    run.metrics['restoration_required']=str(error)
                    if failure is None:raise
            else:run.metrics['restoration_required']='Stopped or uncertain save; original final-control profile is archived.'


def report(evidence):
    chosen=evidence.get('measurements',{})
    gains=evidence.get('gains',{})
    deg=lambda x:f'{math.degrees(x):.4f} degrees'
    rows=[]
    for x in chosen.get('legs',[]):
        m=x.get('motion');h=x['hold']
        rows.append([[deg(x['target_rad']),str(m['requested_peak_speed_deg_s'])+' degrees/s requested' if m else 'Positioning only'],
            [f"{m['measured_near_peak_speed_deg_s']:.3f} degrees/s",f"{m['speed_ratio']:.3f} matched ratio"] if m else ['Excluded from speed assessment','6-second hold still assessed'],
            [deg(h['output_median_error_rad']),deg(h['median_limit_rad'])+' limit'],
            [deg(h['output_span_rad'])+' span',f"PWM peak {h['physical_pwm_peak']}; saturation {m['saturation_fraction'] if m else h['saturation_fraction']:.1%}"],
            ['Passed' if h['passed'] and (not m or m['attained']) else 'Outside reference',
             deg(m['original_output_tracking_rms_rad'])+' moving output RMS' if m else 'Positioning']])
    for b in chosen.get('envelope',{}).get('boundaries',[]):
        rows.append([[f"{b['requested_speed_deg_s']:.3f} degrees/s",b['kind']],[],[],[],['Search boundary' if b['kind'] in ('budget','source_limit') else 'Unqualified point',b['reason']]])
    return dict(title='Final dual-feedback qualification',completed_moves=len(chosen.get('legs',[])),
        columns=['Target / speed','Measured speed','Output hold','Oscillation / PWM','Assessment'],
        note=f"Tested inertia {gains.get('inertia')}, outer speed {gains.get('outer_speed')}. "
             'Studio supervisory references, not upstream automatic criteria: 2 AS counts median error and span over 6 seconds; signed speed ratio 88..112%. '
             'Stable feedback remains active within the recorded usable envelope; a higher speed boundary is not whole-range qualification. '
             'Internal feedback only. Loaded stability has not been tested; no claim that all parameters are optimized. '
             'Current hardware adapter ignores original damping requests and releases the driver gate for brake.',
        rows=rows)


def plots(measured):
    """Independent measured legs, never a synthetic continuous trajectory."""
    legs=[x for x in measured.get('legs',[]) if x.get('qualifying_motion')]
    charts=[]
    for title,section,key in (('Moving output error vs measured speed','motion','original_output_tracking_rms_rad'),
                              ('Settled output median error vs measured speed','hold','output_median_error_rad'),
                              ('Settled output span vs measured speed','hold','output_span_rad')):
        if legs:charts.append(dict(title=title,x_unit='measured degrees/s',y_unit='degrees',series=[dict(
            label='Measured reciprocal legs',style='.',x=[x['motion']['measured_near_peak_speed_deg_s'] for x in legs],
            y=[math.degrees(x[section][key]) for x in legs])]))
    return dict(schema=1,stage='returns',upstream_revision=profile.REVISION,plots=charts,
                time_axis='Independent signed raw-speed/accuracy pairs; internal feedback, not external angular accuracy.')
