"""Bounded final dual-feedback qualification using the original ARM setup and moves."""
from dataclasses import asdict
import math
import statistics
import struct

import servoproject_archive as archive
import servoproject_profile as profile
from servoproject_runner import Observe,cadence,delta
from research.servoproject_sts.capture import source_tree,_definition,_compile


MAX_INERTIA=1+255/128
DEFAULTS=dict(inertia_margin=2.0,outer_speed=2,automatic=True,
              position_span_deg=30.0,speeds_deg_s=[5.0,20.0,50.0])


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
    if not number(out['position_span_deg']) or not 0<out['position_span_deg']<=360:
        raise ValueError('Qualification position span must be in (0,360] degrees.')
    speeds=out['speeds_deg_s']
    if (not isinstance(speeds,list) or len(speeds)!=3 or any(not number(v) or not 0<v<=180 for v in speeds)
            or speeds!=sorted(set(speeds))):
        raise ValueError('Supply three increasing qualification speeds in (0,180] degrees/s.')
    out['speeds_deg_s']=list(speeds)
    return out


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


def assess_motion(samples,requested,pwm_cap,motor_rad_per_count,output_rad_per_count):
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
    return dict(requested_peak_speed_deg_s=math.degrees(requested),commanded_peak_speed_deg_s=math.degrees(peak),
        measured_near_peak_speed_deg_s=math.degrees(measured),commanded_near_peak_speed_deg_s=math.degrees(reference),
        raw_output_near_peak_speed_deg_s=math.degrees(output_delta*output_rad_per_count/output_duration),
        observer_near_peak_speed_deg_s=math.degrees(statistics.fmean(s['velocity_rad_s'] for s in near)),
        speed_ratio=measured/reference,minimum_speed_ratio=.88,maximum_speed_ratio=1.12,
        physical_pwm_peak=max(abs(s['physical_pwm']) for s in samples),
        saturation_fraction=statistics.fmean(abs(s['physical_pwm'])>=pwm_cap for s in samples),
        attained=peak>=.88*requested and .88<=measured/reference<=1.12)


class ControlObserve(Observe):
    def send(self):
        super().send();self.servo.getControlError(False)


def measure(rt,selected,name):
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
        servo=rt.source.servo;center=servo.getPosition(True);half=math.radians(selected['position_span_deg'])/2
        first=rt.source.bus.last_receipt
        scale=p['output_scaling'];source_scale=servo.getScaling()
        motor_per_rad=1/(4*scale/345*source_scale)*(-1 if rt.native[18]&128 else 1)
        source_center=(center-servo.getOffset())/source_scale
        estimate=source_center/(16*scale) if scale>0 else (65535*abs(scale)-source_center)/(16*abs(scale))
        raw_output=first.output_raw+round((estimate-first.output_raw)/4096)*4096
        for key,anchor,factor in (('motor_limits',first.motor_unwrapped,motor_per_rad),
                                  ('output_limits',raw_output,1/(16*scale*source_scale))):
            lo,hi=rt.config['arm'][key]
            if any(not lo<anchor+offset*factor<hi for offset in (-half,half)):
                raise ValueError('Requested control window exceeds the explicit ARM '+key+'.')
        result.update(center_rad=center,targets_rad=[center-half,center,center+half],
                      arm_limits=rt.config['arm'],gains=p['initial_gains'])
        quantum=abs(16*scale*source_scale);cap=rt.config['arm']['pwm_max']
        start=first.cycle_tick;move=ns['SmoothMoveHandler'](center,.4);commands={}
        def cycle(pos,vel,phase):
            servo.setReference(pos,vel,0);r=rt.cycle();receipts.append(r)
            command_velocity=servo.refVel/servo.velocityUpscaling*source_scale
            row=dict(time_s=delta(r.cycle_tick,start)/6_000_000,phase=phase,
                requested_target_rad=pos,commanded_target_rad=servo.refPos/servo.positionUpscaling*source_scale+servo.getOffset(),
                commanded_velocity_rad_s=command_velocity,matched_reference_velocity_rad_s=commands.get(r.applied_sequence),
                output_rad=servo.getPosition(True),motor_rad=servo.getPosition(False),
                motor_control_error_rad=servo.getControlError(False),velocity_rad_s=servo.getVelocity(),
                physical_pwm=r.physical_pwm,output_raw=r.output_raw,receipt=asdict(r))
            if any(not math.isfinite(row[k]) for k in ('output_rad','motor_rad','motor_control_error_rad','velocity_rad_s')):
                raise ValueError('Nonfinite source feedback during qualification.')
            commands[r.sequence]=command_velocity
            rows.append(row);return row
        for speed_deg in selected['speeds_deg_s']:
            speed=math.radians(speed_deg)
            for target in (center-half,center+half,center-half,center):
                rt.run.progress('returns',None,message=f'Final control: {speed_deg:g} degrees/s, target {math.degrees(target):.2f} degrees.')
                motion=[];move.set(target,speed)
                for _ in range(math.ceil(120/rt.period)):
                    pos,vel=move.getNextRef(rt.period);motion.append(cycle(pos,vel,'motion'))
                    if pos==target and abs(vel)<1e-12:break
                else:raise EnvelopeRejected('Requested source trajectory did not finish inside 120 seconds.')
                commanded=motion[-1]['commanded_target_rad']
                hold=[];hold_start=motion[-1]['time_s']
                while True:
                    row=cycle(target,0,'settle' if not hold else 'hold')
                    elapsed=row['time_s']-hold_start
                    if elapsed>=rt.config['settle_time_s']:hold.append(row);row['phase']='hold'
                    if hold and row['time_s']-hold[0]['time_s']>=6:break
                leg=dict(target_rad=target,commanded_target_rad=commanded,motion=assess_motion(motion,speed,cap,1/motor_per_rad,16*scale*source_scale),
                    hold=assess_hold(hold,commanded,quantum,cap),hold_begin_s=hold[0]['time_s'],hold_end_s=hold[-1]['time_s'])
                legs.append(leg)
        result['cadence']=cadence(receipts,rt.period,rt.config['cadence_tolerance'])
        result['speed_reference']='Signed raw MT displacement / motor acquisition time, compared with quantized velocity of receipt.applied_sequence in the matched high-speed window. Observer velocity is diagnostic.'
        result['passed']=all(x['hold']['passed'] and x['motion']['attained'] for x in legs)
        result['assessment']='qualified' if result['passed'] else 'operating_envelope' if any(not x['motion']['attained'] for x in legs) else 'hold_quality'
        return result
    except BaseException as error:
        failure=error;result.update(error=str(error));raise
    finally:
        rt._cleanup(name,failure,(name+'-capture.json',lambda:archive.durable_json(
            rt.run.directory/(name+'-capture.json'),dict(result=result,samples=rows))))


def qualify(run):
    rt=run.runtime;before=rt.current['body'][:4844];selected=options(run.args.get('control_qualification'))
    if rt.setup is None:raise ValueError('Final dual feedback requires the pinned original ARM setup calculator.')
    choices=candidates(before,selected,rt.setup)
    evidence=run.metrics['source_control_qualification']=dict(settings=selected,candidates=[],qualified=False,
        method='Fixed bounded candidate order, exact original ARM gain setup, original SmoothMoveHandler.',
        claim='Only the measured bare-shaft position/speed envelope; not every parameter optimized or loaded stability.',
        loaded_verification='not_tested',original_profile_hex=before.hex())
    accepted=False;failure=None
    try:
        for i,choice in enumerate(choices):
            item={k:v for k,v in choice.items() if k!='body'};item.update(index=i+1,result='not_measured')
            evidence['candidates'].append(item)
            rt.released();rt.save(choice['body'],'final-control-'+str(i+1))
            measured=measure(rt,selected,'final-control-'+str(i+1));item.update(measurements=measured,result=measured['assessment'])
            run.steps['returns']['trial_report']=report(dict(gains=choice['gains'],measurements=measured))
            if measured['assessment']=='operating_envelope':
                raise EnvelopeRejected('Requested speed envelope was not attained; no gain retry or automatic acceptance.')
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
                try:rt.save(before,'final-control-restore')
                except Exception as error:
                    run.metrics['restoration_required']=str(error)
                    if failure is None:raise
            else:run.metrics['restoration_required']='Stopped or uncertain save; original final-control profile is archived.'


def report(evidence):
    chosen=evidence.get('measurements',{})
    gains=evidence.get('gains',{})
    deg=lambda x:f'{math.degrees(x):.4f} degrees'
    return dict(title='Final dual-feedback qualification',
        columns=['Target / speed','Measured speed','Output hold','Oscillation / PWM','Assessment'],
        note=f"Selected inertia {gains.get('inertia')}, outer speed {gains.get('outer_speed')}. "
             'Visible references: 2 AS counts median error and span over 6 seconds; signed speed ratio 88..112%. '
             'Internal feedback only. Loaded stability has not been tested; no claim that all parameters are optimized. '
             'Current hardware adapter ignores original damping requests and releases the driver gate for brake.',
        rows=[[[deg(x['target_rad']),str(x['motion']['requested_peak_speed_deg_s'])+' degrees/s requested'],
               [f"{x['motion']['measured_near_peak_speed_deg_s']:.2f} degrees/s",f"{x['motion']['speed_ratio']:.3f} matched ratio"],
               [deg(x['hold']['output_median_error_rad']),deg(x['hold']['median_limit_rad'])+' limit'],
               [deg(x['hold']['output_span_rad'])+' span',f"PWM peak {x['hold']['physical_pwm_peak']}; saturation {x['motion']['saturation_fraction']:.1%}"],
               ['Passed' if x['hold']['passed'] and x['motion']['attained'] else 'Not qualified','6-second hold']]
              for x in chosen.get('legs',[])])
