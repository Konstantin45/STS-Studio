"""Optional source-firmware measurements. No profile writes or calibration bits."""
from dataclasses import asdict
import hashlib
import math
import statistics

import servoproject_archive as archive
import servoproject_profile as profile
from servoproject_output import ready,Skipped
from servoproject_runner import Observe,Stopped,cadence,delta
from research.servoproject_sts.adapter import SourceCycleRejected
from research.servoproject_sts.capture import source_tree,_definition,_compile

STAGES=('lever_load','fixed_output')
PULSE_SECONDS=.05
PULSE_LEASE_SECONDS=.06
PULSE_LEVELS=(10,20,30)
HOLD_SECONDS=6.


def fixture(args):
    stage=args.get('test_stage')
    expected={'lever_load':'lever','fixed_output':'clamped_output'}
    if stage not in expected or args.get('fixture')!=expected[stage]:
        raise ValueError('Select the matching manual measurement and fixture.')
    if args.get('release_supported') is not True:
        raise ValueError('Support the load before every torque-off preparation and release.')
    result=dict(type=expected[stage],release_supported=True)
    if stage=='fixed_output':
        if args.get('clamped') is not True:raise ValueError('Confirm that the output is secured to the housing.')
        return dict(result,clamped=True)
    for name in ('load_mass_g','lever_distance_mm'):
        value=args.get(name)
        if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
            raise ValueError('Record positive finite load mass and lever distance.')
        result[name]=value
    amplitude=args.get('amplitude_deg',3.)
    if type(amplitude) not in (int,float) or not math.isfinite(amplitude) or not 0<amplitude<=10:
        raise ValueError('Manual lever amplitude must be greater than zero and at most ten degrees.')
    result.update(amplitude_deg=amplitude,
        maximum_gravity_torque_nm=result['load_mass_g']/1000*9.80665*result['lever_distance_mm']/1000)
    return result


def signed_delta(value,origin,modulus):
    return (value-origin+modulus//2)%modulus-modulus//2


def _summary(values):
    return dict(median=statistics.median(values),minimum=min(values),maximum=max(values),
                span=max(values)-min(values))


def presentation(key,report):
    f=report['fixture'];facts=[['Fixture',f['type']],['Profile generation',str(report['profile_generation'])],
        ['Profile changes','None; measurement only']]
    if key=='lever_load':
        facts += [['Load',str(f['load_mass_g'])+' g'],['Lever distance',str(f['lever_distance_mm'])+' mm'],
                  ['Gravity torque upper bound',f"{f['maximum_gravity_torque_nm']:.4f} Nm; orientation dependent"]]
        columns=['Approach','Target','Output error median','Output error span','Observed PWM']
        rows=[[[str(h['approach']),'Centre' if h['at_center'] else 'Side'],
               [f"{math.degrees(h['rows'][-1]['commanded_target_rad']):.4f}°",'Source output frame'],
               [f"{math.degrees(h['output_error_rad']['median']):.5f}°",'Internal output feedback'],
               [f"{math.degrees(h['output_error_rad']['span']):.5f}°",str(h['raw_output_span_counts'])+' raw AS counts; 6-second hold'],
               [str(h['physical_pwm']['median']),'Physical /1000']] for h in report['holds']]
    else:
        facts += [['Requested pulse window','50 ms; 60 ms lease tail after last accepted command'],
                  ['Output guard','Two AS5600 counts']]
        columns=['Source PWM','Pair','Motor travel','Output equivalent','Meaning']
        rows=[[[str(p['level']),'/1023 nominal'],[str(p['repeat']+1),'Opposing directions'],
               [f"{p['motor_counts']:.1f}",'Raw MT14 counts'],
               [f"{p['output_equivalent_degrees']:.6f}°",'345:1 conversion'],
               ['Play + compliance','No gain fit']] for p in report['pairs']]
    return dict(id=key,title='Lever + weight' if key=='lever_load' else 'Clamped output',state='recorded',facts=facts,
        uid=report['uid'],profile_generation=report['profile_generation'],profile_body_crc32=report['profile_body_crc32'],
        fixture=dict(f),
        trial_report=dict(title='Manual measurement',columns=columns,rows=rows,note=report['assessment']))


def _lever(run,report,p):
    rt=run.runtime
    if p['initial_gains']['outer_speed']==0:
        raise ValueError('Qualify the final output-feedback controller before the loaded lever measurement.')
    helper,path=source_tree('Helper.py');ns={'math':math}
    _compile([_definition(helper,'SmoothMoveHandler')],ns,path)
    rt.arm(Observe(p['initial_gains']))
    servo=rt.source.servo;center=servo.getPosition(True)
    amplitude=math.radians(report['fixture']['amplitude_deg'])
    origin=rt.source.bus.last_receipt.output_raw
    move=ns['SmoothMoveHandler'](center,.4);frames=[]
    report.update(center_rad=center,holds=[],receipts=[],feedback='Original getPosition(True), corrected output frame',
                  settle_seconds=run.config['settle_time_s'],hold_seconds=HOLD_SECONDS,
                  torque_note='Mass times radius times gravity is an upper bound; actual torque varies with lever orientation.')

    def sample(target,velocity):
        servo.setReference(target,velocity,0)
        actual=servo.refPos/servo.positionUpscaling*servo.getScaling()+servo.getOffset()
        r=rt.cycle();row=dict(receipt=asdict(r),commanded_target_rad=actual,
            output_position_rad=servo.getPosition(True),motor_position_rad=servo.getPosition(False),
            original_output_error_rad=servo.getControlError(True),original_motor_error_rad=servo.getControlError(False))
        report['receipts'].append(row);frames.append(r)
        if abs(signed_delta(r.output_raw,origin,4096))*2*math.pi/4096>amplitude+math.radians(2):
            raise ValueError('Measured output left the bounded manual lever arc.')
        return r,row

    # Two approaches to the same centre, repeated three times; no map/gain fit.
    for index,side in enumerate((1,-1,1,-1,1,-1)):
        for target in (center+side*amplitude,center):
            move.set(target,.1)
            for _ in range(math.ceil(120/rt.period)):
                pos,velocity=move.getNextRef(rt.period);sample(pos,velocity)
                if pos==target and abs(velocity)<1e-12:break
            else:raise ValueError('Manual lever trajectory did not finish.')
            hold=dict(approach=side,at_center=target==center,rows=[],settling_rows=[]);report['holds'].append(hold)
            start=rt.source.bus.last_receipt.cycle_tick;hold_start=None
            while True:
                r,row=sample(target,0)
                if delta(r.cycle_tick,start)<run.config['settle_time_s']*6_000_000:
                    hold['settling_rows'].append(row);continue
                if hold_start is None:hold_start=r.cycle_tick
                hold['rows'].append(row)
                if delta(r.cycle_tick,hold_start)>=HOLD_SECONDS*6_000_000:break
            raw=[0]
            for a,b in zip(hold['rows'],hold['rows'][1:]):
                raw.append(raw[-1]+signed_delta(b['receipt']['output_raw'],a['receipt']['output_raw'],4096))
            hold['raw_output_span_counts']=max(raw)-min(raw)
            hold['output_error_rad']=_summary([v['output_position_rad']-v['commanded_target_rad'] for v in hold['rows']])
            hold['motor_control_error_rad']=_summary([v['original_motor_error_rad'] for v in hold['rows']])
            hold['physical_pwm']=_summary([v['receipt']['physical_pwm'] for v in hold['rows']])
        run.progress('lever_load',None,fraction=(index+1)/6,message='Loaded lever: approach '+str(index+1)+' of 6.')
    rt.released()
    report['cadence']=cadence(frames,rt.period,run.config['cadence_tolerance'])
    report['assessment']='Measured response under the recorded load; no automatic gain or backlash adjustment.'


def _fixed(run,report,p):
    rt=run.runtime;anchor=None
    period=min(run.config['acquisition_period_s'],run.config['drive_acquisition_period_s'])
    report.update(pulse_requested_seconds=PULSE_SECONDS,lease_tail_seconds=PULSE_LEASE_SECONDS,
        timing='Host ends each pulse; hardware lease limits continuation after the last accepted AE. Not a timed-pulse firmware opcode.',
        output_guard_counts=2,motor_baseline_guard_counts=24,trials=[],pairs=[])
    for level in PULSE_LEVELS:
        for repeat in range(3):
            endpoints={}
            for sign in (1,-1):
                trial=dict(level=level,sign=sign,repeat=repeat,baseline=[],pulse=[],zero=[],complete=False)
                report['trials'].append(trial)
                rt.arm(Observe(p['initial_gains']),period)
                # A new ARM begins released. Every pulse has its own measured baseline.
                rest=rt.observe(.2,record=trial['baseline'])
                if any(r.physical_pwm for r in rest):raise ValueError('Fixed-output baseline is not at zero PWM.')
                if anchor is None:anchor=rest[0].output_raw
                def stationary(rows):
                    if any(abs(signed_delta(r.output_raw,anchor,4096))>2 for r in rows):
                        raise ValueError('Clamped output moved beyond the two-count guard.')
                stationary(rest)
                baseline=[signed_delta(r.motor_unwrapped,rest[0].motor_unwrapped,2**32) for r in rest]
                if max(baseline)-min(baseline)>24:raise ValueError('Motor did not settle before the fixed-output pulse.')
                rt.source.bus.lease_ticks=min(rt.source.bus.lease_ticks,round(PULSE_LEASE_SECONDS*6_000_000))
                start=rest[-1].cycle_tick
                while True:
                    rt.source.servo.setOpenLoopControlSignal(sign*level,True)
                    r=rt.cycle();trial['pulse'].append(r);stationary((r,))
                    if delta(r.cycle_tick,start)>=PULSE_SECONDS*6_000_000:break
                # Preserve the powered endpoint before the release; do not substitute a relaxed sample.
                powered=[r for r in trial['pulse'] if r.physical_pwm and (r.motor_tick-r.pwm_tick)%2**32<2**31]
                if len(powered)<2:raise ValueError('Insufficient fresh powered motor samples for the fixed-output endpoint.')
                last=powered[-2:];base=last[0].motor_unwrapped
                endpoint=base+statistics.median(signed_delta(r.motor_unwrapped,base,2**32) for r in last)
                endpoints[sign]=endpoint
                trial.update(endpoint_motor_counts=endpoint,physical_pwm=last[-1].physical_pwm,
                    first_observed_pwm_tick=powered[0].pwm_tick,last_powered_motor_tick=last[-1].motor_tick,
                    observed_powered_ms=delta(last[-1].motor_tick,powered[0].pwm_tick)/6000)
                rt.source.servo.setOpenLoopControlSignal(0,True)
                trial['zero'].append(rt.cycle())
                rt.released();trial.update(complete=True,release_verified=True)
            travel=signed_delta(endpoints[1],endpoints[-1],2**32)
            report['pairs'].append(dict(level=level,repeat=repeat,motor_counts=travel,
                output_equivalent_degrees=abs(travel)*360/(16384*345)))
            run.progress('fixed_output',None,fraction=(len(report['pairs']))/9,message='Fixed output: pair '+str(len(report['pairs']))+' of 9.')
    report['assessment']='Opposing-load motor travel includes gear play, elastic compliance and fixture motion; not an isolated backlash value or gain fit.'


def perform(run,key):
    rt=run.runtime;p=profile.decode(rt.current['body'][:4844])
    report=run.metrics['manual_measurement']=dict(kind=key,uid=run.uid,fixture=fixture(run.args),complete=False,
        profile_generation=rt.current['generation'],profile_body_crc32=rt.current['body_crc32'],
        gains=p['initial_gains'],profile_changed=False)
    failure=None
    try:
        ready(run,'prepare','Confirm the fixture and support the load. Ready starts this manual measurement.',stage=key)
        (_lever if key=='lever_load' else _fixed)(run,report,p)
        rt.released();report['complete']=True
        run.view['manual_result']=presentation(key,report)
        ready(run,'review','Measurement recorded. Finish closes the report; no profile coefficients are changed.',stage=key)
    except BaseException as error:
        failure=error;raise
    finally:
        def save():
            if key=='fixed_output':
                for trial in report.get('trials',[]):
                    for field in ('baseline','pulse','zero'):trial[field]=[asdict(r) for r in trial[field]]
            archive.durable_json(run.directory/'manual-measurement.json',report)
        # asdict conversion is deferred until motion is released.
        rt._cleanup(key,failure,('manual-measurement.json',save))


def worker(run):
    """Run-owned diagnostic route: preserve existing device metadata verbatim."""
    rt=run.runtime;key=run.first;outcome='failed';message='Manual measurement did not finish.';before=None
    try:
        run.directory.mkdir(parents=True)
        archive.durable_json(run.directory/'request.json',run.args)
        if '_source_bytes' in run.config:
            raw=run.config['_source_bytes']
            if hashlib.sha256(raw).hexdigest()!=run.config['sha256']:
                raise ValueError('Configuration bytes changed before starting the worker.')
            archive.durable_bytes(run.directory/'configuration.json',raw)
        before,_=rt.snapshot()
        if run.expected_slot and hashlib.sha256(before).hexdigest()!=run.expected_slot:
            raise ValueError('Committed profile changed after the selected chain.')
        if profile.decode(rt.current['body'][:4844])['provenance']['chain_id']!=run.chain_id:
            raise ValueError('Selected calibration chain differs from the device profile.')
        run.view.update(phase=key,current_stage=key,manual_measurement=True)
        perform(run,key)
        outcome='recorded';message='Manual measurement recorded; profile and calibration-stage bits unchanged.'
    except Exception as error:
        outcome='skipped' if isinstance(error,Skipped) else 'stopped' if isinstance(error,Stopped) else 'failed'
        message=str(error)
        if isinstance(error,SourceCycleRejected):
            run.metrics['failure']=dict(stage=key,result=error.result,faults=error.faults,diagnostic=error.diagnostic)
    finally:
        run.view.pop('waiting_step',None)
        run.view['release_verified']=False
        try:
            rt.released();run.view['release_verified']=True
            if before is not None:
                after,_=rt.snapshot()
                if after!=before:raise ValueError('The profile changed during a read-only manual measurement.')
                run.checkpoint(after)
        except Exception as error:
            outcome='failed';message+=' Cleanup/readback: '+str(error)
        run.view.update(state=outcome,message=message,final_phase=key,manual_measurement=True)
        if 'manual_result' in run.view:run.view['manual_result']['state']=outcome
        if run.directory.is_dir():archive.durable_json(run.directory/'result.json',run.view)
