"""Optional measurements; explicit gain comparisons restore the original profile."""
from dataclasses import asdict
import hashlib
import math
import statistics

import servoproject_archive as archive
import servoproject_profile as profile
import servoproject_slot as slot
from calibration_plot_artifacts import publish
from servoproject_output import ready,Skipped
from servoproject_runner import Observe,Stopped,cadence,delta
from research.servoproject_sts.adapter import SourceCycleRejected
from research.servoproject_sts.capture import source_tree,_definition,_compile

STAGES=('lever_load','fixed_output','stop_contact')
PULSE_SECONDS=1.
PULSE_LEASE_SECONDS=.15
PULSE_LEVELS=(10,20,30,40,50,60)
SETTLE_SECONDS=.15
PHYSICAL_PWM_LIMIT=80
HOLD_SECONDS=6.


def report_metrics(metrics):
    """Raw acquisitions live in manual-measurement.json, never in UI snapshots."""
    result=dict(metrics)
    if isinstance(measurement:=metrics.get('manual_measurement'),dict):
        result['manual_measurement']={key:measurement[key] for key in (
            'kind','uid','complete','profile_generation','profile_body_crc32','profile_changed','assessment')
            if key in measurement}
        result['manual_measurement']['recording_file']='manual-measurement.json'
    return result


def report_view(view):
    return dict(view,metrics=report_metrics(view.get('metrics',{})))


def fixture(args):
    stage=args.get('test_stage')
    expected={'lever_load':'lever','fixed_output':'clamped_output','stop_contact':'two_stops'}
    bare=(stage=='lever_load' and args.get('fixture')=='bare' and args.get('gain_study') is True
          and args.get('gain_confirmation') is True and args.get('unloaded_confirmed') is True)
    if stage not in expected or (args.get('fixture')!=expected[stage] and not bare):
        raise ValueError('Select the matching manual measurement and fixture.')
    if args.get('release_supported') is not True:
        raise ValueError('Support the load before every torque-off preparation and release.')
    result=dict(type='bare' if bare else expected[stage],release_supported=True)
    if stage=='stop_contact':
        from servoproject_stops import settings
        return dict(result,**settings(args))
    if stage=='fixed_output':
        if args.get('clamped') is not True:raise ValueError('Confirm that the output is secured to the housing.')
        guard=args.get('output_guard_counts',2)
        if type(guard) is not int or guard not in (2,3):raise ValueError('Choose an output movement limit of 2 or 3 counts.')
        return dict(result,clamped=True,output_guard_counts=guard)
    for name in ('load_mass_g','lever_distance_mm'):
        value=args.get(name)
        if type(value) not in (int,float) or not math.isfinite(value) or (value!=0 if bare else value<=0):
            raise ValueError('Record positive finite load mass and lever distance.')
        result[name]=value
    amplitude=args.get('amplitude_deg',3.)
    if type(amplitude) not in (int,float) or not math.isfinite(amplitude) or not 0<amplitude<=10:
        raise ValueError('Manual lever amplitude must be greater than zero and at most ten degrees.')
    result.update(amplitude_deg=amplitude,
        maximum_gravity_torque_nm=result['load_mass_g']/1000*9.80665*result['lever_distance_mm']/1000)
    study=args.get('gain_study',False)
    if type(study) is not bool:raise ValueError('Gain comparison must be explicitly selected.')
    if study:
        result['gain_study']=True
        confirmation=args.get('gain_confirmation',False)
        if type(confirmation) is not bool:raise ValueError('Gain confirmation must be explicitly selected.')
        if confirmation:
            result['gain_confirmation']=True
            condition=args.get('gain_confirmation_condition','velocity')
            if condition not in ('baseline','velocity','inertia'):raise ValueError('Select baseline, velocity or inertia confirmation.')
            result['gain_confirmation_condition']=condition
        for key,low,high,default in (('recenter_max_deg',2.,180.,2.),('comparison_center_deg',0.,360.,None)):
            value=args.get(key,default)
            if value is None:continue
            if type(value) not in (int,float) or not math.isfinite(value) or not low<=value<=high:
                raise ValueError(f'{key} must be finite and in {low:g}..{high:g}.')
            result[key]=value
    return result


def signed_delta(value,origin,modulus):
    return (value-origin+modulus//2)%modulus-modulus//2


def _summary(values):
    return dict(median=statistics.median(values),minimum=min(values),maximum=max(values),
                span=max(values)-min(values))


def plot_bundle(report):
    """Build only after release; preserve acquisition times and gaps between ARM sessions."""
    if report.get('kind')=='lever_load' and report.get('gain_study'):
        from servoproject_leverstudy import plots
        return plots(report)
    if report['kind']=='stop_contact':
        from servoproject_stops import plots
        return plots(report)
    key=report['kind'];lever=key=='lever_load'
    segments=([report.get('receipts',[])] if lever else
              [[r for field in ('baseline','pulse','zero') for r in t.get(field,[])] for t in report.get('trials',[])])
    series={name:dict(label=name,x=[],y=[],style='-') for name in ('Motor','Output','PWM','Target','Error')}
    origin=None;output_angle=0.;previous_output=None;elapsed=0.;previous_tick=None
    for segment in segments:
        for s in series.values():
            if s['x']:s['x'].append(None);s['y'].append(None)
        for row in segment:
            raw=row['receipt'] if lever else row
            r=raw if isinstance(raw,dict) else vars(raw)
            if origin is None:origin=r
            if previous_tick is not None:elapsed+=delta(r['cycle_tick'],previous_tick)/6_000_000
            previous_tick=r['cycle_tick']
            def append(name,tick,value):
                series[name]['x'].append(elapsed+signed_delta(tick,r['cycle_tick'],2**32)/6_000_000)
                series[name]['y'].append(value)
            append('Motor',r['motor_tick'],signed_delta(r['motor_unwrapped'],origin['motor_unwrapped'],2**32)*360/16384)
            if lever:
                append('Output',r['output_tick'],math.degrees(row['output_position_rad']-report['center_rad']))
                append('Target',r['cycle_tick'],math.degrees(row['commanded_target_rad']-report['center_rad']))
                append('Error',r['output_tick'],math.degrees(row['output_position_rad']-row['commanded_target_rad']))
            else:
                if previous_output is not None:output_angle+=signed_delta(r['output_raw'],previous_output,4096)*360/4096
                previous_output=r['output_raw'];append('Output',r['output_tick'],output_angle)
            # PWM is the value observed in this snapshot, not a reconstructed command edge.
            append('PWM',r['cycle_tick'],r['physical_pwm']/10)
    plots=[]
    if origin is not None:
        plots=[dict(title='Motor shaft displacement',x_unit='s',y_unit='°',series=[series['Motor']]),
               dict(title='Output displacement'+(' and target' if lever else ' · raw encoder'),x_unit='s',y_unit='°',
                    series=[series['Output'],series['Target']] if lever else [series['Output']]),
               dict(title='Observed physical PWM',x_unit='s',y_unit='%',series=[series['PWM']])]
        if lever:plots.append(dict(title='Loaded output error',x_unit='s',y_unit='°',series=[series['Error']]))
        elif report.get('pairs'):
            plots.append(dict(title='Opposing motor travel referred to output',x_unit='source PWM /1023',y_unit='°',
                series=[dict(label='Play + compliance',style='o',x=[p['level'] for p in report['pairs']],
                             y=[p['output_equivalent_degrees'] for p in report['pairs']])]))
    return dict(schema=1,stage=key,upstream_revision=profile.REVISION,plots=plots,
                time_axis='Device acquisition time, seconds from first snapshot. Gaps separate ARM sessions. Motor angle is before the gearbox; output uses its own encoder timestamp.')


def publish_plots(report,run_id):
    bundle=plot_bundle(report)
    if bundle['plots']:
        return publish(bundle,uid=report['uid'],run_id=run_id,stage=report['kind'])


def presentation(key,report):
    if key=='lever_load' and report.get('gain_study'):
        from servoproject_leverstudy import presentation as study_presentation
        return study_presentation(report)
    if key=='stop_contact':
        from servoproject_stops import presentation as stop_presentation
        return stop_presentation(report)
    f=report['fixture'];facts=[['Fixture',f['type']],['Profile generation',str(report['profile_generation'])],
        ['Profile changes','None; measurement only']]
    note=report['assessment']
    if key=='lever_load':
        facts += [['Load',str(f['load_mass_g'])+' g'],['Lever distance',str(f['lever_distance_mm'])+' mm'],
                  ['Gravity torque upper bound',f"{f['maximum_gravity_torque_nm']:.4f} Nm; orientation dependent"]]
        facts.append(['Holding window',f"{report.get('hold_seconds',HOLD_SECONDS):g} s"])
        columns=['Approach','Target (°)','Output error median (°)','Output error span (°)','PWM duty (%)']
        rows=[[[str(h['approach']),'Centre' if h['at_center'] else 'Side'],
               [f"{math.degrees(h['rows'][-1]['commanded_target_rad']):.4f}",''],
               [f"{math.degrees(h['output_error_rad']['median']):.5f}",''],
               [f"{math.degrees(h['output_error_rad']['span']):.5f}",str(h['raw_output_span_counts'])+' encoder counts'],
               [f"{h['physical_pwm']['median']/10:g}",'']] for h in report.get('holds',[]) if 'output_error_rad' in h]
    else:
        facts += [['Requested pulse window',f"Up to {report.get('pulse_requested_seconds',.05)*1000:g} ms; {report.get('lease_tail_seconds',.06)*1000:g} ms lease tail after last accepted command"],
                  ['Output movement limit',f"{report.get('output_guard_counts',2)} AS5600 counts"]]
        if report.get('settle_seconds'):
            facts.append(['Settled endpoint',f"{report['settle_seconds']*1000:g} ms stable motor window; threshold measured from the released baseline"])
        if report.get('boundary'):facts.append(['Measured boundary',report['boundary']])
        columns=['PWM duty (%)','Pair','Motor travel (counts)','Output equivalent (°)']
        duties={(t['level'],t['repeat'],t['sign']):t['physical_pwm']/10
                for t in report.get('trials',[]) if 'physical_pwm' in t}
        rows=[]
        for p in report.get('pairs',[]):
            positive=duties.get((p['level'],p['repeat'],1));negative=duties.get((p['level'],p['repeat'],-1))
            duty='—' if positive is None or negative is None else f'±{positive:g}' if positive==-negative else f'{positive:g} / {negative:g}'
            rows.append([[duty,''],[str(p['repeat']+1),''],[f"{p['motor_counts']:.1f}",''],[f"{p['output_equivalent_degrees']:.6f}",'']])
        note='PWM is measured at the motor bridge. Motor travel is converted to output angle using the 345:1 gear ratio. '+note
    return dict(id=key,title='Lever + weight' if key=='lever_load' else 'Clamped output',state='recorded',facts=facts,
        uid=report['uid'],profile_generation=report['profile_generation'],profile_body_crc32=report['profile_body_crc32'],
        fixture=dict(f),plot_artifact=report.get('plot_artifact'),
        trial_report=dict(title='Manual measurement',columns=columns,rows=rows,note=note))


def _lever(run,report,p,*,center_rad=None,approaches=(1,-1,1,-1,1,-1),hold_seconds=HOLD_SECONDS,recenter_max_deg=2.):
    rt=run.runtime
    if p['initial_gains']['outer_speed']==0:
        raise ValueError('Qualify the final output-feedback controller before the loaded lever measurement.')
    helper,path=source_tree('Helper.py');ns={'math':math}
    _compile([_definition(helper,'SmoothMoveHandler')],ns,path)
    rt.arm(Observe(p['initial_gains']))
    servo=rt.source.servo;current=servo.getPosition(True)
    center=current if center_rad is None else center_rad+round((current-center_rad)/(2*math.pi))*2*math.pi
    report['preparation']=dict(start_rad=current,center_rad=center,displacement_deg=math.degrees(center-current),
        maximum_deg=recenter_max_deg,start_receipt=asdict(rt.source.bus.last_receipt))
    if abs(center-current)>math.radians(recenter_max_deg):
        raise ValueError('The loaded fixture moved beyond the confirmed return arc; measurements retained.')
    amplitude=math.radians(report['fixture']['amplitude_deg'])
    origin=rt.source.bus.last_receipt.output_raw
    move=ns['SmoothMoveHandler'](current,.4);frames=[]
    report.update(center_rad=center,holds=[],receipts=[],feedback='Original getPosition(True), corrected output frame',
                  settle_seconds=run.config['settle_time_s'],hold_seconds=hold_seconds,
                  torque_note='Mass times radius times gravity is an upper bound; actual torque varies with lever orientation.')

    def sample(target,velocity):
        servo.setReference(target,velocity,0)
        actual=servo.refPos/servo.positionUpscaling*servo.getScaling()+servo.getOffset()
        r=rt.cycle();row=dict(receipt=asdict(r),commanded_target_rad=actual,
            output_position_rad=servo.getPosition(True),motor_position_rad=servo.getPosition(False),
            original_output_error_rad=servo.getControlError(True),original_motor_error_rad=servo.getControlError(False))
        report['receipts'].append(row);frames.append(r)
        if abs(signed_delta(r.output_raw,origin,4096))*2*math.pi/4096>amplitude+math.radians(2)+abs(center-current):
            raise ValueError('Measured output left the bounded manual lever arc.')
        return r,row

    if center_rad is not None:
        run.progress('lever_load',None,message=report.get('condition','Loaded lever')+' · returning to the matched start at 5 degrees/s')
        move.set(center,math.radians(5));report['preparation']['rows']=[]
        for _ in range(math.ceil(120/rt.period)):
            pos,velocity=move.getNextRef(rt.period);r,row=sample(pos,velocity)
            report['preparation']['rows'].append(row)
            if abs(row['original_motor_error_rad'])>math.radians(5):
                raise ValueError('Loaded return stopped: motor tracking lag exceeded 5 degrees; data retained.')
            if pos==center and abs(velocity)<1e-12:break
        else:raise ValueError('Loaded return did not finish within its time bound.')
        # Once returned, the ordinary local arc applies independently of the preparation travel.
        origin=rt.source.bus.last_receipt.output_raw;current=center

    # Two approaches to the same centre, repeated three times; no map/gain fit.
    for index,side in enumerate(approaches):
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
                if delta(r.cycle_tick,hold_start)>=hold_seconds*6_000_000:break
            raw=[0]
            for a,b in zip(hold['rows'],hold['rows'][1:]):
                raw.append(raw[-1]+signed_delta(b['receipt']['output_raw'],a['receipt']['output_raw'],4096))
            hold['raw_output_span_counts']=max(raw)-min(raw)
            hold['output_error_rad']=_summary([v['output_position_rad']-v['commanded_target_rad'] for v in hold['rows']])
            hold['motor_control_error_rad']=_summary([v['original_motor_error_rad'] for v in hold['rows']])
            hold['physical_pwm']=_summary([v['receipt']['physical_pwm'] for v in hold['rows']])
        run.progress('lever_load',None,fraction=(index+1)/len(approaches),message=report.get('condition','Loaded lever')+': approach '+str(index+1)+' of '+str(len(approaches))+'.')
    rt.released()
    report['cadence']=cadence(frames,rt.period,run.config['cadence_tolerance'])
    report['assessment']='Measured response under the recorded load; no automatic gain or backlash adjustment.'


def _fixed(run,report,p):
    rt=run.runtime;anchor=None;guard=report['fixture'].get('output_guard_counts',2)
    period=min(run.config['acquisition_period_s'],run.config['drive_acquisition_period_s'])
    report.update(pulse_requested_seconds=PULSE_SECONDS,lease_tail_seconds=PULSE_LEASE_SECONDS,
        timing='Host ends each pulse; hardware lease limits continuation after the last accepted AE. Not a timed-pulse firmware opcode.',
        output_guard_counts=guard,motor_baseline_guard_counts=24,settle_seconds=SETTLE_SECONDS,
        requested_levels=list(PULSE_LEVELS),physical_pwm_limit=PHYSICAL_PWM_LIMIT,range_complete=False,trials=[],pairs=[])
    for level in PULSE_LEVELS:
        for repeat in range(3):
            endpoints={}
            for sign in (1,-1):
                trial=dict(level=level,sign=sign,repeat=repeat,baseline=[],pulse=[],zero=[],complete=False)
                report['trials'].append(trial)
                rt.arm(Observe(p['initial_gains']),period,pwm_max=PHYSICAL_PWM_LIMIT)
                # A new ARM begins released. Every pulse has its own measured baseline.
                rest=rt.observe(.2,record=trial['baseline'])
                if any(r.physical_pwm for r in rest):raise ValueError('Fixed-output baseline is not at zero PWM.')
                if anchor is None:anchor=rest[0].output_raw
                def stationary(rows):
                    for r in rows:
                        movement=signed_delta(r.output_raw,anchor,4096)
                        if abs(movement)>guard:
                            report['output_guard_event']=dict(movement_counts=movement,limit_counts=guard,
                                anchor_raw=anchor,output_raw=r.output_raw,output_tick=r.output_tick,
                                level=sign*level,physical_pwm=r.physical_pwm)
                            raise ValueError(f'Clamped output moved {abs(movement)} counts ({abs(movement)*360/4096:.3f}°); limit {guard} counts. Physical PWM {r.physical_pwm/10:g}%. Recorded data are retained.')
                stationary(rest)
                baseline=[signed_delta(r.motor_unwrapped,rest[0].motor_unwrapped,2**32) for r in rest]
                if max(baseline)-min(baseline)>24:raise ValueError('Motor did not settle before the fixed-output pulse.')
                rt.source.bus.lease_ticks=min(rt.source.bus.lease_ticks,round(PULSE_LEASE_SECONDS*6_000_000))
                start=rest[-1].cycle_tick
                powered=[];settled=[];tolerance=max(4,max(baseline)-min(baseline)+2)
                while True:
                    rt.source.servo.setOpenLoopControlSignal(sign*level,True)
                    r=rt.cycle();trial['pulse'].append(r);stationary((r,))
                    if abs(r.physical_pwm)>PHYSICAL_PWM_LIMIT:raise ValueError('Clamped measurement exceeded its physical PWM bound.')
                    if r.physical_pwm and (r.motor_tick-r.pwm_tick)%2**32<2**31:powered.append(r)
                    settled=settled_window(powered,tolerance)
                    if settled or delta(r.cycle_tick,start)>=PULSE_SECONDS*6_000_000:break
                # Preserve the powered endpoint before the release; do not substitute a relaxed sample.
                if len(powered)<2:raise ValueError('Insufficient fresh powered motor samples for the fixed-output endpoint.')
                last=settled or powered[-2:];base=last[0].motor_unwrapped
                endpoint=base+statistics.median(signed_delta(r.motor_unwrapped,base,2**32) for r in last)
                endpoints[sign]=endpoint
                trial.update(endpoint_motor_counts=endpoint if settled else None,settled=bool(settled),
                    settle_tolerance_motor_counts=tolerance,physical_pwm=last[-1].physical_pwm,
                    first_observed_pwm_tick=powered[0].pwm_tick,last_powered_motor_tick=last[-1].motor_tick,
                    observed_powered_ms=delta(last[-1].motor_tick,powered[0].pwm_tick)/6000)
                # End via verified native torque-off, independent of the expiring source lease.
                rt.released();trial.update(complete=True,release_verified=True)
                if not settled:
                    report['boundary']=f'Source PWM {sign*level}: motor did not settle within {PULSE_SECONDS*1000:g} ms; no endpoint accepted and higher levels were not applied.'
                    report['assessment']=report['boundary']+' Recorded motion is not a settled backlash measurement.'
                    return
            travel=signed_delta(endpoints[1],endpoints[-1],2**32)
            report['pairs'].append(dict(level=level,repeat=repeat,motor_counts=travel,
                output_equivalent_degrees=abs(travel)*360/(16384*345)))
            count=len(PULSE_LEVELS)*3
            run.progress('fixed_output',None,fraction=len(report['pairs'])/count,message=f'Fixed output: pair {len(report["pairs"])} of {count}.')
    report['range_complete']=True
    report['assessment']='Opposing-load motor travel includes gear play, elastic compliance and fixture motion; not an isolated backlash value or gain fit.'


def settled_window(rows,tolerance):
    if len(rows)<5:return []
    tail=[]
    for row in reversed(rows):
        tail.append(row)
        if delta(rows[-1].motor_tick,row.motor_tick)>=SETTLE_SECONDS*6_000_000:break
    if len(tail)<5 or delta(tail[0].motor_tick,tail[-1].motor_tick)<SETTLE_SECONDS*6_000_000:return []
    values=[signed_delta(r.motor_unwrapped,tail[0].motor_unwrapped,2**32) for r in tail]
    return list(reversed(tail)) if max(values)-min(values)<=tolerance else []


def perform(run,key):
    rt=run.runtime;p=profile.decode(rt.current['body'][:4844])
    report=run.metrics['manual_measurement']=dict(kind=key,uid=run.uid,complete=False,
        profile_generation=rt.current['generation'],profile_body_crc32=rt.current['body_crc32'],
        gains=p['initial_gains'],profile_changed=False)
    failure=None
    try:
        ready(run,'prepare','Secure the fixture and keep your hands clear. Ready starts the measurement.',stage=key,requires_fixture=True)
        report['fixture']=fixture(run.args)
        run.view['fixture']=report['fixture']['type']
        if key=='stop_contact':
            from servoproject_stops import measure
            measure(run,report,p)
        elif key=='lever_load' and report['fixture'].get('gain_study'):
            from servoproject_leverstudy import measure
            measure(run,report,p)
        else:(_lever if key=='lever_load' else _fixed)(run,report,p)
        rt.released();report['complete']=True
        report['plot_artifact']=publish_plots(report,run.id)
        run.view['manual_result']=presentation(key,report)
        ready(run,'review','Measurement recorded. Finish closes the report; no profile coefficients are changed.',stage=key)
    except BaseException as error:
        report['assessment']=str(error)
        failure=error;raise
    finally:
        def save():
            if key=='fixed_output':
                for trial in report.get('trials',[]):
                    for field in ('baseline','pulse','zero'):trial[field]=[asdict(r) for r in trial[field]]
            archive.durable_json(run.directory/'manual-measurement.json',report)
        def keep_plots():
            if 'fixture' not in report:return
            if not report.get('plot_artifact'):report['plot_artifact']=publish_plots(report,run.id)
            run.view['manual_result']=presentation(key,report)
            archive.durable_json(run.directory/'manual-measurement.json',report)
        # asdict conversion is deferred until motion is released.
        rt._cleanup(key,failure,('manual-measurement.json',save),('manual-plots',keep_plots))


def check_profile_checkpoint(run,raw):
    if not run.expected_slot or hashlib.sha256(raw).hexdigest()==run.expected_slot:return
    # A parameter experiment can restore exactly the same model/settings with
    # a later generation. Authenticate the original bytes against the recorded
    # readback hash before accepting this generation-only difference.
    current=slot.decode(raw)
    for saved in run.metrics.get('profile_saves',{}).values():
        try:
            previous=slot.encode(bytes.fromhex(saved['intended_profile_hex']),
                native49=bytes.fromhex(saved['native49_hex']),generation=saved['generation'])
        except (KeyError,TypeError,ValueError):continue
        if hashlib.sha256(previous).hexdigest()!=run.expected_slot:continue
        original=slot.decode(previous)
        if current['body']==original['body'] and current['native49']==original['native49']:
            run.metrics['manual_profile_generation_refresh']=dict(
                previous_generation=original['generation'],current_generation=current['generation'],
                unchanged_model_and_settings=True)
            return
    raise ValueError('Committed profile changed after the selected chain.')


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
        check_profile_checkpoint(run,before)
        if profile.decode(rt.current['body'][:4844])['provenance']['chain_id']!=run.chain_id:
            raise ValueError('Selected calibration chain differs from the device profile.')
        run.begin_stage(key)
        run.view['manual_measurement']=True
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
                if after!=before:
                    measured=run.metrics.get('manual_measurement',{})
                    original,current=slot.decode(before),slot.decode(after)
                    restored=(measured.get('gain_study') and measured.get('profile_restore_verified') and
                        original['body']==current['body'] and original['native49']==current['native49'])
                    if not restored:raise ValueError('The profile changed during a manual measurement without verified restoration.')
                run.checkpoint(after)
        except Exception as error:
            outcome='failed';message+=' Cleanup/readback: '+str(error)
        run.view.update(state=outcome,message=message,final_phase=key,manual_measurement=True)
        if 'manual_result' in run.view:run.view['manual_result']['state']=outcome
        if run.directory.is_dir():archive.durable_json(run.directory/'result.json',report_view(run.view))
