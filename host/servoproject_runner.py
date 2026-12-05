"""Exclusive live owner for the pinned source recipes; no port opener.

Only the Studio worker calls this module. Host time schedules requests; device
timestamps qualify and label every measurement. A failed AE is never replayed.
"""
import ast
import copy
import gc
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import statistics
import time
from types import SimpleNamespace

import device
import servoproject_archive as archive
import servoproject_image as image
import servoproject_profile as profile
import servoproject_slot as slot
from servoproject_bootstrap import bootstrap_profile
from servoproject_endpoint import STSProfileEndpoint,await_identity
from servoproject_setup import calculator
from research.servoproject_sts.session import arm_sts, select_sts
from research.servoproject_sts.capture import CaptureRecipe, source_tree, _definition, _compile
from research.servoproject_sts.identification_capture import IdentificationRecipe


class Stopped(Exception):
    pass


def load_config(path, uid):
    """Load the expected source identity, calculator and explicit bench limits."""
    raw=Path(path).read_bytes(); c=json.loads(raw)
    if c.get('uid')!=uid or c.get('schema')!=1:
        raise ValueError('Source calibration configuration must identify this physical UID.')
    if type(c.get('output_direction')) is not int or c['output_direction'] not in (-1,1) or type(c.get('pwm_invert')) is not bool:
        raise ValueError('Explicit source output_direction (+1/-1) and pwm_invert are required.')
    for key in ('acquisition_period_s','drive_acquisition_period_s','drive_motor_settle_time_s',
                'maximum_velocity','settle_time_s','probe_time_s',
                'cadence_tolerance','return_amplitude_rad','return_error_rad'):
        if type(c.get(key)) not in (int,float) or not math.isfinite(c[key]) or c[key]<=0:
            raise ValueError('A positive finite source configuration value is required: '+key)
    if not 0<c['cadence_tolerance']<=.1:
        raise ValueError('Cadence tolerance must be explicit and at most 10 percent.')
    longest_period=max(c['acquisition_period_s'],c['drive_acquisition_period_s'])
    if c['probe_time_s']<c['settle_time_s'] or longest_period>c['settle_time_s']/10:
        raise ValueError('Probe windows must resolve settling with at least ten samples.')
    levels=c.get('pwm_levels')
    if (not isinstance(levels,list) or len(levels)<2 or levels!=sorted(set(levels))
            or any(type(v) is not int or not 1<=v<=1023 for v in levels)):
        raise ValueError('Supply increasing source PWM search levels in 1..1023.')
    arm=c.get('arm',{})
    for key,lo,hi in [('max_lease_ticks',1,6000000),('current_max_native',1,1023),
                     ('sensor_age_ticks',1,300000),('current_age_ticks',1,300000),('pwm_max',1,1000)]:
        if type(arm.get(key)) is not int or not lo<=arm[key]<=hi:
            raise ValueError('Invalid explicit ARM limit: '+key)
    for key in ('motor_limits','output_limits'):
        v=arm.get(key)
        if not isinstance(v,list) or len(v)!=2 or any(type(x) is not int or not -2**31<=x<2**31 for x in v) or v[0]>=v[1]:
            raise ValueError('ARM requires increasing unwrapped raw count limits: '+key)
    if levels[-1]*1000>arm['pwm_max']*1023:
        raise ValueError('Source PWM search exceeds the physical ARM ceiling.')
    if arm['max_lease_ticks']/6000000 < 4*longest_period:
        raise ValueError('The lease must cover four acquisition periods without exceeding the device limit.')
    if (not isinstance(c.get('build_id'),str) or len(c['build_id'])!=32
            or len(bytes.fromhex(c['build_id']))!=16 or type(c.get('model_bytes')) is not int
            or c['model_bytes'] not in slot.MODEL_BYTES):
        raise ValueError('Expected source build_id and model_bytes are required.')
    app=SimpleNamespace(build_id=c['build_id'].lower(),model_bytes=c['model_bytes'])
    setup=calculator(c['setup_calculator']) if app.model_bytes==4892 else None
    # Fail on missing original numerical dependencies before any acquisition.
    from diagnostics.servoproject_oracle.calibration import load
    load()
    c['sha256']=hashlib.sha256(raw).hexdigest()
    c['_source_bytes']=raw
    return c,app,setup


class Observe:
    """Use original setup and communicator; no output command for observations."""
    def __init__(self,gains):
        self.gains=gains;self.provenance={}
    def configure(self,servo):
        servo.setOffsetAndScaling(2*math.pi/4096,0,0)
        g=self.gains
        servo.setControlSpeed(g['position_speed'],g['velocity_speed'],g['filter_speed'],g['inertia'])
        # This is the source's encoded byte, not its public physical decrease factor.
        servo.backlashCompensationSpeed=g['outer_speed']
        servo.backlashCompensationSpeedVelDecrease=g['outer_velocity_gain']
        servo.backlashSize=g['backlash_size']
        servo.setFrictionCompensation(0)
    def bind(self,servo): self.servo=servo
    def send(self):
        self.servo.getPosition(False);self.servo.getPosition(True);self.servo.getVelocity();self.servo.getTime()
    def read(self,receipt): pass


class _IdentificationPreparation(Observe):
    def __init__(self,recipe):
        self.recipe=recipe;self.provenance=recipe.provenance;self.clock=recipe.clock
    def configure(self,servo):self.recipe.configure(servo)


def delta(a,b):
    value=(a-b)&0xffffffff
    if value>=2**31: raise ValueError('Device clock moved backwards or became ambiguous.')
    return value


def effective_config(config,metrics):
    """Apply only the explicitly archived native/ARM ceiling override."""
    result=copy.deepcopy(config);saved=metrics.get('effective_environment')
    if saved is not None:
        cap=saved.get('effective_pwm_max')
        if (saved.get('base_configuration_sha256')!=config['sha256'] or
                saved.get('base_pwm_max')!=config['arm']['pwm_max'] or
                type(cap) is not int or not 1<=cap<=1000):
            raise ValueError('Saved effective PWM environment does not match this configuration.')
        result['arm']['pwm_max']=cap
    return result


def cadence(receipts,period,tolerance):
    if len(receipts)<20:raise ValueError('At least twenty fresh paired receipts are required.')
    intervals=[]
    for a,b in zip(receipts,receipts[1:]):
        for field in ('sequence','motor_count','output_count'):
            if getattr(a,field)==getattr(b,field):raise ValueError('Repeated command or sensor acquisition.')
        intervals.append(delta(b.cycle_tick,a.cycle_tick)/6000000)
        for field in ('motor_tick','output_tick'):
            if not delta(getattr(b,field),getattr(a,field)):raise ValueError('Repeated sensor timestamp.')
    mean=statistics.fmean(intervals)
    error=abs(mean/period-1)
    # Original SystemIdentification masks timing outliers and their neighbours;
    # a maximum gap alone is diagnostic, not a rejection of the whole capture.
    if error>tolerance or min(intervals)<=0:
        raise ValueError('Device cadence does not match the source nominal time axis; capture rejected.')
    return dict(selected_period_s=period,mean_device_period_s=mean,minimum_s=min(intervals),
                maximum_s=max(intervals),mean_relative_error=error,tolerance=tolerance,samples=len(receipts))


def recording_fraction(recipe):
    if not recipe.progress:return None
    # The original callback supplies capture progress; fitting/save still follow.
    return max(0.,min(.99,recipe.progress[-1][0]))


class Runtime:
    def __init__(self,run,config,application,setup):
        self.run,self.config,self.application,self.setup=run,config,application,setup
        self.endpoint=STSProfileEndpoint(run.session.serial,run.node,run.uid)
        self.current=None;self.source=None;self.period=config['acquisition_period_s'];self.next_cycle=None
        self.install_pending=False
        self.identity_checked=False
        self.native=None

    def check(self):
        if self.run.stop.is_set() or self.run.session.closed.is_set():raise Stopped('Stopped by operator.')
        if self.run.session.serial is not self.run.start_port or self.run.session.selected!=self.run.node:
            raise Stopped('Selected serial connection changed.')
        if time.monotonic()>self.run.deadline:raise Stopped('Run time limit reached; partial evidence retained.')

    def released(self):
        # Safe native release is independent of the failed source transaction.
        try:
            device.send_write_ack(self.run.start_port,self.run.node,40,b'\0',allow_alarm_status=True)
            self.endpoint.assert_released()
            self.source=None
        finally:
            if getattr(self,'restore_gc',False):
                self.restore_gc=False;gc.enable()

    def _cleanup(self,stage,failure,*artifacts):
        diagnostic=getattr(failure,'diagnostic',None)
        if diagnostic is not None:
            self.run.metrics.setdefault('failure',dict(stage=stage,run_id=self.run.id,
                error_type=type(failure).__name__,message=str(failure),diagnostic=diagnostic))
        first_error=None
        for operation,action in (('release',self.released),*artifacts):
            try:action()
            except Exception as error:
                if first_error is None:first_error=error
                self.run.metrics.setdefault('cleanup_errors',[]).append(dict(
                    run_id=self.run.id,stage=stage,operation=operation,
                    error_type=type(error).__name__,message=str(error)))
        if first_error is not None and failure is None:raise first_error

    def snapshot(self,*,allow_invalid=False):
        status,raw,native=archive.snapshot(self.endpoint,self.run.uid)
        if not status.valid and not allow_invalid:raise ValueError('A valid SP4 bootstrap is required before calibration.')
        self.current=slot.decode(raw) if status.valid else None
        if self.current:image.validate_model(self.current['body'],self.setup)
        if not self.identity_checked:
            self.identity=self.endpoint.identity()
            if self.identity['build_id']!=self.application.build_id:
                raise ValueError('Calibration application differs from the deployment configuration.')
            self.identity_checked=True
        if status.model_bytes!=self.application.model_bytes:
            raise ValueError('Configured model size differs from firmware.')
        observed_only=getattr(self.run,'observation_only',False)
        if not allow_invalid and not observed_only and int.from_bytes(native[16:18],'little')!=self.config['arm']['pwm_max']:
            raise ValueError('Saved native PWM ceiling differs from the recorded effective ARM environment; select its calibration chain.')
        if not allow_invalid:
            alarm=device.read_registers(self.run.start_port,self.run.node,65,1,allow_alarm_status=True)[0]
            if alarm:
                reasons=[name for bit,name in ((1,'voltage'),(2,'encoder/I2C acquisition'),
                    (4,'temperature'),(32,'current')) if alarm&bit]
                unknown=alarm&~0x27
                if unknown:reasons.append(f'unrecognized bits 0x{unknown:02X}')
                raise ValueError(f'Servo reports native alarm 0x{alarm:02X} ({", ".join(reasons)}); '
                                 'source calibration cannot start while the alarm is active.')
        self.native=native
        return raw,native

    def save(self,base,purpose,*,native49=None):
        self.check()
        profile.validate(base)
        body=base+(self.setup(base) if self.setup else b'')
        native=self.native if native49 is None else native49
        image.validate_native(native)
        if self.current and self.current['body']==body and self.current['native49']==native:return None
        desired=slot.encode(body,native49=native,generation=self.current['generation']+1 if self.current else 1)
        self.install_pending=True
        for key in ('raw_output_matches_native','output_map_present','output_transform'):
            self.run.session.devices.get(self.run.node,{}).get('source_profile',{}).pop(key,None)
        self.run.session.overview={}
        self.source=None
        self.endpoint.write_slot(desired)
        self.run.node=native[5];self.run.session.selected=self.run.node
        self.endpoint=STSProfileEndpoint(self.run.start_port,self.run.node,self.run.uid)
        await_identity(self.endpoint.identity)
        self.install_pending=False
        self.current=slot.decode(desired);self.native=native  # Intended cache; the next normal snapshot reads device truth.
        receipt=dict(state='acknowledged',generation=self.current['generation'],
                     intended_profile_hex=body.hex(),native49_hex=native.hex(),readback=False)
        self.run.metrics.setdefault('profile_saves',{})[purpose]=receipt
        return receipt

    def arm(self,recipe,period=None,*,pwm_max=None,reuse_profile=False):
        if getattr(self.run,'observation_only',False):raise ValueError('Standalone Verify has no motion permission.')
        began=time.monotonic()
        self.check();self.released()
        if reuse_profile:
            if not self.identity_checked or self.current is None:
                raise ValueError('Read the device profile before reusing it within a measurement.')
            # Exclusive owner, no writes in this measurement. arm_sts checks
            # UID/generation/native cap; select_sts also checks the body CRC.
        else:self.snapshot()
        # Full cyclic collection can outlast a motion lease on large recordings.
        # Reference-counted objects still free normally; collect only while released.
        self.restore_gc=gc.isenabled();gc.disable()
        started=time.monotonic();gc.collect()
        self.run.metrics.setdefault('host_gc',[]).append(dict(released_collection_s=time.monotonic()-started))
        limits=dict(self.config['arm'])
        if pwm_max is not None:limits['pwm_max']=min(limits['pwm_max'],pwm_max)
        capabilities=arm_sts(self.run.start_port,self.run.node,expected_uid=self.run.uid,
                             generation=self.current['generation'],**limits)
        self.control_period=capabilities.loop_ticks/capabilities.clock_hz
        self.period=period or self.config['acquisition_period_s'];self.next_cycle=None
        if self.period>=128*self.control_period:
            raise ValueError('Acquisition cadence exceeds the original 8-bit loop-clock estimator domain.')
        self.previous=None
        self.angle_epoch=getattr(self,'angle_epoch',0)+1
        self.source=select_sts(self.run.start_port,self.run.node,expected_uid=self.run.uid,
            committed_slot=slot.encode(self.current['body'],native49=self.current['native49'],generation=self.current['generation']),
            lease_ticks=self.config['arm']['max_lease_ticks'],recipe=recipe)
        for _ in range(100):
            self.wait_cycle();self.source.initialize_cycle()
            if self.source.bound:break
        else:raise ValueError('Original source handshake did not finish.')
        self.run.metrics.setdefault('host_arm',[]).append(dict(reused_profile=reuse_profile,seconds=time.monotonic()-began))
        return capabilities

    def wait_cycle(self):
        self.check()
        if self.next_cycle is None:self.next_cycle=time.monotonic()
        remaining=self.next_cycle-time.monotonic()
        if remaining>0:time.sleep(remaining)  # Event.wait uses coarse Windows timer resolution.
        self.check()
        self.next_cycle=max(self.next_cycle+self.period,time.monotonic())

    def cycle(self):
        self.wait_cycle();receipt=self.source.cycle()
        if not receipt.measurement_ready:raise ValueError('Missing current motor/output/control receipt.')
        previous=getattr(self,'previous',None)
        if previous is not None:
            if not delta(receipt.cycle_tick,previous.cycle_tick):raise ValueError('Repeated device timestamp.')
            for count,tick in (('motor_count','motor_tick'),('output_count','output_tick')):
                if getattr(receipt,count)==getattr(previous,count) or not delta(getattr(receipt,tick),getattr(previous,tick)):
                    raise ValueError('Repeated or old sensor acquisition; the experiment is interrupted.')
        self.previous=receipt
        return receipt

    def observe(self,duration,command=None,*,record=None,motor_positions=None,output_feedback=False,control_errors=None):
        rows=[];ticks=0;last=None
        while ticks<duration*6000000:
            if command:command(self.source.servo)
            r=self.cycle();rows.append(r)
            if record is not None:record.append(r)
            if motor_positions is not None:motor_positions.append(self.source.servo.getPosition(output_feedback))
            if control_errors is not None:control_errors.append(self.source.servo.getControlError(False))
            if last is not None:ticks+=delta(r.cycle_tick,last)
            last=r.cycle_tick
        return rows

    def settled_window(self,command,record,checks,*,noise=None,target=None,output_feedback=False):
        """At most three fresh windows; unchanged bounds, no transaction retry.

        Range holds zero PWM until both raw encoders are quiet. Position tests
        hold their original target until a whole window is inside its bound.
        """
        for attempt in range(1,4):
            positions=[];control_errors=[]
            window=self.observe(self.config['settle_time_s'],command,record=record,
                                motor_positions=positions if target is not None else None,
                                **(dict(output_feedback=True,control_errors=control_errors) if output_feedback else {}))
            check=dict(attempt=attempt,device_seconds=delta(window[-1].cycle_tick,window[0].cycle_tick)/6000000,
                       samples=len(window),settled=False)
            checks.append(check)
            if noise is not None:
                if any(r.physical_pwm for r in window[-5:]):
                    raise ValueError('PWM did not return to zero before a start.')
                output=[0]
                for a,b in zip(window,window[1:]):output.append(output[-1]+((b.output_raw-a.output_raw+2048)%4096-2048))
                spans=dict(motor_unwrapped=max(r.motor_unwrapped for r in window)-min(r.motor_unwrapped for r in window),
                           output_raw=max(output)-min(output))
                check.update(raw_span=spans,raw_limit={key:noise[key]+2 for key in spans})
                check['settled']=all(spans[key]<=noise[key]+2 for key in spans)
            else:
                if not positions or any(not math.isfinite(value) for value in positions):
                    raise ValueError('Finite observed motor positions are required for settling.')
                errors=[value-target for value in positions]
                maximum=max(map(abs,errors));median=statistics.median(errors)
                check.update(median_error_rad=median,maximum_error_rad=maximum,
                             error_limit_rad=self.config['return_error_rad'])
                if output_feedback:
                    if not control_errors or any(not math.isfinite(v) for v in control_errors):
                        raise ValueError('Finite original motor control errors are required.')
                    check.update(feedback='output',original_motor_control_rms_rad=math.sqrt(statistics.fmean(v*v for v in control_errors)))
                check['settled']=maximum<=self.config['return_error_rad']
            if check['settled']:return window
        raise ValueError(('Both encoders did not settle before the next threshold trial' if noise is not None else
                          'Measured '+('output' if output_feedback else 'motor')+' tracking did not settle inside the configured return bound')+
                         ' after three complete observation windows.')

    def capture(self,recipe,stage):
        receipts=[];rest=[];settling=[];failure=None
        try:
            if isinstance(recipe,IdentificationRecipe):
                noise=self.run.metrics['source_sensors']['noise_span']
                self.arm(_IdentificationPreparation(recipe),recipe.period)
                window=self.settled_window(None,rest,settling,noise=noise)
                self.endpoint.assert_released()
                # The original GUI captures getPosition(True) after setup; zero is only its wrap reference.
                recipe.bind(self.source.servo,start_at_current_position=True)
                recipe.provenance['start_position_receipt']=asdict(window[-1])
                self.source.recipe=recipe
            else:self.arm(recipe,recipe.period)
            while not recipe.state().get('doneRunning'):
                receipt=self.cycle();receipts.append(receipt)
                self.run.progress(stage,recipe.state().get('t',0),fraction=recording_fraction(recipe))
            result=recipe.result()
            result['cadence']=cadence(receipts,recipe.period,self.config['cadence_tolerance'])
            return result
        except BaseException as error:
            failure=error;raise
        finally:
            # Materialize recordings only after release; retain the original acquisition error.
            self._cleanup(stage,failure,(stage+'-capture.json',lambda:archive.durable_json(
                self.run.directory/(stage+'-capture.json'),dict(
                    complete=not recipe.failed and not recipe.cancelled and recipe.state().get('doneRunning',False),
                    rows=recipe.state().get('out',[]),receipts=[asdict(r) for r in receipts],provenance=recipe.provenance,
                    preparation=dict(receipts=[asdict(r) for r in rest],settling=settling)))))

    def sensors(self):
        gains=profile.decode(self.current['body'][:4844])['initial_gains'];rows=[];failure=None
        try:
            self.arm(Observe(gains));self.observe(max(1.,30*self.period),record=rows)
            timing=cadence(rows,self.period,self.config['cadence_tolerance'])
            if any(r.physical_pwm for r in rows):raise ValueError('Released sensor acquisition reported PWM.')
            spans={key:max(getattr(r,key) for r in rows)-min(getattr(r,key) for r in rows)
                   for key in ('motor_unwrapped','output_raw')}
            # AS phase may cross zero at rest; unwrap before measuring its noise span.
            output=[0]
            for a,b in zip(rows,rows[1:]):output.append(output[-1]+((b.output_raw-a.output_raw+2048)%4096-2048))
            spans['output_raw']=max(output)-min(output)
            result=dict(cadence=timing,noise_span=spans,as5600_magnet_diagnostics='unavailable',state='fresh_paired_acquisition')
        except BaseException as error:
            failure=error;raise
        finally:
            self._cleanup('encoders',failure,('encoders-capture.json',lambda:archive.durable_json(
                self.run.directory/'encoders-capture.json',[asdict(r) for r in rows])))
        return result

    def range(self,noise):
        from servoproject_range import probe
        p=profile.decode(self.current['body'][:4844]);gains=p['initial_gains'];trials=[];working=[];directions=None;failure=None
        try:
            self.arm(Observe(gains),min(self.config['acquisition_period_s'],self.config['drive_acquisition_period_s']))
            for level in self.config['pwm_levels']:
                passed=True
                for repeat in range(3):
                    for sign in (1,-1):
                        trial=dict(level=level,sign=sign,repeat=repeat,complete=False,rest=[],receipts=[],settling=[])
                        trials.append(trial)
                        rest=self.settled_window(lambda s:s.setOpenLoopControlSignal(0,True),
                                                 trial['rest'],trial['settling'],noise=noise)
                        start=self.source.servo.getPosition(False)
                        duration=self.config['probe_time_s'] if not working else min(self.config['probe_time_s'],
                            max(10*self.period,self.config['probe_time_s']*working[0]/level))
                        rows=probe(self,sign,level,duration,rest,trial,p)
                        motor=(rows[-1].motor_unwrapped-rest[-1].motor_unwrapped+2**31)%2**32-2**31
                        output=0;last=rest[-1].output_raw
                        for r in rows:output+=(r.output_raw-last+2048)%4096-2048;last=r.output_raw
                        source_delta=trial['source_position_end_rad']-start
                        moved=(abs(motor)>noise['motor_unwrapped']+2 and abs(output)>noise['output_raw']+2)
                        trial.update(motor_delta=motor,output_delta=output,source_delta_rad=source_delta,moved=bool(moved))
                        if moved:
                            if sign*source_delta<=0:raise ValueError('Source PWM and source motor position have opposite polarity; correct the explicit setup before fitting.')
                            observed=(1 if sign*motor>0 else -1,1 if sign*output>0 else -1)
                            if directions is None:directions=observed
                            elif directions!=observed:raise ValueError('Motor/output physical directions changed between threshold trials.')
                        passed &= moved
                        trial['complete']=True
                        fraction=len(trials)/(6*len(self.config['pwm_levels']))
                        self.run.progress('range',None,fraction=fraction,
                            message=f'Source range: {fraction:.0%}; PWM {level}/1023, direction {sign:+d}, repetition {repeat+1}/3.')
                if passed:working.append(level)
            if len(working)<2 or working[-1]!=self.config['pwm_levels'][-1]:
                raise ValueError('Two reproducible bidirectional PWM levels, including the ceiling, were not measured.')
            return dict(minimum_pwm=working[0],maximum_pwm=working[-1],working_levels=working,
                        noise_span=noise,raw_directions=directions,
                        trials=[{k:v for k,v in row.items() if k not in ('rest','receipts','stop_receipts')} for row in trials],
                        pwm_ceiling=self.config['arm']['pwm_max'],
                        criterion='Three starts per direction exceed measured rest span plus two raw counts; higher PWM uses shorter bounded pulses.',
                        maximum_internal_motor_gap_s=None,full_speed_range_qualified=False)
        except BaseException as error:
            failure=error;raise
        finally:
            self._cleanup('range',failure,('range-trials.json',lambda:archive.durable_json(
                self.run.directory/'range-trials.json',[
                    dict(row,rest=[asdict(r) for r in row['rest']],receipts=[asdict(r) for r in row['receipts']],
                         stop_receipts=[asdict(r) for r in row.get('stop_receipts',[])]) for row in trials])))

    def returns(self,name='returns'):
        """Measured source position commands, not a gain fit or mechanical accuracy claim."""
        gains=profile.decode(self.current['body'][:4844])['initial_gains'];rows=[];errors=[];motor_errors=[];centers=[];settling=[];failure=None
        output_feedback=gains['outer_speed']>0
        helper,path=source_tree('Helper.py');ns={'math':math}
        _compile([_definition(helper,'SmoothMoveHandler')],ns,path)
        try:
            from servoproject_control import ControlObserve
            self.arm(ControlObserve(gains) if output_feedback else Observe(gains));servo=self.source.servo;center=servo.getPosition(output_feedback)
            move=ns['SmoothMoveHandler'](center,.4)
            for side in (1,-1,1,-1,1,-1):
                for target in (center+side*self.config['return_amplitude_rad'],center):
                    move.set(target,.1)
                    count=0
                    while True:
                        pos,vel=move.getNextRef(self.period);servo.setReference(pos,vel,0)
                        r=self.cycle();rows.append(r);count+=1
                        if pos==target and abs(vel)<1e-12:break
                        if count*self.period>120:raise ValueError('Source return trajectory did not finish.')
                    commanded=servo.refPos/servo.positionUpscaling*servo.getScaling()+servo.getOffset()
                    checks=[];settling.append(dict(target_rad=target,commanded_target_rad=commanded,windows=checks))
                    settled=self.settled_window(lambda s:s.setReference(target,0,0),rows,checks,target=commanded,
                                                **(dict(output_feedback=True) if output_feedback else {}))
                    errors.append(checks[-1]['median_error_rad'])
                    motor_errors.append(checks[-1]['original_motor_control_rms_rad'] if output_feedback else errors[-1])
                    if target==center:
                        # Average only the settled AS phases, unwrapped around the first observation.
                        anchor=settled[0].output_raw
                        centers.append(anchor+statistics.fmean((r.output_raw-anchor+2048)%4096-2048 for r in settled))
            cadence(rows,self.period,self.config['cadence_tolerance'])
            anchor=centers[0];centers=[anchor+(v-anchor+2048)%4096-2048 for v in centers]
            radians_per_count=2*math.pi/4096
            gap=abs(statistics.fmean(centers[::2])-statistics.fmean(centers[1::2]))*radians_per_count
            return dict(errors_rad=errors,maximum_error_rad=max(step['windows'][-1]['maximum_error_rad'] for step in settling),
                        settling=settling,
                        motor_rms_rad=math.sqrt(statistics.fmean(e*e for e in motor_errors)),
                        settling_feedback='output' if output_feedback else 'motor',
                        motor_error_metric='Original getControlError(False), including output compensation' if output_feedback else 'Motor position minus quantized target',
                        output_return_positions_counts=centers,output_gap_rad=gap,
                        output_scatter_rad=max(max(centers[::2])-min(centers[::2]),max(centers[1::2])-min(centers[1::2]))*radians_per_count,
                        criterion_rad=self.config['return_error_rad'],mechanical_accuracy='external_reference_required')
        except BaseException as error:
            failure=error;raise
        finally:
            self._cleanup(name,failure,
                (name+'-capture.json',lambda:archive.durable_json(self.run.directory/(name+'-capture.json'),[asdict(r) for r in rows])),
                (name+'-settling.json',lambda:archive.durable_json(self.run.directory/(name+'-settling.json'),settling)))
