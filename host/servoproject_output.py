"""Original output fit with released operator gates and a continuous raw-MT reference."""
from dataclasses import asdict
import math
import time

import numpy as np

import device
import servoproject_archive as archive
import servoproject_parameters as parameters
import servoproject_profile as profile
from servoproject_runner import Observe,Stopped,cadence,recording_fraction
from diagnostics.servoproject_oracle.calibration import load
from diagnostics.servoproject_oracle.plot_export import export_plots
from research.servoproject_sts.adapter import DeviceClock
from research.servoproject_sts.capture import CaptureRecipe,source_tree,_definition,_compile


class Skipped(Exception):
    pass


def fixture(args):
    if args.get('fixture') not in ('drum','external_constant_torque'):
        raise ValueError('Full output mapping needs a drum or external constant-torque fixture through a complete turn; a bare shaft or limited-angle lever is not this experiment.')
    automatic=args.get('fixture')=='drum' and args.get('drum_ready') is True
    if not automatic and args.get('release_supported') is not True:
        raise ValueError('Confirm that the hanging load is supported during torque-off preparation and direction changes.')
    values={key:args.get(key) for key in ('load_mass_g','pulley_radius_mm')}
    if any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in values.values()):
        raise ValueError('Record positive finite load mass and torque radius before preparing output mapping.')
    return dict(type=args['fixture'],mass_g=values['load_mass_g'],radius_mm=values['pulley_radius_mm'],
                release_supported=args.get('release_supported') is True,automatic_full_turn=automatic)


class OutputCapture(CaptureRecipe):
    """Freeze original callbacks during release; keep the same physical motor origin across ARM."""
    def __init__(self,p,*,period,reversed_motor=False):
        g=p['initial_gains']
        super().__init__('output',control_parameters=(g['position_speed'],g['velocity_speed'],g['filter_speed'],g['inertia']),
                         acquisition_period_s=period)
        self.scale=p['output_scaling'];self.motor_scale=4*self.scale/345*(-1 if reversed_motor else 1)
        self.origin=None;self.last_counts=None;self.generation=None;self.epochs=[];self.pauses=[];self.original_rows=[]
        self.epoch_clock=DeviceClock(6_000_000)
        self.provenance.update(pause_adapter='Released CW/CCW Ready gates; original nominal callback time pauses, device time does not.',
            motor_reference='One raw MT14 origin across ARM. Error column uses raw AS minus geared raw MT; original position/time columns and generator remain unchanged.',
            motor_units_per_raw_count=self.motor_scale,epochs=self.epochs)

    def track(self,r):
        self.epoch_clock.observe(r.cycle_tick)
        if self.generation is not None and r.generation!=self.generation:
            raise ValueError('Profile generation changed during the output experiment.')
        self.generation=r.generation
        counts=(r.motor_count,r.output_count)
        if self.last_counts and any(((n-o)&0xffffffff)>=2**31 for n,o in zip(counts,self.last_counts)):
            raise ValueError('Sensor acquisition counters restarted; discard the interrupted output experiment.')
        self.last_counts=counts

    def physical_output(self,r):
        source=(self.proxy.servo.getPosition(True)-self.proxy.servo.getOffset())/self.proxy.servo.getScaling()
        phase=(65535-r.output_raw*16)*abs(self.scale) if self.scale<0 else r.output_raw*16*self.scale
        turn=65536*abs(self.scale)
        return phase+round((source-phase)/turn)*turn

    def read(self,r):
        self.track(r)
        raw_output=self.physical_output(r)
        if self.origin is None:
            self.origin=dict(receipt=asdict(r),motor_raw=r.motor_unwrapped,output_units=raw_output)
            self.provenance['common_origin']=self.origin
        before=len(self.state()['out'])
        super().read(r)
        rows=self.state()['out']
        # Preserve the upstream phase coordinate and its interpolation timing;
        # only cancel the new AS-derived motor origin introduced by re-ARM.
        if len(rows)>before:
            self.original_rows.append(list(rows[-1]))
            moved=(r.motor_unwrapped-self.origin['motor_raw']+2**31)%2**32-2**31
            rows[-1][2]=raw_output-(self.origin['output_units']+moved*self.motor_scale)

    def resume(self,servo,receipt):
        self.track(receipt)
        self.proxy.servo=servo
        self.epochs.append(dict(receipt=asdict(receipt),nominal_time_s=self.state()['t'],
                                source_motor_position=servo.getPosition(False),source_output_position=servo.getPosition(True)))

    def watch_pause(self,raw):
        (now,mt,motor,ot,output),_=device.decode_source_snapshot(raw)
        self.epoch_clock.observe(now)
        self.clock.observe(now)
        self.pauses.append(dict(tick=now,motor_tick=mt,motor_unwrapped=motor,output_tick=ot,output_raw=output))


def fit(rows,units_per_rev=4096):
    data=np.array(rows,dtype=float)
    if data.ndim!=2 or data.shape[1]!=3 or not np.isfinite(data).all() or len(data)<2:
        raise ValueError('Finite original three-column output measurements are required.')
    # A limited-angle record cannot establish a full-turn 1025-entry map.
    measured=data[data[:,0]>=1,1]
    if len(measured)<2 or np.ptp(measured)*4096/abs(units_per_rev)<4092:
        raise ValueError('Output travel did not cover a full turn to the original four-count map resolution; no full-turn map may be applied.')
    tree,path=source_tree('OutputEncoder.py');ns=vars(load()).copy()
    _compile([_definition(tree,'OutputEncoderCalibrationGenerator')],ns,path)
    generator=ns['OutputEncoderCalibrationGenerator']
    if generator.checkForInvertedEncoder(data):raise ValueError('Original output check found inverted encoder feedback.')
    model=generator(data.copy(),True,units_per_rev)
    table=profile._generated_table(model.meanList,1025,True,'output')
    return model,table


def ready(run,phase,message,capture=None,*,stage='output_map',requires_fixture=False):
    import secrets
    rt=run.runtime;rt.released();run.action=None;run.wake.clear()
    deadline=run.deadline;paused=time.monotonic();run.deadline=math.inf
    with run.session.lock:
        if capture is not None:run.angle_pause=(capture.pauses,len(capture.pauses))
        run.view['waiting_step']=dict(id=run.node,uid=run.uid,run_id=run.id,stage=stage,phase=phase,
            token=secrets.token_hex(16),can_continue=True,can_repeat=False,can_skip=True,can_cancel=True,
            released=True,requires_fixture=requires_fixture,message=message)
    last=0
    try:
        while not run.wake.wait(.1):
            rt.check()
            if capture is not None and time.monotonic()-last>=.25:
                capture.watch_pause(device.read_registers(run.start_port,run.node,0xa5,20,allow_alarm_status=True))
                last=time.monotonic()
        rt.check()
        if run.action=='skip':raise Skipped('Output map skipped; no candidate applied.')
        if run.action!='continue':raise Stopped('Output map cancelled by operator.')
    finally:
        run.angle_pause=None
        run.deadline=deadline+time.monotonic()-paused
        run.view.pop('waiting_step',None)


def _resume(rt,capture,gains):
    target=capture.state()['refPos']
    rt.arm(Observe(gains),capture.period)
    servo=rt.source.servo;capture.resume(servo,rt.source.bus.last_receipt)
    positioning=capture.epochs[-1]['positioning_receipts']=[]
    helper,path=source_tree('Helper.py');ns={'math':math}
    _compile([_definition(helper,'SmoothMoveHandler')],ns,path)
    move=ns['SmoothMoveHandler'](servo.getPosition(True),.4);move.set(target,.1)
    for _ in range(math.ceil(120/capture.period)):
        pos,vel=move.getNextRef(capture.period);servo.setReference(pos,vel,0)
        receipt=rt.cycle();capture.track(receipt);capture.clock.observe(receipt.cycle_tick)
        positioning.append(asdict(receipt))
        if pos==target and abs(vel)<1e-12:break
    else:raise ValueError('Output resume positioning did not finish.')
    rt.source.recipe=capture


def perform(run):
    rt=run.runtime;before=rt.current['body'][:4844];p=profile.decode(before)
    evidence=run.metrics['source_output']=dict(accepted=False,original_profile_hex=before.hex())
    period=min(run.config['acquisition_period_s'],run.config['drive_acquisition_period_s'])
    prepared=profile.decode(before);prepared['output']=[0]*1025
    prepared['initial_gains'].update(outer_speed=0,outer_velocity_gain=1,backlash_size=0)
    prepared['provenance']['stage_mask']=0
    capture=OutputCapture(prepared,period=period,reversed_motor=bool(rt.native[18]&128))
    receipts=[];segments=[];failure=None;accepted=False
    try:
        ready(run,'prepare','Place the weight near the drum, with one full turn available to lower it clockwise. Ready starts the automatic sweeps; do not turn the drum by hand.',requires_fixture=True)
        evidence['fixture']=fixture(run.args)
        rt.save(profile.encode(prepared),'output-preparation')
        rt.arm(capture,period)
        gates=set()
        if evidence['fixture']['automatic_full_turn']:
            servo=rt.source.servo
            capture.begin_output_range(servo.getPosition(True),
                run.config['output_direction']*65536*abs(p['output_scaling'])*servo.getScaling())
            gates.add('cw')
        while not capture.state().get('doneRunning'):
            if any(capture.inversion_checks):raise ValueError('Original output check found inverted encoder feedback.')
            t=capture.state()['t'];phase=None
            if t>=0 and 'cw' not in gates:phase='cw'
            elif abs(t-capture.state()['runTime']/2)<3 and 'ccw' not in gates:phase='ccw'
            if phase:
                if receipts:segments.append(cadence(receipts,period,run.config['cadence_tolerance']));receipts=[]
                ready(run,phase,'Support the weight and rewind the cable onto the other side without turning the drum. Place the weight near the drum so it lowers counterclockwise. Ready starts the second sweeps.',capture)
                _resume(rt,capture,prepared['initial_gains']);gates.add(phase)
            r=rt.cycle();receipts.append(r)
            run.progress('output_map',capture.state()['t'],fraction=recording_fraction(capture),message=(
                'Move the unpowered shaft through a complete turn, then leave it in the middle for range confirmation.' if t<0 else
                'Recording the original output sweep with '+('CCW' if 'ccw' in gates else 'CW')+' external torque.'))
        segments.append(cadence(receipts,period,run.config['cadence_tolerance']))
        rt.released();result=capture.result();model,table=fit(result['rows'],65536*abs(p['output_scaling']))
        evidence.update(cadence=segments,provenance=capture.provenance,table=table)
        run.plots('output_map',export_plots('output_map',model))
        candidate=profile.decode(before);candidate['output']=table
        candidate['provenance']['stage_mask']=(candidate['provenance']['stage_mask']|256)&~(64|128)
        body=profile.encode(candidate)
        run.parameters('output_map',parameters.record('output_map',calculated=body))
        ready(run,'review','Review the original measured error and compensation plot. Apply saves this output map; Skip keeps the previous profile.')
        rt.save(body,'output-candidate');accepted=True;evidence['accepted']=True
    except BaseException as error:
        failure=error;raise
    finally:
        rt._cleanup('output-map',failure,('output-capture.json',lambda:archive.durable_json(
            run.directory/'output-capture.json',dict(rows=capture.state().get('out',[]),original_rows=capture.original_rows,
            receipts=capture.receipts,pauses=capture.pauses,provenance=capture.provenance,accepted=accepted))))
        if not accepted and not rt.install_pending and not run.stop.is_set():
            try:rt.save(before,'output-restore')
            except Exception as error:
                run.metrics['restoration_required']='Previous output profile could not be restored: '+str(error)
                if failure is None:raise
        elif not accepted:
            run.metrics['restoration_required']='Stopped or uncertain save; original output profile remains in source_output.original_profile_hex.'
