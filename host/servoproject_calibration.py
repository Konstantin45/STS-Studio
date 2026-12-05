"""Studio sequential source calibration, with durable per-stage evidence.

Recipes are uninterrupted experiments. Continue/repeat starts a new experiment,
never resumes an AE or borrows a green prerequisite from a different profile.
"""
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import secrets
import threading
import time
import uuid

import servoproject_archive as archive
import servoproject_profile as profile
import servoproject_slot as slot
import servoproject_parameters as parameters
import servoproject_runner as runner
from servoproject_discovery import stage_metadata,output_frame_metadata
from servoproject_manual import STAGES as MANUAL_TESTS,report_metrics,report_view
from calibration_plot_artifacts import publish
from guided_calibration import STAGES
from research.servoproject_sts.adapter import Receipt, SourceCycleRejected

METHOD='servoproject_7a80c914_sts_banks_v1'
REVIEWED_FIRMWARE_CONTINUATIONS={
    ('34bdf0268fc45b7ce0a0afab74f1bb77','57e2d15eac9298a2cd62ad129b44a3cb'):dict(
        before_version='0.5.25',after_version='0.5.27',
        proof='docs/native-motion-0.5.27.md',
        scope='Native STS planner and latched fault reporting; equivalent finite-bound predicates. Unchanged calibration math, model4892, tables, setup calculator and source-bank trajectories. Native motion requires fresh qualification.'),
    ('d02fc14414648eea66ce652e27b6bb82','57e2d15eac9298a2cd62ad129b44a3cb'):dict(
        before_version='0.5.26',after_version='0.5.27',
        proof='docs/native-motion-0.5.27.md',
        scope='Native STS planner; equivalent finite-bound predicates. Unchanged calibration math, model4892, tables, setup calculator and source-bank trajectories. Native motion requires fresh qualification.'),
    ('47fad58054af79341779ae6896179012','34bdf0268fc45b7ce0a0afab74f1bb77'):dict(
        before_version='0.5.24',after_version='0.5.25',
        proof='docs/source-current-units-0.5.25.md',
        scope='Current protection now uses R69/R28 baseline-relative units; unchanged control math, maps, setup, model4892 and acquisition. Fresh Returns and Readback required.'),
    ('370657d0d3d3ca9eec9b6b7e37e49e8f','6146dab727867fb1eccca1ddb629e80c'):dict(
        before_version='0.5.22',after_version='0.5.23',implementation_commits=['779d2b7','c7cc296'],
        proof='docs/reference-motor-irq.md',
        scope='Acquisition scheduling/ownership only; unchanged 400 kHz I2C, MT 2 kHz, AS 1 kHz, 600 us control, model4892 and source math.'),
    ('6146dab727867fb1eccca1ddb629e80c','47fad58054af79341779ae6896179012'):dict(
        before_version='0.5.23',after_version='0.5.24',implementation_commits=['3450d99','c4e93ff'],
        proof='docs/proofs/source-pwm-table-0.5.24.json',
        scope='Accept original monotonic uint16 PWM tables without clipping; unchanged setup math, model4892, controller and acquisition.',
        calculators=dict(
            before=dict(elf_sha256='1e2cbd3826a537343e7500a758f6e9cf63b0655b5b5d67b9626e05b3a867cc92',
                        symbols_sha256='e372a205d70fe4f176ea31333a206fd394366160814764d9201b594706311dbc'),
            after=dict(elf_sha256='c25845e94852ade09adccaba5a688dcf0345d7ce678533082b12d4ac1dd5ae16',
                       symbols_sha256='86c5a82373063686e4dce819f534082594459a42a769f3ccca406aedc7db9b3d')))}
PLAN=('preflight','encoders','range','drive','controller','rotor','returns','verify')
STAGE_BITS={name:1<<index for index,name in enumerate(PLAN)}
STAGE_BITS['output_map']=1<<8
TESTS=(*PLAN[:6],'output_map',*PLAN[6:])
MANUAL={'output_filter':'AS5600 diagnostics/configuration are not exposed by this firmware.',
        'backlash':'Opposing calibrated loads are required; no source backlash experiment is connected.',
        'observer':'Included source observer coefficients are shown under Motor model; no independent observer experiment.',
        'trajectory_feedforward':'No independent acceleration/feedforward qualification has been recorded.'}
DETAILS={
 'preflight':'Archive and verify identity, committed profile, native settings and explicit acquisition limits.',
 'encoders':'Fresh paired MT6701/AS5600 acquisitions, released PWM and device-clock cadence; magnet diagnostics unavailable.',
 'range':'Three starts in each direction exceed measured rest noise plus two raw encoder counts.',
 'drive':'Complete original identification, device cadence agreement and finite valid original model coefficients.',
 'controller':'Whole-profile save/reboot and measured source-position returns within the configured error bound; no gain optimization claim.',
 'rotor':'Original capture/generator and disjoint phase holdout improvement; return comparison is reported without automatic rejection.',
 'output_map':'Original full-turn output map with external CW/CCW torque, released Ready gates and explicit plot acceptance.',
 'returns':'Adaptive bidirectional speed tests with original dual feedback and six-second output holds; loaded stability needs a separate test.',
 'fixed_output':'Optional clamped-shaft measurement; no profile writes or calibration-stage bits.',
 'lever_load':'Optional bounded lever-load measurement; no profile writes or calibration-stage bits.',
 'stop_contact':'Approach both mechanical stops, preload and retreat; measure reversal delay and settling without changing the profile.',
 'verify':'Exact final SP4/app identity and released native state. This is persistence verification.'}


def root_directory():
    base=Path(os.environ.get('STS_STUDIO_HOME') or os.environ.get('LOCALAPPDATA') or Path.home()/'.local/share')
    return base/'sts-studio'


def plan():
    rows=[dict(id=k,short=STAGES[k][0],title=STAGES[k][1],criterion=DETAILS.get(k,MANUAL.get(k)),
                 state='pending' if k in TESTS+MANUAL_TESTS else 'unavailable',detail=MANUAL.get(k,'')) for k in STAGES]
    rows.append(dict(id='lever_load',short='Loaded check',title='Measure bounded lever-load response',
                     criterion=DETAILS['lever_load'],state='pending',detail=''))
    rows.append(dict(id='stop_contact',short='Approach to stops',title='Measure contact and release response',
                     criterion=DETAILS['stop_contact'],state='pending',detail=''))
    return rows


def is_source(session):
    return bool(session.devices.get(session.selected,{}).get('source_firmware'))


def configuration_change(previous,path,config,first):
    """Keep completed prerequisites bound to reviewed settings and firmware."""
    try:old_raw=path.with_name('configuration.json').read_bytes()
    except OSError as error:raise ValueError('Previous configuration snapshot is required to continue with changed settings.') from error
    if hashlib.sha256(old_raw).hexdigest()!=previous.get('configuration_sha256'):
        raise ValueError('Previous configuration snapshot does not match its recorded SHA-256.')
    new_raw=config.get('_source_bytes')
    if not isinstance(new_raw,bytes) or hashlib.sha256(new_raw).hexdigest()!=config['sha256']:
        raise ValueError('Current configuration snapshot does not match its SHA-256.')
    old,new=json.loads(old_raw),json.loads(new_raw)
    if not isinstance(old,dict) or not isinstance(new,dict):raise ValueError('Configuration snapshots must contain JSON objects.')
    changes={key:dict(before=old.get(key),after=new.get(key)) for key in old.keys()|new.keys()
             if old.get(key)!=new.get(key) or (key in old)!=(key in new)}
    allowed={'drive_acquisition_period_s','drive_motor_settle_time_s'} if first in PLAN and PLAN.index(first)<=PLAN.index('drive') else set()
    migration=REVIEWED_FIRMWARE_CONTINUATIONS.get((old.get('build_id'),new.get('build_id')))
    migration_fields={'build_id','setup_calculator'} if migration and migration.get('calculators') else {'build_id'}
    if migration and set(changes)==migration_fields and old.get('model_bytes')==new.get('model_bytes')==4892:
        if migration.get('calculators'):
            from servoproject_setup import artifact_identity
            for side,settings in (('before',old),('after',new)):
                if artifact_identity(settings['setup_calculator'])!=migration['calculators'][side]:
                    raise ValueError('Setup calculator does not match the reviewed firmware continuation: '+side)
        expected=previous.get('committed_slot_sha256')
        if not isinstance(expected,str) or len(expected)!=64 or any(c not in '0123456789abcdef' for c in expected):
            raise ValueError('Reviewed firmware continuation requires the previous exact committed profile hash.')
        allowed=migration_fields
    else:migration=None
    if set(changes)-allowed:
        raise ValueError('Changed settings affect completed prerequisites; start a new chain: '+', '.join(sorted(set(changes)-allowed)))
    result=dict(previous_run_id=previous['run_id'],start_stage=first,
                before_sha256=previous['configuration_sha256'],after_sha256=config['sha256'],changes=changes)
    if migration:result['acquisition_firmware']=dict(migration,expected_slot_sha256=expected)
    return result


def live_shafts(run):
    # The status reader samples immutable receipts. Chart work never runs on the lease loop.
    runtime=run.runtime
    epoch=getattr(runtime,'angle_epoch',0)
    sample=None
    paused=getattr(run,'angle_pause',None)
    if paused and len(paused[0])>paused[1]:
        row=paused[0][-1]
        sample=[row[k] for k in ('tick','motor_tick','motor_unwrapped','output_tick','output_raw')]
    elif runtime.source is not None:
        receipt=getattr(runtime,'previous',None)
        if isinstance(receipt,Receipt) and receipt is not getattr(run,'angle_stage_start',None):
            sample=[receipt.cycle_tick,receipt.motor_tick,receipt.motor_unwrapped,receipt.output_tick,receipt.output_raw]
    current=getattr(runtime,'angle_epoch',0)
    return dict(epoch=[getattr(run,'angle_attempt',0),current],point=sample if epoch==current else None,output_frame='sensor')


def status(session):
    run=getattr(session,'calibration_run',None)
    dev=session.devices.get(session.selected,{})
    saved=dev.get('source_profile',{})
    steps=plan()
    mask=saved.get('completed_stage_mask',0) if saved.get('valid') and saved.get('stage_metadata_valid') else 0
    for row in steps:
        if mask&STAGE_BITS.get(row['id'],0):
            row.update(state='completed',detail=f'Recorded in servo profile {saved["generation"]}; read back from the device.')
    persisted=dict(state='idle',method=METHOD,guided=True,id=session.selected,uid=dev.get('uid'),
        steps=steps,sequence=list(TESTS),profile_generation=saved.get('generation'),
        profile_body_crc32=saved.get('body_crc32'),chain_id=saved.get('chain_id'),
        output_map_present=saved.get('output_map_present') if saved.get('valid') else None,
        internal_feedforward=saved.get('internal_feedforward') if saved.get('valid') and saved.get('stage_metadata_valid') else None,
        message=saved.get('stage_metadata_error','Saved stages read from the current servo profile.'),
        saved_profile=True,manual_results=copy.deepcopy(getattr(session,'manual_reports',{}).get(dev.get('uid'),{})))
    if (not isinstance(run,Run) or run.uid!=dev.get('uid') or run.node!=session.selected
            or run.start_port is not session.serial):
        return dict(state='idle',method=METHOD,wizard_plan=plan(),test_plans={k:[k] for k in TESTS+MANUAL_TESTS},persisted_profile=persisted)
    with session.lock:
        # Never copy/encode full recordings while a worker renews a motion lease.
        result=copy.deepcopy({k:v for k,v in run.view.items() if k!='metrics'})
        result['manual_results']=persisted['manual_results']
        if result['state']=='running' and run.thread.is_alive():
            result['live_shafts']=live_shafts(run)
        if not run.thread.is_alive():
            result['metrics']=copy.deepcopy(report_metrics(run.metrics))
            if run.chain_id==persisted['chain_id']:
                persisted.update({k:result[k] for k in ('state','message','final_phase','current_stage','run_id','final_control','control_qualification') if k in result})
                for row in steps:
                    recorded=run.steps[row['id']]
                    state=row['state']
                    if recorded['state'] in ('failed','stopped'):state=recorded['state']
                    elif state!='completed' and recorded['state']=='skipped':state='skipped'
                    elif state!='completed' and recorded['state']=='completed':state='partial'
                    row.update(copy.deepcopy(recorded),state=state)
                    if state=='partial':row['detail']='Completed in this run, but not saved in the current servo profile.'
        result['persisted_profile']=persisted
        return result


def execute(session,command,args):
    if command=='calibration_status':return status(session)
    run=getattr(session,'calibration_run',None)
    if command=='calibration_stop':
        if isinstance(run,Run):run.stop.set()
        return status(session)
    if command=='calibrate_step':
        with session.lock:
            pending=run.view.get('waiting_step') if isinstance(run,Run) else None
            if not pending or any(args.get(k)!=pending[k] for k in ('id','uid','run_id','stage','token')):
                raise ValueError('This action does not identify the pending source stage.')
            action=args.get('action')
            if action not in ('continue','repeat','skip','cancel') or not pending.get('can_'+action,False):raise ValueError('Unavailable stage action.')
            if action=='continue' and pending.get('requires_fixture') and pending['stage']=='output_map':
                if not session.devices[session.selected].get('source_paired_snapshot'):
                    raise ValueError('Released output pauses require the source paired snapshot in firmware 0.5.19 or newer.')
                from servoproject_output import fixture
                keys=('fixture','load_mass_g','pulley_radius_mm','release_supported','drum_ready')
                proposed=dict(run.args,**{k:args[k] for k in keys if k in args})
                fixture(proposed);run.args.update({k:proposed[k] for k in keys if k in proposed})
            if action=='continue' and pending.get('requires_fixture') and pending['stage'] in MANUAL_TESTS:
                from servoproject_manual import fixture
                keys=('fixture','load_mass_g','lever_distance_mm','amplitude_deg','release_supported','clamped','output_guard_counts',
                      'stops_ready','speed_levels_deg_s','acceleration_levels_deg_s2','retreat_deg','pwm_limits_percent',
                      'contact_hold_s','phase_timeout_s','stop_repeats','gain_study','gain_confirmation','gain_confirmation_condition','unloaded_confirmed','comparison_center_deg','recenter_max_deg')
                proposed=dict(test_stage=pending['stage'],**{k:args[k] for k in keys if k in args})
                fixture(proposed)
                run.args.update(proposed)
            if action=='cancel':run.stop.set()
            run.action=action;run.view.pop('waiting_step');run.wake.set()
            return dict(accepted=True,action=action)
    if command=='calibration_reset':
        command='calibrate';args=dict(args,reset=True,guided=True,ready=True,test_stage='preflight')
    if command!='calibrate':raise ValueError('This operation has no source-calibration implementation.')
    if (type(args.get('id')) is not int or args['id']!=session.selected or session.serial is None
            or args.get('uid')!=session.devices[session.selected].get('uid') or args.get('ready') is not True
            or args.get('guided') is not True):
        raise ValueError('Select the source servo, UID and explicitly prepared experiment.')
    if args.get('test_stage') in MANUAL_TESTS:
        if not session.devices[session.selected].get('source_paired_snapshot'):
            raise ValueError('Manual measurements require source paired snapshots in firmware 0.5.19 or newer.')
    elif args.get('test_stage')=='output_map':
        if not session.devices[session.selected].get('source_paired_snapshot'):
            raise ValueError('Released output pauses require the source paired snapshot in firmware 0.5.19 or newer.')
    elif args.get('fixture','bare')!='bare' or any(args.get(k) for k in ('loaded_output','loaded_backlash','output_only','resume_drive_run')):
        raise ValueError('This source workflow supports the free shaft only; loaded/manual tests remain unavailable.')
    request=args.get('request_id')
    if not isinstance(request,str) or not 1<=len(request)<=120:raise ValueError('A request ID is required.')
    cached=getattr(session,'calibration_requests',{})
    if request in cached:
        old=cached[request]
        if old.request_args!=args:raise ValueError('Request ID was reused with different arguments.')
        return copy.deepcopy(old.view)
    if ((run and run.thread.is_alive()) or session.scanning or session.maintenance.get('state')=='running'
            or session.closed.is_set()):raise ValueError('Another device operation owns this connection.')
    first=args.get('test_stage') or args.get('start_stage') or 'preflight'
    if first not in TESTS+MANUAL_TESTS:raise ValueError(MANUAL.get(first,'Unsupported source stage.'))
    if first in MANUAL_TESTS and args.get('test_stage')!=first:raise ValueError('Start manual measurements separately.')
    if first=='output_map' and args.get('test_stage')!='output_map':raise ValueError('Start Output map as a separate fixture experiment.')
    if args.get('step_mode','automatic') not in ('automatic','manual'):raise ValueError('Invalid stage mode.')
    c,app,setup=runner.load_config(root_directory()/'source-calibration.json',args['uid'])
    run=Run(session,args,c,app,setup)
    session.calibration_run=run;cached[request]=run;session.calibration_requests=cached
    run.thread.start()
    return status(session)


class Run:
    def __init__(self,session,args,config,application,setup):
        self.session,self.args=session,copy.deepcopy(args)
        self.request_args=copy.deepcopy(args)
        self.node,self.uid=args['id'],args['uid'];self.id=uuid.uuid4().hex
        self.start_port=session.serial;self.stop=threading.Event();self.wake=threading.Event()
        self.guide=None;self.active=None;self.plot_points=[];self.metrics={};self.stage='sequence'
        self.chain_id=args.get('chain_id') or self.id
        if len(self.chain_id)!=32 or any(c not in '0123456789abcdef' for c in self.chain_id):raise ValueError('Invalid chain ID.')
        self.directory=root_directory()/'calibrations'/self.uid/f'id-{self.node}'/self.id
        self.first=args.get('test_stage') or args.get('start_stage') or 'preflight'
        self.observation_only=self.first=='verify' and not args.get('chain_id')
        self.steps={s['id']:s for s in plan()}
        self.expected_slot=None
        self.configuration_change=None
        if self.first!='preflight' and (self.first!='verify' or args.get('chain_id')):
            candidates=[]
            paths=list(self.directory.parent.glob('*/result.json'))
            paths.extend(p for p in self.directory.parent.glob('*/wizard-progress.json') if not p.with_name('result.json').exists())
            for path in paths:
                value=json.loads(path.read_bytes())
                if (not value.get('observation_only') and value.get('method')==METHOD and value.get('chain_id')==self.chain_id
                        and value.get('uid')==self.uid and value.get('id')==self.node):candidates.append((path.stat().st_mtime_ns,path,value))
            if not candidates:raise ValueError('Begin this source chain with Preflight.')
            _,previous_path,previous=max(candidates,key=lambda pair:pair[0])
            change=configuration_change(previous,previous_path,config,self.first) if previous.get('configuration_sha256')!=config['sha256'] else None
            for row in previous['steps']:
                if row['id'] in self.steps:self.steps[row['id']].update(row)
            self.metrics=previous['metrics']
            for field in ('failure','restoration_required','persistence_error','cleanup_errors','host_gc'):
                self.metrics.pop(field,None)
            if change:
                environment=self.metrics.get('effective_environment')
                if (environment and 'arm' not in change['changes'] and
                        environment.get('base_configuration_sha256')==change['before_sha256']):
                    environment['base_configuration_sha256']=change['after_sha256']
                self.metrics.setdefault('configuration_changes',[]).append(change)
                self.configuration_change=change
            # An early read failure has no checkpoint; keep the newest known device state.
            self.expected_slot=next((v['committed_slot_sha256'] for _,_,v in
                sorted(candidates,key=lambda pair:pair[0],reverse=True) if v.get('committed_slot_sha256')),None)
            if not self.expected_slot and self.metrics.get('configuration_changes'):
                self.expected_slot=self.metrics['configuration_changes'][-1].get('acquisition_firmware',{}).get('expected_slot_sha256')
            if 'control_qualification' not in self.args and 'control_qualification' in previous:
                self.args['control_qualification']=previous['control_qualification']
        from servoproject_control import options
        self.args['control_qualification']=options(self.args.get('control_qualification'))
        minutes=args.get('max_minutes',30)
        if type(minutes) not in (int,float) or not 0<minutes<=180:raise ValueError('Select a run limit of at most 180 minutes.')
        self.deadline=time.monotonic()+minutes*60
        self.config=runner.effective_config(config,self.metrics)
        self.runtime=runner.Runtime(self,self.config,application,setup)
        self.view=dict(state='running',method=METHOD,guided=True,stage='sequence',fixture=args.get('fixture','bare'),
            id=self.node,uid=self.uid,run_id=self.id,chain_id=self.chain_id,directory=str(self.directory),
            phase=self.first,current_stage=self.first,steps=list(self.steps.values()),wizard_plan=plan(),
            step_mode=args.get('step_mode','automatic'),test_stage=args.get('test_stage'),start_stage=args.get('start_stage'),
            sequence=list(TESTS),
            control_qualification=self.args['control_qualification'],
            observation_only=self.observation_only,
            configuration_sha256=config['sha256'],metrics=self.metrics,progress=0,message='Preparing source acquisition.',
            test_plans={k:[k] for k in TESTS+MANUAL_TESTS},accepted_for_hardware=False)
        self.thread=threading.Thread(target=self.worker,daemon=False)
        self.last_progress=0

    def begin_stage(self,stage):
        with self.session.lock:
            self.angle_stage_start=getattr(self.runtime,'previous',None)
            self.angle_attempt=getattr(self,'angle_attempt',0)+1
            self.steps[stage].clear()
            self.steps[stage].update(next(row for row in plan() if row['id']==stage),state='running',source_run=self.id)
            self.view.update(phase=stage,current_stage=stage,message=DETAILS[stage],
                             progress=None if stage=='returns' else 0)

    def progress(self,stage,seconds,*,message=None,fraction=None,trial_report=None):
        now=time.monotonic()
        if now-self.last_progress<.25:return
        if not self.session.lock.acquire(blocking=False):return
        try:
            self.view['message']=message if message is not None else f'Original {stage} capture: {seconds:.1f} device seconds.'
            if seconds is not None:self.view['elapsed_s']=seconds
            if fraction is not None:self.view['progress']=fraction
            if trial_report is not None:
                self.steps[stage].update(trial_report=trial_report,completed_moves=trial_report['completed_moves'])
        finally:self.session.lock.release()
        self.last_progress=now

    def checkpoint(self,raw=None):
        if raw is None:raw,_=self.runtime.snapshot()
        self.view['committed_slot_sha256']=hashlib.sha256(raw).hexdigest()
        self.view['steps']=list(self.steps.values())
        archive.durable_json(self.directory/'wizard-progress.json',report_view(self.view))
        with self.session.lock:
            current=self.runtime.current
            self.session.devices.get(self.node,{}).setdefault('source_profile',{}).update(
                valid=True,generation=current['generation'],body_crc32=current['body_crc32'],model_bytes=current['model_bytes'],
                **output_frame_metadata(current['body'][2048:4098],current['body'][4792:4796]),
                **stage_metadata(current['body'][4808:4844]))

    def perform(self,key):
        rt=self.runtime
        if key=='preflight':
            raw,native=self.initial_snapshot
            archive.durable_json(self.directory/'before.json',dict(slot_hex=raw.hex(),native49_hex=native.hex(),identity=rt.endpoint.identity()))
            base,proof=runner.bootstrap_profile(maximum_velocity=self.config['maximum_velocity'],chain_id=self.chain_id,
                output_direction=self.config.get('output_direction',1),pwm_invert=self.config.get('pwm_invert',False))
            self.metrics['bootstrap']=proof
            ceiling=self.config['arm']['pwm_max'];previous=int.from_bytes(native[16:18],'little')
            desired=bytearray(native);desired[16:18]=ceiling.to_bytes(2,'little')
            self.preflight_native=bytes(desired) if previous!=ceiling else None
            self.metrics['native_environment']=dict(pwm_ceiling_before=previous,pwm_ceiling_after=ceiling,
                current_limit_before=int.from_bytes(native[28:30],'little'),
                changed_fields=['maximum_torque_R16_R17'] if previous!=ceiling else [],
                method='Whole SP4 native settings; ordinary reboot initializes RAM PWM ceiling. Original slot/native archived in before.json.')
            return base
        elif key=='encoders':self.metrics['source_sensors']=rt.sensors()
        elif key=='range':
            self.neutral('range-preparation')
            self.metrics['source_range']=rt.range(self.metrics['source_sensors']['noise_span'])
        elif key=='drive':
            from diagnostics.servoproject_oracle.calibration import identify,generate
            from diagnostics.servoproject_oracle.plot_export import export_plots
            self.neutral('drive-preparation')
            bounds=self.metrics['source_range']
            recipe=runner.IdentificationRecipe(minimum_pwm=bounds['minimum_pwm'],maximum_pwm=bounds['maximum_pwm'],
                seed=int(self.id[:8],16),acquisition_period_s=self.config['drive_acquisition_period_s'],
                settle_time=self.config['drive_motor_settle_time_s'])
            result=rt.capture(recipe,key)
            model=identify(result['rows']);generator=generate(model,rt.control_period)
            current=profile.decode(rt.current['body'][:4844])
            base,provenance=profile.from_artifacts(generator,force=[0]*512,friction=[0]*512,output=[0]*1025,
                maximum_velocity=current['maximum_velocity'],output_scaling=current['output_scaling'],
                initial_gains=current['initial_gains'],internal_ff=True,pwm_invert=bool(current['flags']&profile.PWM_INVERT),
                stage_mask=0,method_revision=1,chain_id=self.chain_id)
            profile.validate(base)
            self.metrics['source_model']=dict(body_hex=base.hex(),provenance=provenance,generator=generator,cadence=result['cadence'])
            self.parameters(key,parameters.record(key,calculated=base,generator=generator))
            self.plots(key,export_plots(key,model))
        elif key=='controller':
            # The drive stage already saved and read back this model.
            self.parameters(key,parameters.record(key,calculated=rt.current['body'][:4844]))
            self.metrics['controller_returns']=rt.returns()
            self.metrics['included_source_algorithms']=dict(observer='Original ServoModel/Kalman coefficients',
                internal_feedforward=True,physical_check='Smooth source-position trajectories and reversals',
                independent_observer_experiment=False,independent_acceleration_experiment=False)
        elif key=='rotor':
            from servoproject_rotor import fit,compare_returns,plot_experiments
            from diagnostics.servoproject_oracle.plot_export import export_plots
            period=min(self.config['acquisition_period_s'],self.config['drive_acquisition_period_s'])
            recipe=runner.CaptureRecipe('cogging',level=0,acquisition_period_s=period)
            p=profile.decode(rt.current['body'][:4844]);before=profile.encode(p)
            control,velocity,filter_speed,inertia=recipe.parameters
            p['initial_gains'].update(position_speed=int(control),velocity_speed=4*round(velocity/4),
                filter_speed=32*round(filter_speed/32),inertia=1+round((inertia-1)*128)/128,
                outer_speed=0,outer_velocity_gain=1,backlash_size=0)
            p.update(force=[0]*512,friction=[0]*512,output=[0]*1025,flags=p['flags']&profile.PWM_INVERT)
            p['provenance']['stage_mask']=0
            rt.save(profile.encode(p),'rotor-preparation')
            accepted=False;failure=None
            try:
                rows,experiments=self.capture_rotor(recipe)
                model,qualification=fit(rows)
                qualification['experiments']=experiments
                # Capture gains/zero-FF are temporary. Compare maps with the
                # exact previously qualified controller and model flags.
                p=profile.decode(before)
                p['provenance']['stage_mask']=0
                p['force']=profile._generated_table(model.cogging,512,True,'force')
                p['friction']=profile._generated_table(model.reducedFriction,512,True,'friction')
                candidate=profile.encode(p);profile.validate(candidate)
                self.plots(key,plot_experiments(export_plots(key,model),rows,experiments))
                self.metrics['rotor_qualification']=qualification
                self.parameters(key,parameters.record(key,calculated=candidate))
                rt.save(before,'rotor-baseline-controller')
                comparison=dict(baseline=[],candidate=[],checks=[],result='incomplete')
                self.metrics['rotor_returns']=comparison
                baseline=comparison['baseline']
                for i in range(3):
                    self.progress(key,None,message=f'Checking returns without the new rotor map: {i+1} of 3.')
                    baseline.append(rt.returns('rotor-baseline-'+str(i)))
                receipt=rt.save(candidate,'rotor-candidate')
                if receipt:self.parameters(key,parameters.record_transaction(key,receipt))
                measured=comparison['candidate']
                for i in range(3):
                    self.progress(key,None,message=f'Checking returns with the new rotor map: {i+1} of 3.')
                    measured.append(rt.returns('rotor-candidate-'+str(i)))
                compare_returns(baseline,measured,report=comparison)
                degrees=lambda value:f'{math.degrees(value):.6f}°'
                labels={'motor_rms_rad':'Motor tracking RMS','output_gap_rad':'Output direction gap',
                        'output_scatter_rad':'Output return scatter'}
                self.steps[key]['trial_report']=dict(title='Rotor return comparison',
                    columns=['Metric','Before median','After median','Reference','Assessment'],
                    note='Informational comparison of three baseline and three candidate runs. Exceeding a reference does not block saving or continuation.',
                    rows=[[[labels[c['metric']],'Degrees; internal encoder feedback'],
                           [degrees(c['baseline_median']),'Spread '+degrees(c['baseline_spread'])],
                           [degrees(c['candidate_median']),'Spread '+degrees(c['candidate_spread'])],
                           [degrees(c['upper_bound']),'Spread reference '+degrees(c['spread_upper_bound'])],
                           ['Within reference' if c['median_passed'] and c['spread_passed'] else 'Above reference',
                            ('Median within' if c['median_passed'] else 'Median above')+'; '+
                            ('spread within' if c['spread_passed'] else 'spread above')]] for c in comparison['checks']])
                accepted=True
            except BaseException as error:
                failure=error;raise
            finally:
                if not accepted and not rt.install_pending and not self.stop.is_set():
                    try:rt.save(before,'rotor-restore')
                    except Exception as error:
                        self.metrics.setdefault('cleanup_errors',[]).append(dict(run_id=self.id,stage=key,
                            operation='rotor-restore',error_type=type(error).__name__,message=str(error)))
                        self.metrics['restoration_required']='Profile restoration failed; reconnect before an explicit profile save.'
                        if failure is None:raise
                elif not accepted:
                    self.metrics['restoration_required']='Stopped or uncertain profile write; reconnect before an explicit profile save.'
        elif key=='output_map':
            from servoproject_output import perform
            perform(self)
        elif key=='returns':
            from servoproject_control import qualify,report
            if self.metrics.get('source_output',{}).get('accepted'):
                from servoproject_output import ready
                ready(self,'bare','Remove the external fixture and load. Press Ready only with the bare shaft free and hands away.',stage='returns')
                self.args['fixture']='bare'
            self.metrics['source_returns']=qualify(self)
            evidence=self.metrics['source_control_qualification']
            self.steps[key]['trial_report']=report(evidence)
            self.view['final_control']={k:evidence[k] for k in ('gains','outer_coefficient','complementary_a','loaded_verification')}
            self.view['final_control']['qualification_scope']='Measured bare-shaft envelope only'
            self.view['final_control']['envelope']=evidence['measurements']['envelope']
        elif key=='verify':
            rt.endpoint.assert_released()  # persist_passes supplies the actual final readback.
            if self.metrics.get('source_control_qualification',{}).get('qualified'):
                from servoproject_control import report
                self.steps[key]['trial_report']=report(self.metrics['source_control_qualification'])
            if self.observation_only:
                self.view['observed_environment']=dict(pwm_max=int.from_bytes(rt.native[16:18],'little'),
                    generation=rt.current['generation'],allowed_for_motion=False)
                self.steps[key]['trial_report']=dict(title='Saved device environment',
                    columns=['Observed setting','Value','Scope'],rows=[[
                        ['PWM ceiling'],[str(self.view['observed_environment']['pwm_max'])+'/1000'],
                        ['Read only; not motion permission']]])

    def capture_rotor(self,recipe):
        from servoproject_rotor import phase_samples
        rows=[];experiments=[];prepared=self.runtime.current['body']
        evidence=dict(experiments=experiments,complete=False,level=0,period_s=recipe.period,
            time_columns='Unchanged device-relative time within each independent experiment; no joined timeline.')
        self.metrics['rotor_acquisition']=evidence
        for number in range(1,4):
            stage='rotor' if number==1 else 'rotor-'+str(number)
            if number>1:recipe=runner.CaptureRecipe('cogging',level=0,acquisition_period_s=recipe.period)
            result=self.runtime.capture(recipe,stage)
            if self.runtime.current['body']!=prepared:raise ValueError('Rotor preparation changed between complete experiments.')
            start=len(rows);rows.extend(result['rows'])
            counts=phase_samples(rows)
            experiments.append(dict(number=number,file=stage+'-capture.json',row_start=start,row_count=len(result['rows']),
                provenance=result['provenance'],cadence=result['cadence'],generation=self.runtime.current['generation'],
                body_crc32=self.runtime.current['body_crc32']))
            evidence.update(phase_samples=counts,rows=len(rows),complete=min(counts)>=16)
            archive.durable_json(self.directory/'rotor-experiments.json',evidence)
            if evidence['complete']:return rows,experiments
            self.progress('rotor',None,message=f'Rotor coverage: {sum(n>=16 for n in counts)}/64 phases have 16 samples; completed experiment {number}/3.')
        raise ValueError('Rotor coverage remains below sixteen samples per phase after three complete original experiments.')

    def neutral(self,purpose):
        base,_=runner.bootstrap_profile(maximum_velocity=self.config['maximum_velocity'],chain_id=self.chain_id,
            output_direction=self.config['output_direction'],pwm_invert=self.config['pwm_invert'])
        self.runtime.save(base,purpose)

    def persist_passes(self,completed=None,*,base=None,reset=False):
        current=profile.decode(base or self.runtime.current['body'][:4844])
        if current['provenance']['chain_id']!=self.chain_id:
            raise ValueError('Current profile does not belong to this calibration chain; completed stages were not saved.')
        mask=sum(bit for key,bit in STAGE_BITS.items() if self.steps[key]['state']=='completed')
        if completed:mask|=STAGE_BITS[completed]
        if completed=='drive':mask&=15
        elif completed=='rotor':mask&=63
        elif completed=='output_map':mask&=~(STAGE_BITS['returns']|STAGE_BITS['verify'])
        if reset:mask=0
        receipt=None
        current['provenance']['stage_mask']=mask
        native=getattr(self,'preflight_native',None)
        if (self.runtime.current is None or profile.encode(current)!=self.runtime.current['body'][:4844]
                or native is not None and native!=self.runtime.current['native49']):
            receipt=self.runtime.save(profile.encode(current),'completed-stages',**(dict(native49=native) if native is not None else {}))
            self.preflight_native=None
        expected=slot.encode(self.runtime.current['body'],native49=self.runtime.current['native49'],
                             generation=self.runtime.current['generation'])
        raw,_=self.runtime.snapshot(allow_invalid=True) if reset else self.runtime.snapshot()
        if raw!=expected:raise ValueError('Saved profile parameters and stage bits did not read back exactly.')
        actual=profile.decode(self.runtime.current['body'][:4844])['provenance']['stage_mask']
        if actual!=mask:raise ValueError('Completed stage mask did not read back exactly.')
        self.metrics['completed_stage_mask']=mask
        if receipt:self.metrics['completed_stage_receipt']=dict(receipt,stored_profile_hex=self.runtime.current['body'].hex(),readback=True)
        if completed in parameters.STAGES:
            evidence=dict(self.metrics.get('servoproject_parameters',{}).get(completed,{}))
            evidence.update(parameters.record(completed,stored=self.runtime.current['body'][:4844]))
            self.parameters(completed,evidence)
        for key,bit in STAGE_BITS.items():
            if self.steps[key]['state']=='completed' and not mask&bit:
                self.steps[key].update(state='pending',detail='Saved model changed; repeat this dependent stage.')
        self.view['committed_slot_sha256']=hashlib.sha256(raw).hexdigest()
        self.metrics['source_readback']=dict(generation=self.runtime.current['generation'],
            body_crc32=self.runtime.current['body_crc32'],stage_mask=actual,slot_sha256=self.view['committed_slot_sha256'],torque=0,
            mechanical_accuracy='external_reference_required')
        return raw

    def parameters(self,stage,value):
        self.metrics.setdefault('servoproject_parameters',{})[stage]=value
        self.steps[stage]['parameter_table']=parameters.table(stage,value)

    def plots(self,stage,bundle):
        reference=publish(bundle,uid=self.uid,run_id=self.id,stage=stage)
        self.metrics.setdefault('servoproject_plots',{})[stage]=reference
        self.steps[stage]['plot_artifact']=reference

    def worker(self):
        if self.first in MANUAL_TESTS:
            from servoproject_manual import worker
            return worker(self)
        key=self.first;chain_verified=False;accepted=None;experiment_complete=False
        outcome='failed';message='Source run ended before completion.'
        try:
            self.directory.mkdir(parents=True)
            archive.durable_json(self.directory/'request.json',self.request_args)
            if '_source_bytes' in self.config:
                raw_config=self.config['_source_bytes']
                if hashlib.sha256(raw_config).hexdigest()!=self.config['sha256']:
                    raise ValueError('Configuration bytes changed before starting the worker.')
                archive.durable_bytes(self.directory/'configuration.json',raw_config)
            self.initial_snapshot=self.runtime.snapshot(allow_invalid=self.first=='preflight' and not self.expected_slot)
            raw,_=self.initial_snapshot
            if self.expected_slot and hashlib.sha256(raw).hexdigest()!=self.expected_slot:
                raise ValueError('Committed profile changed after the prerequisite chain; start a new chain.')
            if self.configuration_change and 'acquisition_firmware' in self.configuration_change:
                self.configuration_change['acquisition_firmware']['verified_slot_sha256']=hashlib.sha256(raw).hexdigest()
            if self.first!='preflight':
                if not self.observation_only and int.from_bytes(self.runtime.current['native49'][16:18],'little')!=self.config['arm']['pwm_max']:
                    raise ValueError('Configured PWM ceiling differs from the saved native environment; begin a fresh Preflight.')
                saved=profile.decode(self.runtime.current['body'][:4844])['provenance']
                if self.first=='verify' and not self.args.get('chain_id'):
                    self.chain_id=saved['chain_id'];self.view['chain_id']=self.chain_id
                if saved['chain_id']!=self.chain_id:raise ValueError('Current profile does not belong to this calibration chain.')
                for stage,bit in STAGE_BITS.items():
                    self.steps[stage]['state']='completed' if saved['stage_mask']&bit else 'pending'
                if self.first!='verify':
                    for stage in (PLAN[:6] if self.first=='output_map' else PLAN[:PLAN.index(self.first)]):
                        if not saved['stage_mask']&STAGE_BITS[stage]:raise ValueError('Save source prerequisite '+stage+' first.')
            chain_verified=True
            keys=[self.first] if self.args.get('test_stage') else TESTS[TESTS.index(self.first):]
            for key in keys:
                while True:
                    self.runtime.check()
                    self.begin_stage(key)
                    accepted=self.runtime.current['body'][:4844] if key in ('range','drive') else None
                    experiment_complete=False
                    try:candidate=self.perform(key)
                    except Exception as error:
                        from servoproject_output import Skipped
                        if key=='output_map' and not self.args.get('test_stage') and isinstance(error,Skipped):
                            self.steps[key].update(state='skipped',detail=str(error));break
                        raise
                    experiment_complete=True
                    base=accepted if key=='range' else bytes.fromhex(self.metrics['source_model']['body_hex']) if key=='drive' else candidate
                    try:
                        raw=(self.runtime.snapshot()[0] if self.observation_only else
                             self.persist_passes(None if self.args.get('reset') else key,base=base,reset=self.args.get('reset',False)))
                    except Exception as error:
                        self.metrics['persistence_error']=dict(error_type=type(error).__name__,message=str(error))
                        raise
                    with self.session.lock:
                        if self.args.get('reset'):self.steps={row['id']:row for row in plan()}
                        else:self.steps[key].update(state='recorded' if self.observation_only else 'completed',detail=DETAILS[key],source_run=self.id)
                    self.checkpoint(raw)
                    if self.args.get('step_mode','automatic')!='manual':break
                    self.action=None;self.wake.clear()
                    with self.session.lock:self.view['waiting_step']=dict(id=self.node,uid=self.uid,run_id=self.id,
                        stage=key,token=secrets.token_hex(16),attempt=1,can_continue=True,can_repeat=False,message=DETAILS[key])
                    while not self.wake.wait(.1):self.runtime.check()
                    break
            outcome='completed'
            message=('Calibration reset: neutral coefficients, zero maps and zero completed-stage bits read back from the servo.'
                if self.args.get('reset') else 'Requested source experiments and completed-stage profile readback finished. External mechanical accuracy remains unqualified.')
            if self.observation_only:message=f"Saved profile read back: PWM ceiling {self.view['observed_environment']['pwm_max']}/1000. Parameters and stage bits unchanged; no motion permission adopted."
        except Exception as error:
            diagnostic=self.metrics.get('failure',{}).get('diagnostic',getattr(error,'diagnostic',None))
            self.metrics['failure']=dict(stage=key,run_id=self.id,error_type=type(error).__name__,message=str(error))
            if diagnostic is not None:self.metrics['failure']['diagnostic']=copy.deepcopy(diagnostic)
            if isinstance(error,SourceCycleRejected):
                self.metrics['failure'].update(result=error.result,faults=error.faults)
            from servoproject_output import Skipped
            outcome='skipped' if isinstance(error,Skipped) else 'stopped' if isinstance(error,runner.Stopped) else 'failed'
            self.steps[key].update(state=outcome,detail=str(error))
            message=str(error);self.view.update(message=message,final_phase=key)
            if accepted is not None and not experiment_complete:
                if not self.runtime.install_pending and not self.stop.is_set() and not self.metrics.get('restoration_required'):
                    try:self.runtime.save(accepted,key+'-restore')
                    except Exception as cleanup:
                        self.metrics['restoration_required']=str(cleanup)
                        message+=' Profile restoration: '+str(cleanup)
                else:self.metrics.setdefault('restoration_required','Stopped or uncertain write; accepted profile was not restored.')
        finally:
            self.view.pop('waiting_step',None)
            try:
                self.runtime.released()
            except Exception as error:
                outcome='failed';message+=' Release: '+str(error)
                self.view['release_verified']=False
            else:
                self.view['release_verified']=True
                try:
                    if chain_verified and outcome!='completed':self.checkpoint()
                except Exception as error:
                    self.metrics['persistence_error']=dict(error_type=type(error).__name__,message=str(error))
                    outcome='failed';message+=' Profile save/readback: '+str(error)
                    with self.session.lock:
                        self.session.devices.get(self.node,{}).setdefault('source_profile',{}).update(
                            stage_metadata_valid=False,stage_metadata_error=str(error))
            self.view.update(state=outcome,message=message,steps=list(self.steps.values()))
            if self.directory.is_dir():archive.durable_json(self.directory/'result.json',report_view(self.view))


def report(result):
    return dict(summary=dict(run_outcome=result['state'],decision=result['message']),plots=[],
                guided=True,steps=result['steps'],metrics=report_metrics(result['metrics']),wizard_plan=plan(),
                chain_id=result['chain_id'],method=METHOD,fixture=result.get('fixture','bare'),test_stage=result.get('test_stage'),
                start_stage=result.get('start_stage'),sequence=list(TESTS),prerequisite_steps=[],
                manual_result=result.get('manual_result'))
