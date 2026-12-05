from dataclasses import dataclass
import hashlib
import copy
import json
import math
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

import servoproject_manual as manual
import servoproject_profile as profile
import servoproject_slot as slot
from servoproject_bootstrap import bootstrap_profile
from servoproject_runner import Stopped
from research.servoproject_sts.adapter import SourceLeaseExpired


@dataclass
class Receipt:
    cycle_tick:int
    motor_tick:int
    output_tick:int
    motor_count:int
    output_count:int
    motor_unwrapped:int
    output_raw:int
    physical_pwm:int
    pwm_tick:int
    sequence:int


class Servo:
    positionUpscaling=32
    def __init__(self,rt):self.rt=rt;self.refPos=0;self.request=(0.,0.,None)
    def getScaling(self):return 2*math.pi/4096
    def getOffset(self):return 0
    def getPosition(self,output=True):return self.rt.position+(0 if output else .04)
    def getControlError(self,output=True):return 0 if output else .001
    def setReference(self,pos,vel,effort):
        self.refPos=round(pos/self.getScaling()*32);self.request=(self.refPos/32*self.getScaling(),vel,None)
    def setOpenLoopControlSignal(self,pwm,raw):self.request=(None,0,pwm)


class Runtime:
    def __init__(self):
        p=profile.decode(bootstrap_profile(maximum_velocity=1000,chain_id='11'*16)[0])
        p['initial_gains']['outer_speed']=2
        self.current=dict(body=profile.encode(p),generation=28,body_crc32=123)
        self.tick=100000;self.number=0;self.motor=100;self.duty=0;self.edge=self.tick;self.position=1.
        self.period=.01;self.source=None;self.releases=0;self.commands=[];self.cancel_at=None;self.move_clamp=False
        self.config={'arm':{'pwm_max':1000}};self.never_settle=False
        self.save=Mock(side_effect=AssertionError('Manual measurement wrote the profile'))
    def arm(self,recipe,period=None,*,pwm_max=None):
        if pwm_max is not None:assert pwm_max==80
        self.released();self.period=period or .01;self.source=SimpleNamespace(servo=Servo(self),
            bus=SimpleNamespace(lease_ticks=1500000,last_receipt=self._row()))
    def _row(self):
        return Receipt(self.tick,self.tick-20,self.tick-40,self.number+1,self.number+1,self.motor,
            round(self.position*4096/(2*math.pi))%4096,self.duty,self.edge,self.number+1)
    def cycle(self):
        self.number+=1;self.tick+=round(self.period*6000000)
        if self.number==self.cancel_at:raise Stopped('Cancelled')
        pos,vel,pwm=self.source.servo.request
        if pos is not None:self.position=pos
        if self.duty:self.motor+=self.duty if self.never_settle else round((self.duty*10-self.motor)*.4)
        if self.move_clamp and self.duty:self.position+=.02
        row=self._row();self.source.bus.last_receipt=row
        if pwm is not None:
            self.commands.append((pwm,self.source.bus.lease_ticks))
            if pwm!=self.duty:self.duty=pwm;self.edge=self.tick+10
        return row
    def observe(self,duration,record=None):
        rows=[self.cycle() for _ in range(math.ceil(duration/self.period)+1)]
        if record is not None:record.extend(rows)
        return rows
    def released(self):self.duty=0;self.source=None;self.releases+=1
    def _cleanup(self,stage,failure,*artifacts):
        self.released()
        for name,action in artifacts:action()
    def snapshot(self):return b'unchanged-slot',bytes(49)


def run_at(folder,key='fixed_output'):
    args=dict(test_stage=key,fixture='clamped_output' if key=='fixed_output' else 'lever',
        clamped=True,release_supported=True,load_mass_g=200,lever_distance_mm=111,amplitude_deg=3)
    return SimpleNamespace(runtime=Runtime(),args=args,config=dict(acquisition_period_s=.02,
        drive_acquisition_period_s=.01,settle_time_s=.05,cadence_tolerance=.1),metrics={},
        directory=Path(folder),view={},progress=Mock(),first=key,expected_slot=None,chain_id='11'*16,
        checkpoint=Mock(),begin_stage=Mock(),stop=threading.Event(),uid='22'*12,id='33'*16)


class ManualTests(unittest.TestCase):
    def test_ui_and_archive_reports_do_not_traverse_or_discard_raw_acquisitions(self):
        import servoproject_calibration as flow
        from calibration_archive import read_run
        class RawRecording:
            def __deepcopy__(self,memo):raise AssertionError('UI copied raw acquisitions')
        raw=RawRecording()
        metrics=dict(manual_measurement=dict(kind='stop_contact',complete=True,trials=raw,segments=raw),
                     failure=dict(stage='stop_contact'))
        view=dict(metrics=metrics,state='recorded',message='Recorded',steps=[],chain_id='chain',
                  manual_result=dict(id='stop_contact',trial_report={'rows':[[1,2]]},plot_artifact={'plot_count':6}))
        compact=copy.deepcopy(manual.report_view(view))
        self.assertLess(len(json.dumps(compact)),1000)
        self.assertEqual(compact['manual_result'],view['manual_result'])
        self.assertIs(metrics['manual_measurement']['segments'],raw)
        self.assertEqual(flow.report(view)['metrics'],compact['metrics'])
        run=object.__new__(flow.Run)
        run.uid='ab'*12;run.node=1;run.start_port=object();run.view=view;run.metrics=metrics
        run.chain_id='chain';run.thread=SimpleNamespace(is_alive=lambda:False)
        session=SimpleNamespace(calibration_run=run,devices={1:{'uid':run.uid}},selected=1,
                                serial=run.start_port,lock=threading.RLock())
        self.assertEqual(flow.status(session)['metrics'],compact['metrics'])
        with tempfile.TemporaryDirectory() as d:
            record=dict(uid=run.uid,id=1,run_id='cd'*16)
            folder=Path(d)/run.uid/'id-1'/record['run_id'];folder.mkdir(parents=True)
            recorded=dict(view,method=flow.METHOD,metrics=dict(manual_measurement={'segments':[[1,2,3]]}))
            (folder/'result.json').write_text(json.dumps(recorded))
            self.assertNotIn('segments',read_run(Path(d),record)['metrics']['manual_measurement'])

    def setUp(self):
        folder=tempfile.TemporaryDirectory();self.addCleanup(folder.cleanup)
        patcher=patch('calibration_plot_artifacts.artifact_root',return_value=Path(folder.name))
        patcher.start();self.addCleanup(patcher.stop)
    def test_restored_identical_profile_generation_is_accepted(self):
        with tempfile.TemporaryDirectory() as d:
            run=run_at(d);body=run.runtime.current['body'];native=bytes(49)
            old=slot.encode(body,native49=native,generation=94)
            run.expected_slot=hashlib.sha256(old).hexdigest()
            run.metrics['profile_saves']={'verified':dict(intended_profile_hex=body.hex(),native49_hex=native.hex(),generation=94)}
            manual.check_profile_checkpoint(run,slot.encode(body,native49=native,generation=96))
            self.assertTrue(run.metrics['manual_profile_generation_refresh']['unchanged_model_and_settings'])
            run.runtime.save.assert_not_called()
            for changed_body,changed_native in ((body,bytes([1])+native[1:]),(body[:-1]+b'\1',native)):
                with self.assertRaisesRegex(ValueError,'Committed profile changed'):
                    manual.check_profile_checkpoint(run,slot.encode(changed_body,native49=changed_native,generation=97))
            run.expected_slot='0'*64
            with self.assertRaisesRegex(ValueError,'Committed profile changed'):
                manual.check_profile_checkpoint(run,slot.encode(body,native49=native,generation=96))

    def test_fixture_metadata_and_acknowledgements(self):
        args=dict(test_stage='lever_load',fixture='lever',release_supported=True,load_mass_g=200,lever_distance_mm=111)
        f=manual.fixture(args);self.assertAlmostEqual(f['maximum_gravity_torque_nm'],.21770763)
        for update in (dict(release_supported=False),dict(load_mass_g=math.nan),dict(amplitude_deg=11),dict(lever_distance_mm=0)):
            with self.assertRaises(ValueError):manual.fixture(dict(args,**update))
        with self.assertRaises(ValueError):manual.fixture(dict(test_stage='fixed_output',fixture='clamped_output',release_supported=True))
        clamp=dict(test_stage='fixed_output',fixture='clamped_output',release_supported=True,clamped=True)
        self.assertEqual(manual.fixture(clamp)['output_guard_counts'],2)
        self.assertEqual(manual.fixture(dict(clamp,output_guard_counts=3))['output_guard_counts'],3)
        for value in (0,4,2.5,True):
            with self.assertRaises(ValueError):manual.fixture(dict(clamp,output_guard_counts=value))

    def test_fixed_pulses_bounded_low_start_signed_pairs_and_no_profile_write(self):
        with tempfile.TemporaryDirectory() as d,patch.object(manual,'ready') as ready:
            run=run_at(d);before=run.runtime.current['body'];manual.perform(run,'fixed_output')
            report=run.metrics['manual_measurement']
            self.assertEqual(len(report['trials']),36);self.assertEqual(len(report['pairs']),18)
            self.assertEqual([p['level'] for p in report['pairs']],[v for v in manual.PULSE_LEVELS for _ in range(3)])
            self.assertTrue(report['range_complete'])
            self.assertTrue(all(t['settled'] and t['observed_powered_ms']>=150 for t in report['trials']))
            self.assertTrue(all(t['complete'] and t['release_verified'] for t in report['trials']))
            self.assertTrue(all(lease==900000 for pwm,lease in run.runtime.commands))
            self.assertTrue(all(abs(pwm)<=60 for pwm,lease in run.runtime.commands))
            self.assertEqual(run.runtime.current['body'],before);run.runtime.save.assert_not_called()
            self.assertIsNone(run.runtime.source);self.assertEqual(run.runtime.duty,0)
            self.assertEqual([c.args[1] for c in ready.call_args_list],['prepare','review'])
            self.assertEqual(run.view['manual_result']['state'],'recorded')
            self.assertEqual(run.view['manual_result']['uid'],run.uid)
            self.assertEqual(run.view['manual_result']['profile_body_crc32'],123)
            self.assertEqual(run.view['manual_result']['fixture'],report['fixture'])
            self.assertTrue((Path(d)/'manual-measurement.json').exists())
            self.assertEqual(run.view['manual_result']['plot_artifact']['plot_count'],4)
            table=run.view['manual_result']['trial_report']
            self.assertEqual(table['columns'],['PWM duty (%)','Pair','Motor travel (counts)','Output equivalent (°)'])
            self.assertEqual(table['rows'][0][0][0],'±1')
            self.assertTrue(all(not detail for row in table['rows'] for value,detail in row))
            self.assertIn('345:1',table['note'])

    def test_never_settled_motor_has_bounded_time_no_accepted_endpoint_and_recorded_graphs(self):
        with tempfile.TemporaryDirectory() as d,patch.object(manual,'ready'):
            run=run_at(d);run.runtime.never_settle=True;manual.perform(run,'fixed_output')
            report=run.metrics['manual_measurement'];trial=report['trials'][0]
            self.assertFalse(report['range_complete']);self.assertFalse(trial['settled'])
            self.assertIsNone(trial['endpoint_motor_counts']);self.assertEqual(report['pairs'],[])
            self.assertIn('higher levels were not applied',report['boundary'])
            self.assertLessEqual(trial['observed_powered_ms'],1010)
            self.assertTrue(trial['release_verified']);self.assertEqual(run.runtime.duty,0)
            self.assertEqual(run.view['manual_result']['plot_artifact']['plot_count'],3)

    def test_completed_pulse_releases_without_an_extra_lease_dependent_zero_cycle(self):
        with tempfile.TemporaryDirectory() as d,patch.object(manual,'ready'):
            run=run_at(d);cycle=run.runtime.cycle
            def delayed_zero():
                if run.runtime.duty and run.runtime.source.servo.request[2]==0:
                    raise SourceLeaseExpired(.063,.060)
                return cycle()
            run.runtime.cycle=delayed_zero
            manual.perform(run,'fixed_output')
            report=run.metrics['manual_measurement']
            self.assertTrue(report['range_complete']);self.assertEqual(len(report['pairs']),18)
            self.assertTrue(all(t['release_verified'] and not t['zero'] for t in report['trials']))
            self.assertIsNone(run.runtime.source);self.assertEqual(run.runtime.duty,0)

    def test_native_release_failure_keeps_measurements_but_cannot_complete_pair(self):
        with tempfile.TemporaryDirectory() as d,patch.object(manual,'ready'):
            run=run_at(d);released=run.runtime.released;failed=False
            def fail_release():
                nonlocal failed
                if run.runtime.duty and not failed:
                    failed=True;raise RuntimeError('Torque-off readback failed')
                released()
            run.runtime.released=fail_release
            with self.assertRaisesRegex(RuntimeError,'Torque-off readback failed'):
                manual.perform(run,'fixed_output')
            report=run.metrics['manual_measurement']
            self.assertEqual(report['pairs'],[]);self.assertFalse(report['complete'])
            self.assertTrue(report['trials'][0]['settled']);self.assertFalse(report['trials'][0]['complete'])
            self.assertEqual(run.view['manual_result']['plot_artifact']['plot_count'],3)
            self.assertEqual(run.runtime.duty,0)

    def test_time_plots_preserve_wrapped_device_clock_sensor_offsets_and_arm_gaps(self):
        def row(t,m,o):return dict(cycle_tick=t,motor_tick=(t-60)%2**32,output_tick=(t-120)%2**32,
                                 motor_unwrapped=m,output_raw=o,physical_pwm=32)
        first=row(2**32-6000,100,4095);second=row(6000,110,0);third=row(606000,120,0)
        report=dict(kind='fixed_output',trials=[dict(baseline=[first],pulse=[second]),dict(baseline=[third])])
        plots=manual.plot_bundle(report)['plots'];motor=plots[0]['series'][0];output=plots[1]['series'][0]
        self.assertEqual(motor['x'][2],None);self.assertEqual(output['y'],[0,360/4096,None,360/4096])
        self.assertAlmostEqual(motor['x'][1],.002-.00001)
        self.assertAlmostEqual(output['x'][1],.002-.00002)
        self.assertAlmostEqual(motor['x'][3],.102-.00001)

    def test_clamp_motion_and_cancel_release_and_do_not_retry(self):
        for change,error in (('move_clamp',ValueError),('cancel_at',Stopped)):
            with self.subTest(change=change),tempfile.TemporaryDirectory() as d,patch.object(manual,'ready'):
                run=run_at(d);setattr(run.runtime,change,True if change=='move_clamp' else 24)
                with self.assertRaises(error):manual.perform(run,'fixed_output')
                self.assertEqual(len(run.metrics['manual_measurement']['trials']),1)
                self.assertFalse(run.metrics['manual_measurement']['complete'])
                self.assertEqual(run.runtime.duty,0);self.assertIsNone(run.runtime.source)
                run.runtime.save.assert_not_called()
                self.assertEqual(run.view['manual_result']['plot_artifact']['plot_count'],3)
                self.assertIn('trial_report',run.view['manual_result'])
                self.assertTrue(run.metrics['manual_measurement']['assessment'])

    def test_output_limit_uses_selected_counts_and_reports_actual_movement(self):
        for guard in (2,3):
            with self.subTest(guard=guard),tempfile.TemporaryDirectory() as d,patch.object(manual,'ready'):
                run=run_at(d);run.args['output_guard_counts']=guard
                run.runtime.position=0
                cycle=run.runtime.cycle;origin=0
                def shifted():
                    run.runtime.position=origin+(3*2*math.pi/4096 if run.runtime.duty else 0)
                    return cycle()
                run.runtime.cycle=shifted
                if guard==2:
                    with self.assertRaisesRegex(ValueError,'moved 3 counts.*limit 2'):manual.perform(run,'fixed_output')
                    self.assertEqual(run.metrics['manual_measurement']['output_guard_event']['movement_counts'],3)
                else:
                    manual.perform(run,'fixed_output')
                    self.assertTrue(run.metrics['manual_measurement']['range_complete'])
                self.assertEqual(run.metrics['manual_measurement']['output_guard_counts'],guard)

    def test_lever_uses_output_feedback_actual_targets_and_keeps_motor_offset_diagnostic(self):
        with tempfile.TemporaryDirectory() as d,patch.object(manual,'ready'):
            run=run_at(d,'lever_load');manual.perform(run,'lever_load');r=run.metrics['manual_measurement']
            self.assertEqual(len(r['holds']),12)
            self.assertEqual(r['hold_seconds'],6.)
            for hold in r['holds']:
                self.assertTrue(hold['settling_rows'])
                self.assertLess(hold['settling_rows'][-1]['receipt']['cycle_tick'],hold['rows'][0]['receipt']['cycle_tick'])
                self.assertGreaterEqual(manual.delta(hold['rows'][-1]['receipt']['cycle_tick'],hold['rows'][0]['receipt']['cycle_tick']),36_000_000)
                self.assertEqual(hold['raw_output_span_counts'],0)
            self.assertTrue(all(h['output_error_rad']['maximum']==0 for h in r['holds']))
            self.assertTrue(all(abs(row['motor_position_rad']-row['output_position_rad']-.04)<1e-12 for row in r['receipts']))
            self.assertTrue(all(h['motor_control_error_rad']['median']==.001 for h in r['holds']))
            self.assertEqual(run.runtime.duty,0);run.runtime.save.assert_not_called()
            self.assertTrue(all(len(row)==5 for row in run.view['manual_result']['trial_report']['rows']))

    def test_worker_preserves_profile_and_stage_metadata_without_persist_passes(self):
        with tempfile.TemporaryDirectory() as d,patch.object(manual,'perform'):
            run=run_at(Path(d)/'run');before=run.runtime.current['body']
            manual.worker(run)
            self.assertEqual(run.view['state'],'recorded');self.assertTrue(run.view['release_verified'])
            self.assertEqual(run.runtime.current['body'],before);run.runtime.save.assert_not_called()
            run.checkpoint.assert_called_once_with(b'unchanged-slot')

    def test_wrapped_motor_play_and_output_guard_math(self):
        self.assertEqual(manual.signed_delta(-2147483640,2147483640,2**32),16)
        self.assertEqual(manual.signed_delta(0,4095,4096),1)


if __name__=='__main__':unittest.main()
