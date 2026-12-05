import copy
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

import servoproject_calibration as workflow
import servoproject_runner as runner
import servoproject_profile as profile
import servoproject_slot as slot
from servoproject_bootstrap import bootstrap_profile
from research.servoproject_sts.test_capture import Servo,receipt

UID='564a574c30343107484b3735'


class RunnerTests(unittest.TestCase):
    def test_capture_publishes_original_fraction_for_drive_and_rotor_without_claiming_stage_done(self):
        for stage in ('drive','rotor'):
            with self.subTest(stage=stage),tempfile.TemporaryDirectory() as folder:
                state=dict(t=0,doneRunning=False,out=[])
                recipe=SimpleNamespace(period=.01,progress=[],failed=False,cancelled=False,provenance={},
                                       state=lambda:state,result=lambda:{'rows':state['out']})
                rt=object.__new__(runner.Runtime);rt.config={'cadence_tolerance':.1}
                rt.run=SimpleNamespace(directory=Path(folder),progress=Mock());rt.arm=Mock();rt.released=Mock()
                self.assertIsNone(runner.recording_fraction(recipe))
                updates=iter(((25.,.25),(75.,.75),(100.,1.001)))
                samples=[];servo=Servo();servo.scale=2*math.pi/4096
                def cycle():
                    state['t'],fraction=next(updates);state['doneRunning']=fraction>=1
                    recipe.progress.append((fraction,));state['out'].append([state['t'],0,0,0])
                    samples.append(replace(receipt(servo,.01),sequence=len(samples)+1))
                    return samples[-1]
                rt.cycle=cycle
                with patch.object(runner,'cadence',return_value={'measured':True}) as cadence:
                    result=rt.capture(recipe,stage)
                self.assertEqual([c.kwargs['fraction'] for c in rt.run.progress.call_args_list],[.25,.75,.99])
                self.assertEqual([c.args for c in rt.run.progress.call_args_list],[(stage,25.),(stage,75.),(stage,100.)])
                cadence.assert_called_once_with(samples,.01,.1);rt.released.assert_called_once()
                self.assertEqual(recipe.progress,[(.25,),(.75,),(1.001,)])
                self.assertEqual(result['rows'],state['out'])

    def test_effective_environment_preserves_original_config_and_rejects_unrelated_changes(self):
        config=dict(sha256='ab'*32,_source_bytes=b'unchanged',arm=dict(pwm_max=300,current_max_native=310))
        metrics=dict(effective_environment=dict(base_configuration_sha256='ab'*32,base_pwm_max=300,effective_pwm_max=500))
        effective=runner.effective_config(config,metrics)
        self.assertEqual(config['arm']['pwm_max'],300);self.assertEqual(effective['arm']['pwm_max'],500)
        self.assertEqual(effective['_source_bytes'],b'unchanged');self.assertEqual(effective['arm']['current_max_native'],310)
        for changed in (dict(config,sha256='cd'*32),dict(config,arm=dict(pwm_max=301))):
            with self.assertRaisesRegex(ValueError,'does not match'):runner.effective_config(changed,metrics)

    def test_snapshot_reconciles_saved_cap_for_motion_but_standalone_verify_only_observes(self):
        for observed in (False,True):
            rt=object.__new__(runner.Runtime)
            rt.run=SimpleNamespace(uid=UID,node=1,start_port=object(),observation_only=observed)
            rt.endpoint=Mock();rt.identity_checked=True;rt.setup=None
            rt.config=dict(arm=dict(pwm_max=300));rt.application=SimpleNamespace(model_bytes=4844)
            native=bytearray(49);native[16:18]=(500).to_bytes(2,'little')
            status=SimpleNamespace(valid=True,model_bytes=4844)
            with patch.object(runner.archive,'snapshot',return_value=(status,b'slot',bytes(native))),\
                 patch.object(runner.slot,'decode',return_value={'body':b'model'}),\
                 patch.object(runner.image,'validate_model'),\
                 patch.object(runner.device,'read_registers',return_value=b'\0'):
                if observed:
                    self.assertEqual(rt.snapshot()[1],bytes(native))
                    with self.assertRaisesRegex(ValueError,'no motion permission'):rt.arm(Mock())
                else:
                    with self.assertRaisesRegex(ValueError,'effective ARM'):rt.snapshot()
            self.assertEqual(rt.config['arm']['pwm_max'],300)
    def test_snapshot_reports_exact_firmware_alarm_flags_without_extra_reads(self):
        for alarm,description in ((0,None),(2,'encoder/I2C acquisition'),
                                  (0x27,'voltage, encoder/I2C acquisition, temperature, current'),
                                  (8,'unrecognized bits 0x08')):
            with self.subTest(alarm=alarm):
                rt=object.__new__(runner.Runtime)
                rt.run=SimpleNamespace(uid=UID,node=1,start_port=object())
                rt.endpoint=Mock();rt.identity_checked=True;rt.setup=None
                rt.config=dict(arm=dict(pwm_max=300));rt.application=SimpleNamespace(model_bytes=4844)
                native=bytearray(49);native[16:18]=(300).to_bytes(2,'little')
                status=SimpleNamespace(valid=True,model_bytes=4844)
                with patch.object(runner.archive,'snapshot',return_value=(status,b'slot',bytes(native))),\
                     patch.object(runner.slot,'decode',return_value={'body':b'model'}),\
                     patch.object(runner.image,'validate_model'),\
                     patch.object(runner.device,'read_registers',return_value=bytes([alarm])) as read:
                    if alarm:
                        with self.assertRaises(ValueError) as caught:rt.snapshot()
                        self.assertEqual(str(caught.exception),f'Servo reports native alarm 0x{alarm:02X} ({description}); '
                                         'source calibration cannot start while the alarm is active.')
                    else:self.assertEqual(rt.snapshot(),(b'slot',bytes(native)))
                    read.assert_called_once_with(rt.run.start_port,1,65,1,allow_alarm_status=True)

    def test_pacing_sleeps_without_event_wait_and_checks_stop_before_next_command(self):
        for cancel in (False,True):
            port=object();stop=threading.Event();closed=threading.Event();clock=[0.0]
            rt=object.__new__(runner.Runtime);rt.period=.02;rt.next_cycle=.005
            rt.run=SimpleNamespace(stop=stop,deadline=1,start_port=port,node=1,
                session=SimpleNamespace(closed=closed,serial=port,selected=1))
            rt.source=Mock()
            def sleep(seconds):
                clock[0]+=seconds
                if cancel:stop.set()
            with patch.object(stop,'wait',side_effect=AssertionError('Event.wait is not a high-resolution pacer')),\
                 patch.object(runner.time,'monotonic',side_effect=lambda:clock[0]),\
                 patch.object(runner.time,'sleep',side_effect=sleep) as sleeping:
                if cancel:
                    with self.assertRaises(runner.Stopped):rt.cycle()
                    rt.source.cycle.assert_not_called()
                else:
                    rt.wait_cycle();self.assertAlmostEqual(rt.next_cycle,.025)
            sleeping.assert_called_once_with(.005)

    def test_isolated_device_time_outlier_is_diagnostic_without_rewriting_timestamps(self):
        servo=Servo();servo.scale=2*math.pi/4096;base=receipt(servo,.02)
        gaps=[120000]*50;gaps[10:13]=[241200,59400,59400]
        ticks=[1000000]
        for gap in gaps:ticks.append(ticks[-1]+gap)
        rows=[replace(base,sequence=i,motor_count=i,output_count=i,cycle_tick=t,
                      motor_tick=t-30,output_tick=t-20) for i,t in enumerate(ticks)]
        before=copy.deepcopy(rows)
        measured=runner.cadence(rows,.02,.01)
        self.assertAlmostEqual(measured['mean_device_period_s'],.02)
        self.assertAlmostEqual(measured['maximum_s'],.0402)
        self.assertEqual(rows,before)
        with self.assertRaisesRegex(ValueError,'cadence'):runner.cadence(rows,.01,.01)
        rows[11]=replace(rows[11],cycle_tick=rows[10].cycle_tick)
        with self.assertRaisesRegex(ValueError,'cadence'):runner.cadence(rows,.02,.01)

    def test_cogging_uses_one_explicit_cadence_without_rewriting_source_callbacks(self):
        recipe=runner.CaptureRecipe('cogging',acquisition_period_s=.012)
        self.assertEqual(recipe.period,.012)
        self.assertEqual(recipe.provenance['source_default_period_s'],.006)
        self.assertEqual(recipe.provenance['selected_acquisition_period_s'],.012)
        for value in (0,-1,float('nan'),True):
            with self.assertRaises(ValueError):runner.CaptureRecipe('cogging',acquisition_period_s=value)

    def test_cadence_uses_device_ticks_and_rejects_constant_bias_stale_and_gaps(self):
        servo=Servo();servo.scale=2*math.pi/4096
        base=receipt(servo,.006)
        rows=[replace(base,sequence=i,motor_count=i,output_count=i,cycle_tick=(0xffff0000+i*36000)&0xffffffff,
                      motor_tick=(0xffff0000+i*36000-30)&0xffffffff,output_tick=(0xffff0000+i*36000-20)&0xffffffff) for i in range(25)]
        good=runner.cadence(rows,.006,.01)
        self.assertAlmostEqual(good['mean_device_period_s'],.006)
        with self.assertRaisesRegex(ValueError,'cadence'):runner.cadence(rows,.004,.01)
        broken=rows.copy();broken[8]=replace(broken[8],motor_count=broken[7].motor_count)
        with self.assertRaisesRegex(ValueError,'Repeated'):runner.cadence(broken,.006,.01)
        broken=rows.copy();broken[8]=replace(broken[8],cycle_tick=broken[7].cycle_tick-1)
        with self.assertRaisesRegex(ValueError,'backwards'):runner.cadence(broken,.006,.01)

    def test_failed_ae_is_not_replayed_and_partial_rows_survive(self):
        with tempfile.TemporaryDirectory() as folder:
            recipe=SimpleNamespace(period=.006,failed=True,cancelled=False,provenance={},
                state=lambda:dict(doneRunning=False,out=[[1,2,3,4]]))
            rt=object.__new__(runner.Runtime);rt.run=SimpleNamespace(directory=Path(folder),progress=Mock())
            rt.config={'cadence_tolerance':.01};rt.arm=Mock();rt.cycle=Mock(side_effect=TimeoutError('ambiguous AE'))
            rt.released=Mock()
            with self.assertRaisesRegex(TimeoutError,'ambiguous'):rt.capture(recipe,'drive')
            rt.cycle.assert_called_once();rt.released.assert_called_once()
            saved=json.loads((Path(folder)/'drive-capture.json').read_bytes())
            self.assertFalse(saved['complete']);self.assertEqual(saved['rows'],[[1,2,3,4]])

    def test_failed_observation_keeps_received_tail_without_replay(self):
        servo=Servo();servo.scale=2*math.pi/4096
        base=receipt(servo,.006)
        rows=[replace(base,cycle_tick=10000),replace(base,cycle_tick=46000)]
        rt=object.__new__(runner.Runtime);rt.cycle=Mock(side_effect=[*rows,TimeoutError('AF lost')])
        recorded=[]
        with self.assertRaisesRegex(TimeoutError,'AF lost'):rt.observe(1,record=recorded)
        self.assertEqual(recorded,rows);self.assertEqual(rt.cycle.call_count,3)

    def test_sensor_failure_writes_partial_capture_after_release(self):
        servo=Servo();servo.scale=2*math.pi/4096;sample=receipt(servo,.006)
        with tempfile.TemporaryDirectory() as folder:
            rt=object.__new__(runner.Runtime);rt.run=SimpleNamespace(directory=Path(folder));rt.period=.006
            rt.current={'body':bootstrap_profile(maximum_velocity=1000,chain_id='11'*16)[0]}
            rt.arm=Mock();rt.released=Mock()
            def fail(duration,*,record):record.append(sample);raise TimeoutError('interrupted')
            rt.observe=fail
            with self.assertRaises(TimeoutError):rt.sensors()
            rt.released.assert_called_once()
            saved=json.loads((Path(folder)/'encoders-capture.json').read_bytes())
            self.assertEqual(len(saved),1);self.assertEqual(saved[0]['cycle_tick'],sample.cycle_tick)

    def test_release_uses_native_zero_without_legacy_a5(self):
        rt=object.__new__(runner.Runtime);rt.run=SimpleNamespace(start_port=object(),node=1)
        rt.endpoint=Mock(spec=['assert_released']);rt.source=object()
        with patch.object(runner.device,'send_write_ack') as write:rt.released()
        write.assert_called_once_with(rt.run.start_port,1,40,b'\0',allow_alarm_status=True)
        rt.endpoint.assert_released.assert_called_once();self.assertIsNone(rt.source)

    def test_full_collection_is_before_arm_and_gc_state_is_restored_on_release(self):
        for enabled in (False,True):
            events=[];rt=object.__new__(runner.Runtime)
            rt.run=SimpleNamespace(uid=UID,node=1,start_port=object(),metrics={})
            rt.config=dict(acquisition_period_s=.01,arm={'max_lease_ticks':1500000})
            rt.current=dict(body=b'profile',native49=bytes(49),generation=1)
            rt.check=Mock();rt.snapshot=Mock();rt.wait_cycle=Mock()
            rt.endpoint=Mock(spec=['assert_released']);rt.endpoint.assert_released.side_effect=lambda:events.append('released')
            caps=SimpleNamespace(loop_ticks=3600,clock_hz=6000000)
            with patch.object(runner,'gc') as gc,patch.object(runner.device,'send_write_ack'),\
                 patch.object(runner,'arm_sts',side_effect=lambda *a,**k:events.append('arm') or caps),\
                 patch.object(runner,'select_sts',return_value=SimpleNamespace(bound=True,initialize_cycle=Mock())),\
                 patch.object(runner.slot,'encode',return_value=b'profile'):
                gc.isenabled.return_value=enabled
                gc.collect.side_effect=lambda:events.append('collect')
                rt.arm(Mock());self.assertEqual(events,['released','collect','arm'])
                gc.disable.assert_called_once();gc.enable.assert_not_called()
                rt.released();self.assertEqual(gc.enable.call_count,int(enabled))
                rt.released();self.assertEqual(gc.enable.call_count,int(enabled))
                self.assertEqual(len(rt.run.metrics['host_gc']),1)

    def test_read_only_arm_reuses_profile_but_keeps_device_binding_and_requires_initial_read(self):
        rt=object.__new__(runner.Runtime)
        rt.run=SimpleNamespace(uid=UID,node=1,start_port=object(),metrics={})
        rt.config=dict(acquisition_period_s=.01,arm={'max_lease_ticks':1500000})
        rt.current=dict(body=b'profile',native49=bytes(49),generation=9)
        rt.check=Mock();rt.snapshot=Mock();rt.wait_cycle=Mock();rt.released=Mock();rt.identity_checked=False
        with self.assertRaisesRegex(ValueError,'Read the device profile'):rt.arm(Mock(),reuse_profile=True)
        rt.identity_checked=True
        caps=SimpleNamespace(loop_ticks=3600,clock_hz=6000000)
        with patch.object(runner,'gc'),patch.object(runner,'arm_sts',return_value=caps) as arm,\
             patch.object(runner,'select_sts',return_value=SimpleNamespace(bound=True,initialize_cycle=Mock())) as select,\
             patch.object(runner.slot,'encode',return_value=b'committed'):
            rt.arm(Mock(),reuse_profile=True)
        rt.snapshot.assert_not_called()
        self.assertEqual(arm.call_args.kwargs['generation'],9)
        self.assertEqual(arm.call_args.kwargs['expected_uid'],UID)
        self.assertEqual(select.call_args.kwargs['committed_slot'],b'committed')
        self.assertEqual(select.call_args.kwargs['expected_uid'],UID)

    def test_failed_release_still_restores_host_gc(self):
        rt=object.__new__(runner.Runtime);rt.restore_gc=True
        rt.run=SimpleNamespace(start_port=object(),node=1)
        with patch.object(runner.gc,'enable') as enable,\
             patch.object(runner.device,'send_write_ack',side_effect=TimeoutError('release')):
            with self.assertRaises(TimeoutError):rt.released()
        enable.assert_called_once();self.assertFalse(rt.restore_gc)

    def test_stop_consumes_alarm_ack_before_released_readback(self):
        from host.test_write_ack import Port,reply
        class AlarmPort(Port):
            def __init__(self):super().__init__(4);self.pending=False
            def reset_input_buffer(self):
                assert not self.pending,'READ discarded the outstanding STOP alarm ACK'
                super().reset_input_buffer()
            def write(self,packet):
                if packet[4]==3:
                    self.pending=True;return super().write(packet)
                assert packet[4:7]==bytes((2,40,1)) and not self.pending
                self.sent.append(packet);self.rx.extend(packet+reply(1,b'\0',4));return len(packet)
            def read(self,n):
                out=super().read(n)
                if not self.rx:self.pending=False
                return out
        port=AlarmPort();rt=object.__new__(runner.Runtime)
        rt.run=SimpleNamespace(start_port=port,node=1);rt.source=object()
        rt.endpoint=SimpleNamespace(assert_released=lambda:self.assertEqual(
            runner.device.read_registers(port,1,40,1,allow_alarm_status=True),b'\0'))
        rt.released()
        self.assertIsNone(rt.source);self.assertEqual([p[4] for p in port.sent],[3,2])

    def test_source_gain_configuration_matches_exact_committed_bytes(self):
        from research.servoproject_sts.session import SourceSession
        from research.servoproject_sts.adapter import Capabilities
        body,_=bootstrap_profile(maximum_velocity=1000,chain_id='11'*16)
        g=profile.decode(body)['initial_gains']
        selected=SourceSession(object(),1,Capabilities(UID,1,6000000,3600,600000),
                               committed_model=body,lease_ticks=600000,recipe=runner.Observe(g))
        selected._require_profile_gains()
        self.assertEqual(selected.servo.getScaling(),2*3.141592653589793/4096)

    def test_range_reports_completed_probes_and_archives_wrong_polarity_deltas(self):
        for inverted in (True,False):
            with tempfile.TemporaryDirectory() as folder:
                servo=Servo(inverted=inverted);servo.scale=1;base=receipt(servo,.006)
                rt=object.__new__(runner.Runtime)
                rt.run=SimpleNamespace(directory=Path(folder),progress=Mock())
                rt.current={'body':bootstrap_profile(maximum_velocity=1000,chain_id='11'*16)[0]}
                rt.config={'pwm_levels':[20,40],'probe_time_s':.5,'acquisition_period_s':.01,
                           'drive_acquisition_period_s':.01,'arm':{'pwm_max':120}}
                rt.period=.01
                rt.source=SimpleNamespace(servo=servo);rt.arm=Mock();rt.released=Mock()
                def rest(command,record,checks,*,noise):
                    servo.position=0
                    row=replace(base,motor_unwrapped=1000,output_raw=1000)
                    record.append(row);return [row]
                def observe(duration,command,*,record):
                    command(servo);sign=1 if servo.commands[-1][1][0]>0 else -1
                    servo.position=sign*.1
                    row=replace(base,motor_unwrapped=1000+sign*20,output_raw=1000+sign*10)
                    record.append(row);return [row]
                rt.settled_window=rest;rt.observe=observe
                def probe(runtime,sign,level,duration,rest,trial,p):
                    rows=observe(duration,lambda s:s.setOpenLoopControlSignal(sign*level,True),record=trial['receipts'])
                    trial['source_position_end_rad']=servo.getPosition(False)
                    return rows
                self.enterContext(patch('servoproject_range.probe',side_effect=probe))
                if inverted:
                    with self.assertRaisesRegex(ValueError,'opposite polarity'):
                        rt.range({'motor_unwrapped':1,'output_raw':1})
                else:
                    result=rt.range({'motor_unwrapped':1,'output_raw':1})
                    self.assertEqual(result['working_levels'],[20,40])
                    calls=rt.run.progress.call_args_list
                    self.assertEqual([c.kwargs['fraction'] for c in calls],[(i+1)/12 for i in range(12)])
                    self.assertIn('PWM 20/1023, direction +1, repetition 1/3',calls[0].kwargs['message'])
                    self.assertIn('100%',calls[-1].kwargs['message'])
                    self.assertIn('PWM 40/1023, direction -1, repetition 3/3',calls[-1].kwargs['message'])
                rt.released.assert_called_once()
                saved=json.loads((Path(folder)/'range-trials.json').read_bytes())
                first=saved[0]
                self.assertEqual((first['motor_delta'],first['output_delta'],first['moved']),(20,10,True))
                self.assertAlmostEqual(first['source_delta_rad'],-.1 if inverted else .1)
                self.assertEqual(first['complete'],not inverted)
                self.assertEqual(len(first['receipts']),1)

    def test_identification_preparation_uses_original_handshake_without_motion_writes(self):
        from research.servoproject_sts import adapter,session
        from research.servoproject_sts.test_session import Firmware
        firmware=Firmware()
        recipe=runner.IdentificationRecipe(minimum_pwm=45,maximum_pwm=120,seed=1,acquisition_period_s=.006)
        body,_=bootstrap_profile(maximum_velocity=1000,chain_id='11'*16)
        preparation=runner._IdentificationPreparation(recipe)
        with patch.object(adapter.device,'read_registers',side_effect=firmware.read),patch.object(adapter.device,'send_write_reply',side_effect=firmware.exchange):
            source=session.SourceSession(object(),1,adapter.Capabilities(UID,19,6000000,6000,600000),
                committed_model=body,lease_ticks=600000,recipe=preparation)
            for _ in range(100):
                source.initialize_cycle()
                if source.bound:break
            self.assertTrue(source.bound);self.assertFalse(recipe.bound)
            for _ in range(10):source.cycle()
        self.assertTrue(all(request[7]&5==0 for request in firmware.requests))
        self.assertEqual(recipe.state(),{});self.assertEqual(recipe.receipts,[])
        self.assertEqual(recipe.provenance['transport']['uid'],UID)

    def test_identification_starts_at_settled_source_position_and_keeps_preparation_evidence(self):
        with tempfile.TemporaryDirectory() as folder:
            servo=Servo();servo.position=.73123;servo.scale=2*math.pi/4096
            recipe=runner.IdentificationRecipe(minimum_pwm=45,maximum_pwm=120,seed=1,acquisition_period_s=.006)
            rt=object.__new__(runner.Runtime);rt.run=SimpleNamespace(directory=Path(folder),progress=Mock(),
                metrics={'source_sensors':{'noise_span':{'motor_unwrapped':1,'output_raw':1}}})
            rt.config={'cadence_tolerance':.01};rt.endpoint=Mock(spec=['assert_released']);rt.released=Mock()
            def arm(preparation,period):
                preparation.configure(servo);servo.initialized=True;preparation.bind(servo)
                rt.source=SimpleNamespace(servo=servo,recipe=preparation)
            rt.arm=arm
            sample=receipt(servo,.006)
            def settle(command,rest,checks,*,noise):
                self.assertIsNone(command);self.assertFalse(recipe.bound);self.assertEqual(servo.commands,[])
                rest.append(sample);checks.append({'settled':True});return [sample]
            rt.settled_window=settle
            def interrupted():
                self.assertIs(rt.source.recipe,recipe);self.assertTrue(recipe.bound)
                rt.endpoint.assert_released.assert_called_once()
                self.assertEqual(recipe.provenance['start_position'],.73123)
                raise TimeoutError('capture interrupted')
            rt.cycle=interrupted
            with self.assertRaises(TimeoutError):rt.capture(recipe,'drive')
            rt.released.assert_called_once()
            saved=json.loads((Path(folder)/'drive-capture.json').read_bytes())
            self.assertFalse(saved['complete']);self.assertEqual(saved['preparation']['receipts'][0]['cycle_tick'],sample.cycle_tick)
            self.assertEqual(saved['provenance']['start_position_receipt']['cycle_tick'],sample.cycle_tick)


class CleanupTests(unittest.TestCase):
    def test_receipt_mismatch_evidence_survives_release_and_later_cleanup(self):
        from research.servoproject_sts.adapter import ReceiptMismatch,RESPONSE
        import struct
        raw=b'SR\1\0'+struct.pack('<II',6,19)+bytes(RESPONSE.size-12)
        failure=ReceiptMismatch(raw,7,19,6000000)
        with tempfile.TemporaryDirectory() as folder:
            rt=self.runtime(folder)
            rt.released.side_effect=OSError('release reply lost')
            rt._cleanup('range',failure)
            rt._cleanup('range',TimeoutError('later cleanup'))
            self.assertEqual(rt.run.metrics['failure']['diagnostic']['raw_hex'],raw.hex())
            self.assertEqual(rt.run.metrics['failure']['diagnostic']['expected_sequence'],7)

    def runtime(self,folder):
        rt=object.__new__(runner.Runtime)
        rt.run=SimpleNamespace(directory=Path(folder),metrics={},id='test-run',progress=Mock())
        rt.current={'body':bootstrap_profile(maximum_velocity=1000,chain_id='11'*16)[0]}
        rt.config={'cadence_tolerance':.01,'acquisition_period_s':.01,'drive_acquisition_period_s':.01};rt.arm=Mock();rt.released=Mock()
        return rt

    def test_all_acquisition_paths_keep_original_fault_and_archive_despite_failed_release(self):
        from research.servoproject_sts.adapter import SourceCycleRejected
        recipe=SimpleNamespace(period=.006,failed=True,cancelled=False,provenance={},
            state=lambda:dict(doneRunning=False,out=[[1,2,3,4]]))
        cases=[('drive',lambda rt:rt.capture(recipe,'drive'),['drive-capture.json']),
               ('encoders',lambda rt:rt.sensors(),['encoders-capture.json']),
               ('range',lambda rt:rt.range({}),['range-trials.json']),
               ('returns',lambda rt:rt.returns(),['returns-capture.json','returns-settling.json'])]
        for stage,acquire,artifacts in cases:
            with self.subTest(stage=stage),tempfile.TemporaryDirectory() as folder:
                rt=self.runtime(folder);failure=SourceCycleRejected(6,32,{'first_faults':32,'decode_error':'fixture'})
                rt.arm.side_effect=failure;rt.released.side_effect=ValueError('STOP readback alarm 0x04')
                with self.assertRaises(SourceCycleRejected) as caught:acquire(rt)
                self.assertIs(caught.exception,failure)
                self.assertEqual(rt.run.metrics['cleanup_errors'],[dict(run_id='test-run',stage=stage,
                    operation='release',error_type='ValueError',message='STOP readback alarm 0x04')])
                for name in artifacts:self.assertTrue((Path(folder)/name).is_file())
                rt.released.assert_called_once()

    def test_archive_errors_cannot_replace_original_or_prevent_other_artifact_attempts(self):
        with tempfile.TemporaryDirectory() as folder:
            rt=self.runtime(folder);failure=TimeoutError('original acquisition lost')
            rt.arm.side_effect=failure
            with patch.object(runner.archive,'durable_json',side_effect=OSError('disk full')) as write:
                with self.assertRaises(TimeoutError) as caught:rt.returns()
            self.assertIs(caught.exception,failure);self.assertEqual(write.call_count,2)
            self.assertEqual([e['operation'] for e in rt.run.metrics['cleanup_errors']],
                             ['returns-capture.json','returns-settling.json'])

    def test_successful_capture_still_fails_if_release_cannot_be_verified(self):
        with tempfile.TemporaryDirectory() as folder:
            rt=self.runtime(folder);failure=ValueError('torque still enabled')
            rt.released.side_effect=failure
            recipe=SimpleNamespace(period=.006,failed=False,cancelled=False,provenance={},
                state=lambda:dict(doneRunning=True,out=[]),result=lambda:{})
            with patch.object(runner,'cadence',return_value={}):
                with self.assertRaises(ValueError) as caught:rt.capture(recipe,'drive')
            self.assertIs(caught.exception,failure)
            self.assertEqual(rt.run.metrics['cleanup_errors'][0]['operation'],'release')
            self.assertTrue((Path(folder)/'drive-capture.json').is_file())


class SettlingTests(unittest.TestCase):
    def setUp(self):
        servo=Servo();servo.scale=1
        base=receipt(servo,.006)
        self.window=lambda motor,output=(4095,0,4095,0,4095),pwm=0:[
            replace(base,motor_unwrapped=m,output_raw=o,physical_pwm=pwm,cycle_tick=i*750000)
            for i,(m,o) in enumerate(zip(motor,output))]
        self.rt=object.__new__(runner.Runtime)
        self.rt.config={'settle_time_s':.5,'return_error_rad':.001}
        self.record=[];self.checks=[];self.command=Mock()

    def observations(self,windows,positions=None):
        windows=iter(windows);positions=iter(positions) if positions is not None else None
        def observe(duration,command,*,record,motor_positions):
            rows=next(windows);record.extend(rows)
            if motor_positions is not None:motor_positions.extend(next(positions))
            return rows
        self.rt.observe=Mock(side_effect=observe)

    def test_transient_rest_is_recaptured_and_one_lsb_wrap_noise_is_allowed(self):
        first=self.window([0,1,4,2,0]);second=self.window([10,11,10,11,10])
        self.observations([first,second])
        result=self.rt.settled_window(self.command,self.record,self.checks,noise={'motor_unwrapped':0,'output_raw':0})
        self.assertEqual(result,second);self.assertEqual(self.record,first+second)
        self.assertEqual([c['settled'] for c in self.checks],[False,True])
        self.assertEqual(self.checks[-1]['raw_span'],{'motor_unwrapped':1,'output_raw':1})
        self.assertEqual(self.checks[0]['raw_limit'],self.checks[1]['raw_limit'])

    def test_endpoints_that_match_do_not_hide_movement_inside_every_window(self):
        moving=self.window([0,4,8,4,0]);self.observations([moving]*3)
        with self.assertRaisesRegex(ValueError,'three complete'):
            self.rt.settled_window(self.command,self.record,self.checks,noise={'motor_unwrapped':0,'output_raw':0})
        self.assertEqual(self.rt.observe.call_count,3);self.assertEqual(len(self.record),15)
        self.assertTrue(all(not c['settled'] for c in self.checks))

    def test_nonzero_pwm_and_communication_failure_are_never_retried(self):
        moving=self.window([0]*5,pwm=1);self.observations([moving]*3)
        with self.assertRaisesRegex(ValueError,'PWM did not return'):
            self.rt.settled_window(self.command,self.record,self.checks,noise={'motor_unwrapped':0,'output_raw':0})
        self.assertEqual(self.rt.observe.call_count,1)
        self.rt.observe=Mock(side_effect=TimeoutError('ambiguous AF'))
        with self.assertRaises(TimeoutError):
            self.rt.settled_window(self.command,self.record,self.checks,noise={'motor_unwrapped':0,'output_raw':0})
        self.assertEqual(self.rt.observe.call_count,1)

    def test_returns_wait_for_whole_window_inside_bound_without_exact_physical_equality(self):
        quiet=self.window([0]*5)
        target=.12345
        offsets=[[.0005,.0005,.002,.0005,.0005],[.0005,.0004,.0006,.0004,.0005]]
        self.observations([quiet]*2,[[target+x for x in group] for group in offsets])
        self.rt.settled_window(self.command,self.record,self.checks,target=target)
        self.assertEqual([c['settled'] for c in self.checks],[False,True])
        self.assertAlmostEqual(self.checks[-1]['median_error_rad'],.0005)
        self.assertEqual([c['error_limit_rad'] for c in self.checks],[.001,.001])

    def test_return_bound_is_not_widened_after_three_bad_windows(self):
        quiet=self.window([0]*5);self.observations([quiet]*3,[[.002]*5]*3)
        with self.assertRaisesRegex(ValueError,'configured return bound.*three complete'):
            self.rt.settled_window(self.command,self.record,self.checks,target=0)
        self.assertEqual(self.rt.observe.call_count,3)


class WorkflowTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        self.addCleanup(patch.stopall)
        patch.object(workflow,'root_directory',return_value=self.root).start()
        self.session=SimpleNamespace(serial=object(),selected=1,devices={1:dict(uid=UID,source_firmware={"version":"0.5.3"})},
            scanning=[],closed=threading.Event(),maintenance={'state':'idle'},lock=threading.RLock())
        self.config=dict(sha256='cc'*32,acquisition_period_s=.006,drive_acquisition_period_s=.006,arm={'pwm_max':120})
        body,_=bootstrap_profile(maximum_velocity=1000,chain_id='11'*16)
        native=bytearray(49);native[0]=3;native[3:6]=bytes((9,3,1));native[11:13]=(4095).to_bytes(2,'little');native[16:18]=(120).to_bytes(2,'little')
        self.raw=slot.encode(body,native49=bytes(native),generation=3)
        self.args=dict(id=1,uid=UID,guided=True,ready=True,request_id='one')
        patch.object(runner,'load_config',return_value=(self.config,None,None)).start()
        self.runtime=Mock();self.runtime.current=slot.decode(self.raw);self.runtime.install_pending=False;self.runtime.native=bytes(native)
        self.runtime.snapshot.side_effect=lambda **kw:(self.raw,bytes(native))
        def save(body,purpose,*,native49=None):
            if native49 is not None:native[:]=native49
            if self.runtime.current and self.runtime.current['body']==body and self.runtime.current['native49']==bytes(native):return None
            self.raw=slot.encode(body,native49=bytes(native),generation=self.runtime.current['generation']+1 if self.runtime.current else 1)
            self.runtime.current=slot.decode(self.raw);self.runtime.native=bytes(native)
            return {'stored_profile_hex':body.hex(),'intended_profile_hex':body.hex()}
        self.runtime.save.side_effect=save
        def check():
            run=getattr(self.session,'calibration_run',None)
            if run and run.stop.is_set():raise runner.Stopped('Stopped by operator.')
        self.runtime.check.side_effect=check
        patch.object(runner,'Runtime',return_value=self.runtime).start()
        self.performed=[]
        def perform(run,key):
            self.performed.append(key);run.metrics[key]={'observed':True}
            if key=='output_map' and not run.args.get('test_stage'):
                from servoproject_output import Skipped
                raise Skipped('No full-turn fixture selected.')
            if key=='preflight':
                p=profile.decode(self.runtime.current['body']);p['provenance'].update(chain_id=run.chain_id,stage_mask=0)
                self.raw=slot.encode(profile.encode(p),native49=bytes(native),generation=3)
                self.runtime.current=slot.decode(self.raw)
            if key=='drive':run.metrics['source_model']={'body_hex':self.runtime.current['body'].hex()}
        self.perform=perform
        self.real_perform=workflow.Run.perform
        self.perform_patch=patch.object(workflow.Run,'perform',perform);self.perform_patch.start()

    def run_job(self,**extra):
        args=dict(self.args,**extra)
        result=workflow.execute(self.session,'calibrate',args)
        self.session.calibration_run.thread.join(3)
        self.assertFalse(self.session.calibration_run.thread.is_alive())
        return workflow.status(self.session)

    def test_full_sequence_is_real_order_and_never_marks_manual_stages_green(self):
        result=self.run_job()
        self.assertEqual(self.performed,list(workflow.TESTS))
        self.assertEqual(result['state'],'completed')
        self.assertFalse(result['accepted_for_hardware'])
        self.assertEqual(result['metrics']['completed_stage_mask'],255)
        self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],255)
        for step in result['steps']:
            self.assertEqual(step['state'],'completed' if step['id'] in workflow.PLAN else 'skipped' if step['id']=='output_map' else 'pending' if step['id'] in workflow.MANUAL_TESTS else 'unavailable')
        saved=json.loads((Path(result['directory'])/'result.json').read_bytes())
        self.assertEqual(saved['committed_slot_sha256'],hashlib.sha256(self.raw).hexdigest())
        self.runtime.released.assert_called_once()
        # Duplicate HTTP request returns the same completed run, without any repeat.
        again=workflow.execute(self.session,'calibrate',self.args)
        self.assertEqual(again['run_id'],result['run_id']);self.assertEqual(len(self.performed),len(workflow.TESTS))

    def test_every_stage_is_saved_and_read_before_green_or_the_next_stage_without_duplicate_snapshot(self):
        events=[];save=self.runtime.save.side_effect;snapshot=self.runtime.snapshot.side_effect
        def checked_save(body,purpose):
            key=self.session.calibration_run.view['current_stage']
            self.assertEqual(self.session.calibration_run.steps[key]['state'],'running')
            events.append(('write',key));return save(body,purpose)
        def checked_snapshot(**kw):
            if events:
                key=self.session.calibration_run.view['current_stage']
                self.assertEqual(self.session.calibration_run.steps[key]['state'],'running')
                events.append(('read',key))
            return snapshot(**kw)
        def perform(run,key):
            if key=='output_map':return self.perform(run,key)
            index=workflow.PLAN.index(key)
            if index:
                previous=workflow.PLAN[index-1]
                self.assertEqual(events[-1],('read',previous))
                self.assertEqual(run.steps[previous]['state'],'completed')
                self.assertTrue(self.session.devices[1]['source_profile']['completed_stage_mask']&workflow.STAGE_BITS[previous])
            self.perform(run,key)
        self.runtime.save.side_effect=checked_save;self.runtime.snapshot.side_effect=checked_snapshot
        with patch.object(workflow.Run,'perform',perform):result=self.run_job()
        self.assertEqual(result['state'],'completed')
        self.assertEqual(events,[(action,key) for key in workflow.PLAN for action in ('write','read')])
        self.assertEqual(self.runtime.snapshot.call_count,9)

    def test_single_output_adds_bit256_without_reassigning_free_stages(self):
        before=self.run_job()
        self.session.devices[1]['source_paired_snapshot']=True
        self.performed=[]
        mapped=self.run_job(request_id='output-map',chain_id=before['chain_id'],test_stage='output_map',
                            fixture='drum',load_mass_g=200,pulley_radius_mm=20,release_supported=True)
        self.assertEqual(mapped['state'],'completed');self.assertEqual(self.performed,['output_map'])
        self.assertEqual(mapped['metrics']['completed_stage_mask'],319)
        steps={row['id']:row['state'] for row in mapped['steps']}
        self.assertEqual(steps['output_map'],'completed')
        self.assertEqual((steps['returns'],steps['verify']),('pending','pending'))
        final=self.run_job(request_id='output-returns',chain_id=before['chain_id'],start_stage='returns')
        self.assertEqual(final['state'],'completed')
        self.assertEqual(final['metrics']['completed_stage_mask'],511)

    def test_repeated_stage_starts_with_new_evidence_and_keeps_other_stage_results(self):
        def recorded(run,key):
            self.perform(run,key)
            run.steps[key].update(trial_report={'rows':[[['Old measurement','']]]},
                plot_artifact={'run_id':run.id},parameter_table={'old':True})
            run.metrics.update(failure={'run_id':run.id,'message':'Old fault'},restoration_required='Old restore',cleanup_errors=[])
        with patch.object(workflow.Run,'perform',recorded):before=self.run_job()
        old_rotor=next(row for row in before['steps'] if row['id']=='rotor')
        def fresh(run,key):
            self.assertEqual(key,'returns')
            self.assertEqual(run.steps['rotor'],old_rotor)
            self.assertEqual(run.steps[key]['source_run'],run.id)
            for field in ('failure','restoration_required','cleanup_errors'):
                self.assertNotIn(field,run.metrics)
            for field in ('trial_report','plot_artifact','parameter_table'):
                self.assertNotIn(field,run.steps[key])
            self.assertIsNone(run.view['progress'])
            run.progress(key,None,message='New return measured',trial_report={'rows':[[['New measurement','']]],'completed_moves':1})
            self.assertEqual(run.steps[key]['completed_moves'],1)
            self.perform(run,key)
        with patch.object(workflow.Run,'perform',fresh):
            result=self.run_job(request_id='repeat-returns',chain_id=before['chain_id'],test_stage='returns')
        self.assertEqual(result['state'],'completed',result.get('message'))
        previous=json.loads((Path(before['directory'])/'result.json').read_bytes())
        self.assertEqual(next(row for row in previous['steps'] if row['id']=='returns')['trial_report']['rows'][0][0][0],
                         'Old measurement')

    def test_same_bits_but_wrong_saved_parameters_fail_before_green_and_next_stage(self):
        save=self.runtime.save.side_effect
        def wrong_save(body,purpose):
            receipt=save(body,purpose)
            p=profile.decode(body);p['maximum_velocity']+=1
            intended=self.runtime.current
            self.raw=slot.encode(profile.encode(p),native49=intended['native49'],generation=intended['generation'])
            return receipt
        self.runtime.save.side_effect=wrong_save
        result=self.run_job()
        self.assertEqual(self.performed,['preflight']);self.assertEqual(result['state'],'failed')
        self.assertIn('parameters and stage bits',result['message'])
        self.assertFalse(any(row['state']=='completed' for row in result['steps']))

    def test_reset_backs_up_actual_slot_then_reads_neutral_zero_bits_and_never_marks_preflight_passed(self):
        self.config.update(maximum_velocity=1000,output_direction=1,pwm_invert=False)
        self.runtime.endpoint.identity.return_value={'uid':UID,'build_id':'12'*16}
        p=profile.decode(self.runtime.current['body']);p['force']=[23]*512;p['friction']=[4]*512
        p['output']=[5]*1025;p['flags']=profile.INTERNAL_FF;p['provenance']['stage_mask']=255
        self.raw=slot.encode(profile.encode(p),native49=self.runtime.current['native49'],generation=12)
        self.runtime.current=slot.decode(self.raw);before=self.raw
        save=self.runtime.save.side_effect
        def checked_save(body,purpose):
            backup=json.loads((self.session.calibration_run.directory/'before.json').read_bytes())
            self.assertEqual(bytes.fromhex(backup['slot_hex']),before)
            return save(body,purpose)
        self.runtime.save.side_effect=checked_save
        with patch.object(workflow.Run,'perform',self.real_perform):
            workflow.execute(self.session,'calibration_reset',dict(id=1,uid=UID,request_id='reset'))
            self.session.calibration_run.thread.join(3)
        result=workflow.status(self.session);self.assertEqual(result['state'],'completed')
        current=profile.decode(self.runtime.current['body'])
        self.assertEqual(current['provenance']['stage_mask'],0);self.assertEqual(current['flags'],0)
        for field in ('force','friction','output'):self.assertEqual(set(current[field]),{0})
        self.assertEqual([c.args[1] for c in self.runtime.save.call_args_list],['completed-stages'])
        self.assertEqual(self.runtime.snapshot.call_count,2)
        self.assertFalse(any(row['state']=='completed' for row in result['steps']))
        self.assertEqual(self.session.devices[1]['source_profile']['completed_stage_mask'],0)

    def test_fresh_preflight_bootstraps_invalid_slot_but_resume_cannot_use_it(self):
        self.config.update(maximum_velocity=1000,output_direction=1,pwm_invert=False)
        self.runtime.endpoint.identity.return_value={'uid':UID}
        self.runtime.current=None;self.raw=b'\xff'*5120
        with patch.object(workflow.Run,'perform',self.real_perform):result=self.run_job(test_stage='preflight')
        self.assertEqual(result['state'],'completed')
        self.assertTrue(self.runtime.snapshot.call_args_list[0].kwargs['allow_invalid'])
        before=json.loads((Path(result['directory'])/'before.json').read_bytes())
        self.assertEqual(bytes.fromhex(before['slot_hex']),b'\xff'*5120)
        self.assertEqual(self.runtime.current['generation'],1)
        self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],1)

    def test_preflight_persists_configured_native_ceiling_after_archiving_original(self):
        self.config.update(maximum_velocity=1000,output_direction=1,pwm_invert=False)
        self.config['arm']['pwm_max']=300
        original=self.raw;native_before=self.runtime.current['native49']
        self.runtime.endpoint.identity.return_value={'uid':UID}
        with patch.object(workflow.Run,'perform',self.real_perform):result=self.run_job(test_stage='preflight')
        self.assertEqual(result['state'],'completed')
        backup=json.loads((Path(result['directory'])/'before.json').read_bytes())
        self.assertEqual(bytes.fromhex(backup['slot_hex']),original)
        self.assertEqual(bytes.fromhex(backup['native49_hex']),native_before)
        expected=bytearray(native_before);expected[16:18]=(300).to_bytes(2,'little')
        self.assertEqual(self.runtime.current['native49'],bytes(expected))
        self.assertEqual(self.runtime.save.call_count,1)
        self.assertEqual(result['metrics']['native_environment']['pwm_ceiling_before'],120)
        self.assertEqual(result['metrics']['native_environment']['pwm_ceiling_after'],300)
        self.config['arm']['pwm_max']=120
        continuation=self.run_job(request_id='wrong-cap',chain_id=result['chain_id'],test_stage='encoders')
        self.assertEqual(continuation['state'],'failed')
        self.assertIn('fresh Preflight',continuation['message'])
        self.assertEqual(self.runtime.save.call_count,1)

    def test_manual_route_records_without_profile_save_or_stage_bits(self):
        before=self.run_job();self.session.devices[1]['source_paired_snapshot']=True
        self.runtime.save.reset_mock();raw=self.raw
        with patch('servoproject_manual.perform') as perform:
            result=self.run_job(request_id='manual-lever',chain_id=before['chain_id'],test_stage='lever_load',
                fixture='lever',load_mass_g=200,lever_distance_mm=111,amplitude_deg=3,release_supported=True)
        self.assertEqual(result['state'],'recorded');self.assertEqual(self.raw,raw)
        perform.assert_called_once();self.runtime.save.assert_not_called()
        self.assertNotIn('lever_load',workflow.STAGE_BITS)

    def test_manual_fixture_is_confirmed_only_in_bound_ready_gate_and_kept_in_archive_report(self):
        before=self.run_job();self.session.devices[1]['source_paired_snapshot']=True
        import servoproject_manual as manual
        for stage,fields in [('fixed_output',dict(fixture='clamped_output',clamped=True,release_supported=True,output_guard_counts=3)),
                             ('lever_load',dict(fixture='lever',load_mass_g=200,lever_distance_mm=111,amplitude_deg=3,release_supported=True))]:
            with patch.object(manual,'_fixed',side_effect=RuntimeError('past Ready')) as fixed,patch.object(manual,'_lever',side_effect=RuntimeError('past Ready')) as lever:
                workflow.execute(self.session,'calibrate',dict(self.args,request_id='manual-ready-'+stage,
                                 chain_id=before['chain_id'],test_stage=stage))
                run=self.session.calibration_run
                try:
                    for _ in range(200):
                        if run.view.get('waiting_step') or not run.thread.is_alive():break
                        threading.Event().wait(.005)
                    pending=copy.deepcopy(run.view['waiting_step'])
                    self.assertEqual(pending['stage'],stage);self.assertTrue(pending['requires_fixture'])
                    fixed.assert_not_called();lever.assert_not_called()
                    for invalid in ({},dict(fields,release_supported=False)):
                        with self.assertRaises(ValueError):workflow.execute(self.session,'calibrate_step',dict(pending,action='continue',**invalid))
                        self.assertEqual(run.view['waiting_step'],pending);self.assertFalse(run.wake.is_set())
                    workflow.execute(self.session,'calibrate_step',dict(pending,action='continue',**fields))
                    run.thread.join(2);self.assertFalse(run.thread.is_alive())
                    (fixed if stage=='fixed_output' else lever).assert_called_once()
                    self.assertEqual(run.metrics['manual_measurement']['fixture']['type'],fields['fixture'])
                    if stage=='fixed_output':self.assertEqual(run.metrics['manual_measurement']['fixture']['output_guard_counts'],3)
                    run.view['manual_result']={'id':stage,'plot_artifact':{'id':'proof'}}
                    self.assertEqual(workflow.report(run.view)['manual_result'],run.view['manual_result'])
                finally:run.stop.set();run.wake.set();run.thread.join(2)

    def test_local_range_restores_accepted_model_and_preserves_saved_downstream_stages(self):
        before=self.run_job();accepted=profile.decode(self.runtime.current['body'])
        accepted['flags']=profile.INTERNAL_FF;accepted['force']=[4]*512
        # Establish this accepted profile in the existing chain before the local trial.
        self.runtime.save(profile.encode(accepted),'accepted-profile')
        run=self.session.calibration_run;run.checkpoint()
        archive=Path(before['directory'])/'result.json';archive.write_text(json.dumps(run.view))
        accepted_bytes=self.runtime.current['body'];self.performed=[]
        self.config.update(maximum_velocity=1000,output_direction=1,pwm_invert=False)
        self.runtime.range.return_value={'minimum_pwm':30,'maximum_pwm':100}
        run.metrics['source_sensors']={'noise_span':{'motor_unwrapped':1,'output_raw':1}}
        archive.write_text(json.dumps(run.view))
        with patch.object(workflow.Run,'perform',self.real_perform):
            result=self.run_job(request_id='local-range',chain_id=before['chain_id'],test_stage='range')
        self.assertEqual(result['state'],'completed');self.assertEqual(self.runtime.current['body'],accepted_bytes)
        self.assertEqual(result['metrics']['completed_stage_mask'],255)
        self.assertTrue(all(row['state']=='completed' for row in result['steps'] if row['id'] in workflow.PLAN))

    def test_accepted_new_motor_model_clears_only_dependent_stages_and_is_saved_before_done(self):
        before=self.run_job();self.performed=[]
        def perform(run,key):
            self.perform(run,key)
            p=profile.decode(self.runtime.current['body']);p['maximum_velocity']+=1
            run.metrics['source_model']={'body_hex':profile.encode(p).hex()}
        with patch.object(workflow.Run,'perform',perform):
            result=self.run_job(request_id='new-model',chain_id=before['chain_id'],test_stage='drive')
        self.assertEqual(result['state'],'completed');self.assertEqual(result['metrics']['completed_stage_mask'],15)
        self.assertEqual(profile.decode(self.runtime.current['body'])['maximum_velocity'],1001)
        for row in result['steps']:
            if row['id'] in ('controller','rotor','returns','verify'):
                self.assertEqual(row['state'],'pending');self.assertIn('repeat',row['detail'])
        stored=result['metrics']['servoproject_parameters']['drive']['stored']['body_hex']
        self.assertEqual(stored,self.runtime.current['body'].hex())
        self.assertNotIn('applied',result['metrics']['servoproject_parameters']['drive'])

    def test_unsaved_archive_success_cannot_become_a_current_device_prerequisite(self):
        before=self.run_job(test_stage='preflight')
        run=self.session.calibration_run
        p=profile.decode(self.runtime.current['body']);p['provenance']['stage_mask']=0
        self.runtime.save(profile.encode(p),'external-clear')
        run.checkpoint()
        (run.directory/'result.json').write_text(json.dumps(run.view))
        self.performed=[]
        result=self.run_job(request_id='resume-unsaved',chain_id=before['chain_id'],test_stage='encoders')
        self.assertEqual(result['state'],'failed');self.assertIn('Save source prerequisite preflight',result['message'])
        self.assertEqual(self.performed,[])

    def test_one_only_and_continue_keep_exact_prerequisite_chain(self):
        before=self.run_job(test_stage='preflight')
        after=self.run_job(request_id='two',chain_id=before['chain_id'],test_stage='encoders')
        self.assertEqual(self.performed,['preflight','encoders'])
        states={row['id']:row['state'] for row in after['steps']}
        self.assertEqual(states['preflight'],'completed');self.assertEqual(states['encoders'],'completed');self.assertEqual(states['range'],'pending')
        rejected=self.run_job(request_id='three',chain_id=before['chain_id'],test_stage='drive')
        self.assertEqual(rejected['state'],'failed');self.assertIn('prerequisite range',rejected['message'])

    def test_recorded_effective_cap_follows_returns_and_manual_continuation_without_config_rewrite(self):
        def perform(run,key):
            self.perform(run,key)
            if key=='returns':
                native=bytearray(self.runtime.native);native[16:18]=(500).to_bytes(2,'little')
                self.runtime.save(self.runtime.current['body'],'extended-cap',native49=bytes(native))
                run.config['arm']['pwm_max']=500
                run.metrics['effective_environment']=dict(base_configuration_sha256=self.config['sha256'],base_pwm_max=120,effective_pwm_max=500)
        with patch.object(workflow.Run,'perform',perform):before=self.run_job()
        self.assertEqual(before['state'],'completed');self.assertEqual(self.config['arm']['pwm_max'],120)
        self.runtime.endpoint.assert_released=Mock()
        with patch.object(workflow.Run,'perform',self.real_perform):observed=self.run_job(request_id='observe',test_stage='verify')
        self.assertEqual(observed['state'],'completed');self.assertTrue(observed['observation_only'])
        after=self.run_job(request_id='same-model',chain_id=before['chain_id'],test_stage='returns')
        self.assertEqual(after['state'],'completed');self.assertEqual(self.session.calibration_run.config['arm']['pwm_max'],500)
        manual=workflow.Run(self.session,dict(self.args,chain_id=before['chain_id'],test_stage='lever_load'),self.config,None,None)
        self.assertEqual(manual.config['arm']['pwm_max'],500);self.assertFalse(manual.observation_only)
        self.assertEqual(manual.config['sha256'],self.config['sha256'])

    def test_unscoped_verify_reads_actual_ceiling_without_writing_profile_or_adopting_motion_permission(self):
        native=bytearray(self.runtime.native);native[16:18]=(500).to_bytes(2,'little')
        self.runtime.save(self.runtime.current['body'],'external-cap',native49=bytes(native))
        before=self.raw;self.runtime.save.reset_mock()
        self.runtime.endpoint.assert_released=Mock()
        with patch.object(workflow.Run,'perform',self.real_perform):result=self.run_job(test_stage='verify')
        self.assertEqual(result['state'],'completed',result.get('message'));self.assertEqual(self.raw,before)
        self.runtime.save.assert_not_called()
        self.assertEqual(result['observed_environment']['pwm_max'],500)
        self.assertFalse(result['observed_environment']['allowed_for_motion'])
        self.assertEqual(self.session.calibration_run.config['arm']['pwm_max'],120)

    def test_early_read_failure_keeps_latest_checkpoint_instead_of_old_migration_hash(self):
        before=self.run_job();self.session.devices[1]['source_paired_snapshot']=True
        snapshot=self.runtime.snapshot.side_effect
        self.runtime.snapshot.side_effect=TimeoutError('read failed')
        failed=self.run_job(request_id='lost-read',chain_id=before['chain_id'],test_stage='output_map')
        path=Path(failed['directory'])/'result.json';record=json.loads(path.read_bytes())
        record['metrics']['configuration_changes']=[{'acquisition_firmware':{'expected_slot_sha256':'00'*32}}]
        path.write_text(json.dumps(record))
        self.runtime.snapshot.side_effect=snapshot
        after=self.run_job(request_id='retry-read',chain_id=before['chain_id'],test_stage='output_map')
        self.assertEqual(after['state'],'completed')

    def test_profile_changed_after_prerequisite_fails_before_any_stage(self):
        before=self.run_job(test_stage='preflight')
        self.raw=b'changed'
        after=self.run_job(request_id='two',chain_id=before['chain_id'],test_stage='encoders')
        self.assertEqual(after['state'],'failed');self.assertIn('profile changed',after['message'])
        self.assertEqual(self.performed,['preflight'])

    def test_failed_stage_stops_sequence_and_blocks_fallback_to_old_green(self):
        def perform(run,key):
            self.perform(run,key)
            if key=='range':raise ValueError('No repeated starts above noise')
        with patch.object(workflow.Run,'perform',perform):result=self.run_job()
        self.assertEqual(self.performed,['preflight','encoders','range'])
        self.assertEqual(result['state'],'failed')
        self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],3)
        self.assertEqual([c.args[1] for c in self.runtime.save.call_args_list],['completed-stages']*2+['range-restore'])
        rejected=self.run_job(request_id='two',chain_id=result['chain_id'],test_stage='drive')
        self.assertEqual(rejected['state'],'failed');self.assertIn('prerequisite range',rejected['message'])

    def test_failed_local_retest_keeps_device_prerequisites_for_the_next_stage(self):
        before=self.run_job()
        def fail_range(run,key):
            self.perform(run,key)
            p=profile.decode(self.runtime.current['body']);p['provenance']['stage_mask']=0
            self.runtime.save(profile.encode(p),'range-preparation')
            raise ValueError('Local range trial failed')
        with patch.object(workflow.Run,'perform',fail_range):
            failed=self.run_job(request_id='failed-range',chain_id=before['chain_id'],test_stage='range')
        self.assertEqual(failed['state'],'failed')
        self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],255)
        self.performed=[]
        resumed=self.run_job(request_id='following-drive',chain_id=before['chain_id'],test_stage='drive')
        self.assertEqual(resumed['state'],'completed');self.assertEqual(self.performed,['drive'])

    def test_worker_saves_first_fault_fields_before_cleanup_even_if_release_fails(self):
        from research.servoproject_sts.adapter import Receipt,SourceCycleRejected
        from research.servoproject_sts.test_adapter import first_fault_reply
        for cleanup_fails in (False,True):
            with self.assertRaises(SourceCycleRejected) as caught:
                Receipt.decode(first_fault_reply(),7,19,clock_hz=6000000)
            failure=caught.exception;diagnostic=copy.deepcopy(failure.diagnostic)
            def perform(run,key):
                self.perform(run,key)
                if key=='range':raise failure
            def release():
                stored=self.session.calibration_run.metrics['failure']
                self.assertEqual(stored['diagnostic'],diagnostic)
                failure.diagnostic['snapshot']['motor_errors']=999
                if cleanup_fails:raise SourceCycleRejected(6,512)
            self.runtime.released.side_effect=release
            with patch.object(workflow.Run,'perform',perform):
                result=self.run_job(request_id='fault-'+str(cleanup_fails))
            expected=dict(stage='range',run_id=result['run_id'],result=6,faults=514,diagnostic=diagnostic,
                          error_type='SourceCycleRejected',message=str(failure))
            saved=json.loads((Path(result['directory'])/'result.json').read_bytes())
            self.assertEqual(saved['metrics']['failure'],expected)
            self.assertEqual(result['metrics']['failure'],expected)
            self.assertEqual(saved['state'],'failed')
            self.assertEqual(saved['release_verified'],not cleanup_fails)
            self.assertIn('First fault 0x2',saved['message'])
            states={row['id']:row['state'] for row in saved['steps']}
            self.assertEqual(states['range'],'failed');self.assertEqual(states['drive'],'pending')

    def test_manual_wait_accepts_bound_token_and_stop_is_nonblocking(self):
        workflow.execute(self.session,'calibrate',dict(self.args,step_mode='manual'))
        run=self.session.calibration_run
        for _ in range(100):
            pending=workflow.status(self.session).get('waiting_step')
            if pending:break
            time.sleep(.01)
        self.assertTrue(pending)
        with self.assertRaisesRegex(ValueError,'pending'):
            workflow.execute(self.session,'calibrate_step',dict(pending,token='wrong',action='continue'))
        workflow.execute(self.session,'calibration_stop',{})
        run.thread.join(2)
        self.assertEqual(workflow.status(self.session)['state'],'stopped')
        self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],1)

    def test_failed_later_stage_keeps_completed_lineage_after_verified_model_save_or_rotor_restore(self):
        for failed_stage in ('drive','controller','rotor','returns'):
            with self.subTest(stage=failed_stage):
                self.runtime.save.reset_mock();self.performed=[]
                def perform(run,key):
                    self.perform(run,key)
                    if key=='drive' and failed_stage=='drive':
                        p=profile.decode(self.runtime.current['body']);p['provenance']['stage_mask']=0
                        self.runtime.save(profile.encode(p),'drive-preparation')
                    if key=='controller':
                        p=profile.decode(self.runtime.current['body']);p['flags']=profile.INTERNAL_FF
                        self.runtime.save(profile.encode(p),'controller')
                    if key=='rotor':
                        before=self.runtime.current['body'];p=profile.decode(before);p['flags']=0
                        self.runtime.save(profile.encode(p),'rotor-preparation')
                        self.runtime.save(before,'rotor-restore')
                    if key==failed_stage:raise ValueError('original stage failure')
                with patch.object(workflow.Run,'perform',perform):result=self.run_job(request_id='failure-'+failed_stage)
                expected=(1<<workflow.PLAN.index(failed_stage))-1
                self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],expected)
                self.assertEqual(result['metrics']['completed_stage_mask'],expected)
                self.assertEqual(sum(c.args[1]=='completed-stages' for c in self.runtime.save.call_args_list),workflow.PLAN.index(failed_stage))
                self.assertEqual(result['state'],'failed');self.assertTrue(result['release_verified'])
                self.assertEqual(result['message'],'original stage failure')

    def test_uncertain_install_or_failed_restore_does_not_save_stage_bits(self):
        for uncertain in (True,False):
            self.runtime.save.reset_mock();self.runtime.install_pending=False
            def perform(run,key):
                self.perform(run,key)
                if key=='drive':
                    self.runtime.install_pending=uncertain
                    if not uncertain:run.metrics['restoration_required']='Recovery required'
                    raise ValueError('original stage failure')
            with patch.object(workflow.Run,'perform',perform):result=self.run_job(request_id='uncertain-'+str(uncertain))
            self.assertEqual(sum(c.args[1]=='completed-stages' for c in self.runtime.save.call_args_list),3)
            self.assertEqual(result['state'],'failed')

    def test_profile_checkpoint_timeout_cannot_change_successful_release_to_false(self):
        def snapshot(**kw):
            if self.runtime.save.called:raise TimeoutError('A3 checkpoint timeout')
            return self.raw,slot.decode(self.raw)['native49']
        self.runtime.snapshot.side_effect=snapshot
        result=self.run_job(test_stage='preflight')
        self.assertTrue(result['release_verified']);self.assertEqual(result['state'],'failed')
        self.assertIn('A3 checkpoint timeout',result['metrics']['persistence_error']['message'])
        self.assertEqual(self.runtime.save.call_count,1)

    def test_fresh_connection_uses_only_current_device_mask_and_never_another_run(self):
        result=self.run_job(test_stage='preflight')
        self.session.serial=object()
        current=workflow.status(self.session)
        self.assertNotIn('run_id',current)
        rows={r['id']:r['state'] for r in current['persisted_profile']['steps']}
        self.assertEqual(rows['preflight'],'completed');self.assertEqual(rows['drive'],'pending')
        self.assertEqual(rows['output_map'],'pending')
        self.assertFalse(current['persisted_profile']['output_map_present'])
        self.assertFalse(current['persisted_profile']['internal_feedforward'])
        saved=self.session.devices[1]['source_profile'];saved['completed_stage_mask']=0
        current=workflow.status(self.session)
        self.assertFalse(any(r['state']=='completed' for r in current['persisted_profile']['steps']))
        saved['completed_stage_mask']=255;saved['stage_metadata_valid']=False
        current=workflow.status(self.session)
        self.assertFalse(any(r['state']=='completed' for r in current['persisted_profile']['steps']))
        self.assertIsNone(current['persisted_profile']['internal_feedforward'])

    def test_unchanged_completed_mask_does_not_provision_again(self):
        self.run_job(test_stage='preflight')
        self.runtime.save.reset_mock()
        self.session.calibration_run.persist_passes()
        self.runtime.save.assert_not_called()

    def configuration(self,**changes):
        value=dict(uid=UID,acquisition_period_s=.02,settle_time_s=1.5,build_id='ab'*16,
                   application='reviewed.bin',arm=dict(pwm_max=120),**changes)
        raw=(json.dumps(value,indent=2)+'\n').encode()
        self.config.clear();self.config.update(value,sha256=hashlib.sha256(raw).hexdigest(),_source_bytes=raw)
        return raw

    def test_drive_restart_accepts_only_new_drive_timing_and_keeps_exact_old_record(self):
        before_config=self.configuration()
        def fail_fit(run,key):
            self.perform(run,key)
            run.metrics['effective_environment']=dict(base_configuration_sha256=self.config['sha256'],
                base_pwm_max=120,effective_pwm_max=120)
            if key=='drive':raise ValueError('math domain error')
        with patch.object(workflow.Run,'perform',fail_fit):
            before=self.run_job()
        previous=Path(before['directory'])/'result.json';original=previous.read_bytes()
        self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],7)
        self.assertEqual((previous.parent/'configuration.json').read_bytes(),before_config)
        self.performed=[]
        after_config=self.configuration(drive_acquisition_period_s=.010,drive_motor_settle_time_s=.3)
        after=self.run_job(request_id='new-drive',chain_id=before['chain_id'],test_stage='drive')
        self.assertEqual(after['state'],'completed',after.get('message'));self.assertEqual(self.performed,['drive'])
        self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],15)
        self.assertEqual(self.session.calibration_run.config['arm']['pwm_max'],120)
        self.assertEqual(after['metrics']['effective_environment']['base_configuration_sha256'],self.config['sha256'])
        change=after['metrics']['configuration_changes'][-1]
        self.assertEqual(change['previous_run_id'],before['run_id'])
        self.assertEqual(change['before_sha256'],before['configuration_sha256'])
        self.assertEqual(change['after_sha256'],after['configuration_sha256'])
        self.assertNotEqual(change['before_sha256'],change['after_sha256'])
        self.assertEqual(change['changes'],dict(drive_acquisition_period_s=dict(before=None,after=.010),
                                                drive_motor_settle_time_s=dict(before=None,after=.3)))
        self.assertEqual(previous.read_bytes(),original)
        self.assertEqual((Path(after['directory'])/'configuration.json').read_bytes(),after_config)

    def test_changed_prerequisite_dependencies_or_completed_drive_timing_fail_before_device_io(self):
        self.configuration();before=self.run_job()
        cases=[dict(drive_acquisition_period_s=.01,drive_motor_settle_time_s=.3),
               dict(current_max=10),dict(native_mode=1)]
        for changes in cases:
            self.configuration(**changes);self.runtime.snapshot.reset_mock()
            with self.subTest(changes=changes),self.assertRaisesRegex(ValueError,'completed prerequisites'):
                self.run_job(request_id=str(changes),chain_id=before['chain_id'],start_stage='controller')
            self.runtime.snapshot.assert_not_called()
        for field,value in [('acquisition_period_s',.01),('settle_time_s',.3),('build_id','cd'*16),
                            ('arm',dict(pwm_max=130)),('application','different.bin')]:
            raw=json.loads(self.configuration());raw[field]=value
            encoded=json.dumps(raw).encode();self.config.update(raw,sha256=hashlib.sha256(encoded).hexdigest(),_source_bytes=encoded)
            self.runtime.snapshot.reset_mock()
            with self.subTest(field=field),self.assertRaisesRegex(ValueError,'completed prerequisites'):
                self.run_job(request_id=field,chain_id=before['chain_id'],start_stage='drive')
            self.runtime.snapshot.assert_not_called()

    def test_changed_config_requires_exact_previous_and_current_source_bytes(self):
        self.configuration();before=self.run_job(test_stage='preflight')
        path=Path(before['directory'])/'configuration.json';original=path.read_bytes()
        self.configuration(drive_acquisition_period_s=.01,drive_motor_settle_time_s=.3)
        for bad in (None,b'{}'):
            if bad is None:path.unlink()
            else:path.write_bytes(bad)
            self.runtime.snapshot.reset_mock()
            with self.subTest(bad=bad),self.assertRaisesRegex(ValueError,'Previous configuration snapshot'):
                self.run_job(request_id=str(bad),chain_id=before['chain_id'],test_stage='encoders')
            self.runtime.snapshot.assert_not_called()
        path.write_bytes(original);self.config['_source_bytes']=b'{}'
        with self.assertRaisesRegex(ValueError,'Current configuration snapshot'):
            self.run_job(request_id='bad-current',chain_id=before['chain_id'],test_stage='encoders')

    def test_config_adjustment_does_not_weaken_existing_slot_binding(self):
        self.configuration();before=self.run_job(test_stage='preflight')
        self.configuration(drive_acquisition_period_s=.01,drive_motor_settle_time_s=.3)
        self.raw=b'changed device slot';self.performed=[]
        after=self.run_job(request_id='changed-slot',chain_id=before['chain_id'],test_stage='encoders')
        self.assertEqual(after['state'],'failed');self.assertIn('profile changed',after['message'])
        self.assertEqual(self.performed,[])

    def test_config_failure_and_manual_stage_fail_before_worker_or_device(self):
        with self.assertRaisesRegex(ValueError,'paired snapshot'):
            workflow.execute(self.session,'calibrate',dict(self.args,test_stage='output_map'))
        self.runtime.snapshot.assert_not_called()
        with patch.object(runner,'load_config',side_effect=ValueError('Missing preservation proof')):
            with self.assertRaisesRegex(ValueError,'preservation'):workflow.execute(self.session,'calibrate',self.args)
        self.runtime.snapshot.assert_not_called()

    def test_single_output_opens_released_prepare_without_fixture_but_ready_requires_actual_setup(self):
        before=self.run_job();self.session.devices[1]['source_paired_snapshot']=True
        for index,fields in enumerate(({},dict(fixture='bare'))):
            with self.subTest(fields=fields),patch.object(workflow.Run,'perform',self.real_perform):
                self.runtime.arm.side_effect=RuntimeError('Test stopped after valid Ready')
                self.runtime.arm.reset_mock();self.runtime.save.reset_mock();self.runtime.released.reset_mock()
                workflow.execute(self.session,'calibrate',dict(self.args,request_id='output-prepare-'+str(index),
                    chain_id=before['chain_id'],test_stage='output_map',**fields))
                run=self.session.calibration_run
                try:
                    for _ in range(200):
                        if run.view.get('waiting_step') or not run.thread.is_alive():break
                        threading.Event().wait(.005)
                    pending=copy.deepcopy(run.view['waiting_step'])
                    self.assertEqual((pending['stage'],pending['phase']),('output_map','prepare'))
                    self.assertTrue(pending['released']);self.assertTrue(pending['requires_fixture'])
                    self.runtime.released.assert_called_once();self.runtime.arm.assert_not_called();self.runtime.save.assert_not_called()
                    for invalid in ({},dict(fixture='drum',load_mass_g=200,pulley_radius_mm=20),
                                    dict(fixture='lever',load_mass_g=200,pulley_radius_mm=20,release_supported=True)):
                        with self.assertRaises(ValueError):
                            workflow.execute(self.session,'calibrate_step',dict(pending,action='continue',**invalid))
                        self.assertEqual(run.view['waiting_step'],pending);self.assertFalse(run.wake.is_set())
                        self.runtime.arm.assert_not_called();self.runtime.save.assert_not_called()
                    workflow.execute(self.session,'calibrate_step',dict(pending,action='continue',fixture='drum',
                        load_mass_g=200,pulley_radius_mm=20,release_supported=True))
                    run.thread.join(2)
                    self.assertFalse(run.thread.is_alive());self.runtime.arm.assert_called_once()
                    self.assertEqual(run.metrics['source_output']['fixture']['mass_g'],200)
                    self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],255)
                finally:
                    run.stop.set();run.wake.set();run.thread.join(2)

    def test_progress_never_waits_for_the_ui_lock(self):
        run=workflow.Run(self.session,self.args,self.config,None,None)
        held=threading.Event();release=threading.Event()
        def owner():
            with self.session.lock:held.set();release.wait(2)
        thread=threading.Thread(target=owner);thread.start();held.wait(1)
        before=time.monotonic()
        try:
            run.progress('rotor',1)
            run.progress('range',None,message='Range probe',fraction=.5)
            run.progress('returns',None,trial_report={'rows':[[['Measured','']]],'completed_moves':1})
        finally:release.set();thread.join()
        self.assertLess(time.monotonic()-before,.1)

    def test_probe_progress_uses_existing_bounded_status_publication(self):
        run=workflow.Run(self.session,self.args,self.config,None,None)
        with patch.object(workflow.time,'monotonic',side_effect=[100,100.1,100.3]):
            run.progress('range',None,message='First completed probe',fraction=.25)
            run.progress('range',None,message='Throttled',fraction=.5)
            self.assertEqual((run.view['message'],run.view['progress']),('First completed probe',.25))
            run.progress('range',None,message='Next completed probe',fraction=.5)
        self.assertEqual((run.view['message'],run.view['progress']),('Next completed probe',.5))

    def test_rotor_restores_controller_gains_and_feedforward_before_comparison(self):
        self.perform_patch.stop()
        p=profile.decode(self.runtime.current['body']);p['flags']=profile.INTERNAL_FF
        before=profile.encode(p);self.runtime.current['body']=before
        run=workflow.Run(self.session,self.args,self.config,None,None)
        self.runtime.install_pending=False
        run.capture_rotor=Mock(return_value=([],[]))
        self.runtime.returns.return_value=dict(motor_rms_rad=.001,output_gap_rad=.002,output_scatter_rad=.001)
        source_model=SimpleNamespace(cogging=[2]*512,reducedFriction=[3]*512)
        with patch('servoproject_rotor.fit',return_value=(source_model,{})),patch('diagnostics.servoproject_oracle.plot_export.export_plots',return_value={}),patch.object(run,'plots'):
            run.perform('rotor')
        saves={call.args[1]:profile.decode(call.args[0]) for call in self.runtime.save.call_args_list}
        self.assertEqual(saves['rotor-preparation']['initial_gains']['position_speed'],14)
        self.assertEqual(saves['rotor-preparation']['flags'],0)
        for name in ('rotor-baseline-controller','rotor-candidate'):
            self.assertEqual(saves[name]['initial_gains'],p['initial_gains'])
            self.assertEqual(saves[name]['flags'],profile.INTERNAL_FF)
        self.assertEqual(saves['rotor-candidate']['force'],[2]*512)
        self.assertEqual(self.runtime.returns.call_count,6)

    def test_failed_rotor_restore_cannot_mask_source_capture_fault(self):
        from research.servoproject_sts.adapter import SourceCycleRejected
        self.perform_patch.stop();run=workflow.Run(self.session,self.args,self.config,None,None)
        failure=SourceCycleRejected(6,32);self.runtime.capture.side_effect=failure
        self.runtime.install_pending=False;save=self.runtime.save.side_effect
        def restore_failed(body,purpose):
            if purpose=='rotor-restore':raise ValueError('active alarm prevents restoration')
            return save(body,purpose)
        self.runtime.save.side_effect=restore_failed
        with self.assertRaises(SourceCycleRejected) as caught:run.perform('rotor')
        self.assertIs(caught.exception,failure)
        self.assertEqual(run.metrics['cleanup_errors'][0]['operation'],'rotor-restore')
        self.assertIn('Profile restoration failed',run.metrics['restoration_required'])


if __name__=='__main__':unittest.main()
