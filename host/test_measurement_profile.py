import io
import struct
import threading
import unittest
import zlib
from types import SimpleNamespace
from unittest.mock import Mock,patch

import calibration_motion as motion
import measurement_profile as measurement


class MeasurementConditions(unittest.TestCase):
    def setUp(self):
        original=bytearray(424)
        original[:8]=bytes((3,1,10,31,7,12,100,13))
        original[264:266]=b'\2\4'
        original[269]=1
        original[417],original[420],original[422]=60,20,45
        self.base=self.live=bytes(original)
        self.staged=None
        self.previewed=False
        self.commands=[]
        self.port=object()
        self.uid='01'*12
        self.session=SimpleNamespace(lock=threading.RLock(),serial=self.port,selected=1,closed=threading.Event())
        self.run=SimpleNamespace(session=self.session,start_port=self.port,id="test-run",node=1,uid=self.uid,tx=None,
            stop=threading.Event(),metrics={},active=dict(generation=7,payload_hex=self.base.hex()),lo=45,hi=55,cap=100)
        self.enterContext(patch.object(measurement.profiles,'_identity',return_value=(bytes.fromhex(self.uid),{})))
        self.enterContext(patch.object(measurement.profiles,'_status',side_effect=self.status))
        self.stage=self.enterContext(patch.object(measurement.profiles,'stage_candidate',side_effect=self.stage_profile))
        self.preview=self.enterContext(patch.object(measurement.profiles,'preview_candidate',side_effect=self.preview_profile))
        self.discard=self.enterContext(patch.object(measurement.profiles,'discard_candidate',side_effect=self.discard_profile))
        self.commit=self.enterContext(patch.object(measurement.profiles,'commit_candidate'))
        self.enterContext(patch.object(measurement.device,'read_registers',side_effect=self.read))
        self.enterContext(patch.object(motion.Motion,'wait_after_staging',lambda guard,tx:setattr(guard.run,'ready_profile_tx',tx)))
        self.enterContext(patch.object(motion.Motion,'_command',lambda guard,packet,state:self.arm(guard,packet)))
        self.enterContext(patch.object(motion.Motion,'release',lambda guard:self.release(guard)))
        self.bad_flags=False

    def status(self,*_):
        return dict(generation=7,crc32=zlib.crc32(self.base),stage_tx=111 if self.staged else 0,
                    flags=(3 if self.staged else 0)|(8 if self.previewed else 0))

    def stage_profile(self,port,node,uid,generation,payload):
        self.assertEqual((port,node,uid,generation,self.staged),(self.port,1,self.uid,7,None))
        self.staged=payload
        return 111

    def preview_profile(self,*_):
        self.previewed=True
        self.live=self.staged
        return dict(crc32=zlib.crc32(self.live),generation=7)

    def discard_profile(self,*_):
        self.staged=None
        self.previewed=False
        self.live=self.base

    def arm(self,guard,packet):
        self.commands.append(packet[0])
        reply=bytearray(32)
        struct.pack_into('<HH',reply,20,50,50)
        return reply

    def release(self,guard):
        self.commands.append(5)
        self.previewed=False
        self.live=self.base
        guard.armed=False

    def read(self,port,node,addr,size):
        self.assertEqual((port,node),(self.port,1))
        if addr==40: return bytes(1)
        if (addr,size)==(56,8): return bytes((50,0,0,0,0,0,119,38))
        if addr==0xA5: return b'SM\1\0'+struct.pack('<I',self.last_guard.token)+bytes(24)
        if addr==0xA7: return b'PX\1\0'+struct.pack('<III',zlib.crc32(self.live),zlib.crc32(self.staged) if self.staged else 0,7)
        if addr==0xA0:
            return b'DF\1\0'+self.live[1:6]+bytes(27)+self.live[6:7]+bytes(3)
        if addr==0xA8:
            return b'MP\1\0'+bytes([self.live[7]^(4 if self.bad_flags and self.previewed else 0)])+bytes(19)
        self.fail(f'Unexpected bank {addr:#x}')

    def lease(self):
        self.last_guard=motion.Motion(self.run,io.StringIO())
        return self.last_guard

    def test_board1_direct_stages_use_the_saved_profile_before_rest_and_preserve_sensor_epoch(self):
        from calibration_workflow import Run
        from drive_range import check_errors,RangeRejected
        self.run.fixture="bare"
        self.run.arm=self.lease
        self.session.devices={1:dict(uid=self.uid,board=1,motor=1,output=2,timed=2,caps=16,clock=6_000_000)}
        self.run.metrics.clear()
        for name in ("encoders","range","drive"):
            def record():
                setup=self.run.measurement_setup
                self.assertTrue(setup["entered"])
                self.assertTrue(setup["direct_pwm_only"])
                self.assertEqual((self.live,setup["payload"],setup["crc32"]),(self.base,self.base,zlib.crc32(self.base)))
                check_errors(self.run,dict(motor_errors=1,output_errors=0))
                with self.lease():
                    # The historical flash produced 2/4. None is requested here.
                    check_errors(self.run,dict(motor_errors=1,output_errors=0))
            Run.measure_upstream(self.run,name,record)
            item=self.run.metrics["measurement_profiles"][name][0]
            self.assertEqual((item["restored"],item["leases"],item["crc32"],item["features"]),
                             (True,1,zlib.crc32(self.base),self.base[7]))
        self.stage.assert_not_called()
        self.preview.assert_not_called()
        self.discard.assert_not_called()
        self.commit.assert_not_called()
        self.assertEqual(self.commands,[1,5]*3)
        def failed():
            with self.lease():
                check_errors(self.run,dict(motor_errors=2,output_errors=4))
        with self.assertRaisesRegex(RangeRejected,"error counters changed"):
            Run.measure_upstream(self.run,"range",failed)
        self.assertIsNone(self.run.measurement_setup)
        self.assertEqual(self.commands[-1],5)
        self.stage.assert_not_called()

    def test_direct_scope_rejects_position_loaded_arm_keepalive_and_mismatched_live_crc_before_motion(self):
        from calibration_workflow import Run
        self.run.fixture="bare"
        self.run.arm=self.lease
        self.session.devices={1:dict(uid=self.uid,board=1,motor=1,output=2,timed=2,caps=16,clock=6_000_000)}
        def reject_motion():
            guard=self.lease()
            for opcode in (2,4,6):
                with self.subTest(opcode=opcode),self.assertRaisesRegex(ValueError,"only ordinary ARM"):
                    guard._exchange_guard(bytes([opcode])+bytes(10))
        with patch.object(measurement.device,"send_write") as write:
            Run.measure_upstream(self.run,"range",reject_motion)
            write.assert_not_called()
        self.live=measurement.upstream(self.base)
        called=[]
        with self.assertRaisesRegex(ValueError,"Live measurement profile"):
            Run.measure_upstream(self.run,"drive",lambda:called.append(True))
        self.assertEqual(called,[])
        self.stage.assert_not_called()

    def test_legacy_sensor_and_optional_filter_trials_keep_their_own_staged_conditions(self):
        from calibration_workflow import Run
        self.run.fixture="bare"
        self.run.arm=self.lease
        self.session.devices={1:dict(uid=self.uid,board=1,motor=1,output=2,timed=2,caps=16,clock=6_000_000)}
        def original_method():
            self.assertFalse(self.run.measurement_setup["direct_pwm_only"])
            with self.lease():
                self.assertEqual(self.live,measurement.upstream(self.base))
        Run.measure_upstream(self.run,"output_filter",original_method)
        self.session.devices[1]["timed"]=1
        Run.measure_upstream(self.run,"encoders",original_method)
        self.assertEqual(self.stage.call_count,2)
        self.assertEqual(self.preview.call_count,2)
        self.assertEqual(self.discard.call_count,2)

    def test_range_inherits_counters_from_completed_encoders_across_a_read_only_filter(self):
        from calibration_workflow import Run
        from drive_range import RangeRejected,check_errors
        self.run.fixture="bare"
        self.run.arm=self.lease
        self.session.devices={1:dict(uid=self.uid,board=1,motor=1,output=2,timed=2,caps=16,clock=6_000_000)}
        health=dict(state="ok",method="timed_direct_pwm",baseline_errors=dict(motor_errors=1,output_errors=0))
        Run.measure_upstream(self.run,"encoders",lambda:self.run.metrics.update(encoder_health=health))
        Run.measure_upstream(self.run,"output_filter",lambda:None)
        with self.assertRaisesRegex(RangeRejected,"error counters changed"):
            Run.measure_upstream(self.run,"range",lambda:check_errors(self.run,dict(motor_errors=2,output_errors=4)))
        self.assertEqual(self.commands,[])
        self.stage.assert_not_called()
        with self.assertRaisesRegex(ValueError,"verified recovery"):
            self.run.metrics["post_flash_encoders"]=dict(tx=111,motor_errors=2,output_errors=4)
            Run.measure_upstream(self.run,"range",lambda:self.fail("Unverified transaction should stop"))

    def test_only_matched_filter_stage_and_verified_two_encoder_recovery_start_a_new_epoch(self):
        from drive_range import check_errors,RangeRejected
        errors=dict(motor_errors=1,output_errors=0)
        self.run.metrics["direct_encoder_epoch"]=dict(generation=7,crc32=97,recovery_tx=None,errors=errors)
        recovery=dict(tx=22,frames=4,warm=16,stable_ticks=770_000,motor_age=3000,output_age=5000,
                      motor_errors=2,output_errors=4)
        self.run.metrics["post_flash_encoders"]=recovery
        staged=dict(encoder_recovery_tx=22,restored=True,generation=7,base_crc32=97,crc32=202)
        self.run.metrics["measurement_profiles"]=dict(output_filter=[staged])
        setup=dict(generation=7,base_crc32=97,record={})
        for field,value in (("restored",False),("encoder_recovery_tx",23)):
            with self.subTest(field=field),patch.dict(staged,{field:value}),self.assertRaisesRegex(ValueError,"verified recovery"):
                measurement.carry_encoder_epoch(self.run,setup)
        with patch.dict(recovery,output_age=13000),self.assertRaisesRegex(ValueError,"verified recovery"):
            measurement.carry_encoder_epoch(self.run,setup)
        measurement.carry_encoder_epoch(self.run,setup)
        self.assertEqual(setup["record"]["counter_source"],"verified filter flash recovery")
        with self.assertRaises(RangeRejected):
            check_errors(self.run,dict(motor_errors=2,output_errors=5))

    def test_filter_commit_needs_matching_readback_and_fresh_both_axis_rest(self):
        setup=dict(generation=8,base_crc32=202,record={})
        self.run.metrics["direct_encoder_epoch"]=dict(generation=7,crc32=97,recovery_tx=None,errors=dict(motor_errors=1,output_errors=0))
        commit=dict(tx=22,before_generation=7,before_crc32=97,crc32=202,filter_only=True)
        self.run.metrics["as5600"]=dict(state="applied",generation=8,filter_commit=commit)
        self.run.check_drive_release=lambda *_:None
        rows=[dict(tick=i*30000,motor_tick=i*30000,output_tick=i*30000,output_raw=50,rotor=100,
                   applied_pwm=0,pwm_tick=100,pwm_seq=1,motor_errors=2,output_errors=4) for i in range(82)]
        with patch("encoder_health.rest_frames",return_value=rows) as rest:
            with patch.dict(commit,tx=None),self.assertRaisesRegex(ValueError,"verified filter-only"):
                measurement.carry_encoder_epoch(self.run,setup)
            with patch.dict(rows[40],output_errors=3),self.assertRaisesRegex(ValueError,"output encoder"):
                measurement.carry_encoder_epoch(self.run,setup)
            self.assertNotIn("encoder_recovery",commit)
            measurement.carry_encoder_epoch(self.run,setup)
            measurement.carry_encoder_epoch(self.run,setup)
            self.assertEqual(rest.call_count,2)
        self.assertEqual(commit["encoder_recovery"]["errors"],dict(motor_errors=2,output_errors=4))

    def test_each_arm_reapplies_verified_upstream_profile_and_restores_after_release(self):
        upstream=measurement.upstream(self.base)
        self.assertEqual(upstream[:8],bytes((3,1,6,24,5,12,0,1)))
        self.assertEqual(upstream[8:],self.base[8:])
        with measurement.using(self.run,upstream,'range'):
            for _ in range(3):
                with self.lease(): self.assertEqual(self.live,upstream)
                self.assertEqual(self.live,self.base)
        self.assertEqual(self.preview.call_count,3)
        self.assertEqual(self.stage.call_count,1)
        self.assertEqual(self.discard.call_count,1)
        self.assertIsNone(self.run.tx)
        self.commit.assert_not_called()
        record=self.run.metrics['measurement_profiles']['range'][0]
        self.assertEqual((record['leases'],record['restored']),(3,True))
        self.assertEqual((record['position_counts'],record['supply_v'],record['temperature_c']),(50,11.9,38))

    def test_first_arm_activates_preview_after_more_than_two_seconds_of_released_rest(self):
        import calibration_center
        self.run.output_zero=0
        payload=measurement.upstream(self.base)
        receipt=dict(generation=7,crc32=zlib.crc32(self.base),motor_rest_limit_ticks=1,
            errors=dict(motor_errors=0,output_errors=0),sensor_counts=[1,1],sensor_ticks=[90,80],
            pwm_seq=1,pwm_tick=50,recovery_tx=None,reference_tick=100,motor_reference=100,
            achieved_reference=50,accepted_counts=[45,55])
        self.run.pending_stage_start=receipt
        row=dict(tick=14_000_000,motor_tick=13_999_900,output_tick=13_999_800,
            motor_sample_count=4000,output_sample_count=2000,rotor=100,output_raw=50,
            motor_errors=0,output_errors=0,pwm_seq=1,pwm_tick=50)
        seconds=[0.]
        events=[]
        def recovered(guard,tx):
            self.run.ready_profile_tx=tx
            self.run.metrics['post_flash_encoders']=dict(tx=tx,uid=self.uid,node=1,generation=7,
                base_crc32=zlib.crc32(self.base),frames=3,stable_ticks=800_000,warm=16,applied_pwm=0,
                motor_age=100,output_age=200,pwm_seq=1,pwm_tick=50,motor_errors=0,output_errors=0,
                motor_tick=999_900,output_tick=999_800,motor_count=100,output_count=50,
                tick=1_000_000,rotor=100,output_raw=50)
            events.append('staged and recovered')
        def quiet(*unused):
            self.assertIsNotNone(self.staged)
            self.assertFalse(self.previewed,'The two-second preview must not run while waiting for rest')
            self.assertEqual(self.live,self.base)
            self.assertEqual(self.commands,[])
            seconds[0]=2.3  # Five 420ms windows plus their released readbacks.
            events.append('quiet')
            return [row],[50]
        def preview(*args):
            self.assertGreater(seconds[0],2)
            events.append('preview')
            return self.preview_profile(*args)
        def arm(guard,packet,state):
            events.append('ARM')
            self.assertEqual(self.live,payload)
            self.assertEqual(receipt['first_arm']['staged_profile']['live_crc32'],zlib.crc32(payload))
            return self.arm(guard,packet)
        with patch.object(motion.Motion,'wait_after_staging',recovered), \
             patch.object(calibration_center,'stationary_window',side_effect=quiet), \
             patch.object(calibration_center,'after_first_arm'), \
             patch.object(motion.Motion,'_command',arm):
            self.preview.side_effect=preview
            with measurement.using(self.run,payload,'controller'):
                with self.lease():
                    self.assertEqual(self.live,payload)
        self.assertEqual(events,['staged and recovered','quiet','preview','ARM'])
        self.assertEqual(self.live,self.base)
        self.assertEqual(self.commands,[1,5])

    def test_deferred_preview_keeps_committed_baseline_and_rejects_wrong_receipt(self):
        payload=measurement.upstream(self.base)
        self.staged=payload
        self.run.tx=self.run.ready_profile_tx=111
        self.run.staged_payload=payload
        self.run.expected_profile=self.base
        guard=self.lease()
        measurement.activate_staged_start(guard)
        self.preview.assert_not_called()
        self.assertEqual(self.live,self.base)
        self.run.expected_profile=payload
        for receipt in (dict(generation=8,crc32=zlib.crc32(payload)),dict(generation=7,crc32=0)):
            with self.subTest(receipt=receipt),patch.object(measurement.profiles,'preview_candidate',return_value=receipt):
                with self.assertRaisesRegex(ValueError,'expected CRC and generation'):
                    measurement.activate_staged_start(guard)
        self.assertEqual(self.commands,[])
        guard.capture_profile=payload
        self.run.expected_profile=self.base
        measurement.activate_staged_start(guard)
        self.assertEqual(self.live,payload)  # Rotor/loaded capture owns its explicit profile.

    def test_unsettled_first_start_never_activates_preview_or_arms(self):
        self.run.pending_stage_start={"state":"verified"}
        with patch('calibration_center.before_first_arm',side_effect=ValueError('Still moving')):
            with self.assertRaisesRegex(ValueError,'Still moving'), \
                 measurement.using(self.run,measurement.upstream(self.base),'controller'):
                with self.lease():
                    self.fail('The unsettled shaft must not ARM')
        self.preview.assert_not_called()
        self.assertEqual(self.commands,[])
        self.assertEqual(self.live,self.base)
        self.assertIsNone(self.run.tx)

    def test_wrong_effective_flags_release_without_move_and_discard(self):
        self.bad_flags=True
        with self.assertRaisesRegex(ValueError,'features'),measurement.using(self.run,measurement.upstream(self.base),'encoders'):
            with self.lease(): self.fail('MOVE was allowed with the wrong settings')
        self.assertEqual(self.commands,[1,5])
        self.assertTrue(self.run.metrics['measurement_profiles']['encoders'][0]['restored'])
        self.assertEqual(self.live,self.base)
        self.commit.assert_not_called()

    def test_abba_uses_common_masks_and_preserves_installed_and_proposed_gains(self):
        proposal=bytearray(self.base)
        proposal[2:5]=b'\10\14\5'
        poses=[]
        self.run.progress=lambda *_:None
        def capture(label,reverse,preview):
            self.assertFalse(preview)
            with self.lease():
                poses.append((label,reverse,self.live))
            return label
        self.run.recorded_returns=capture
        measurement.compare_controllers(self.run,bytes(proposal))
        self.assertEqual([p[1] for p in poses],[False,False,True,True])
        expected=[self.base,proposal,proposal,self.base]
        for measurement_row,source in zip(poses,expected):
            payload=measurement_row[2]
            self.assertEqual(payload[:6],source[:6])
            self.assertEqual(payload[6:8],bytes((0,1)))
            self.assertEqual(payload[8:],self.base[8:])
        self.assertEqual(self.live,self.base)
        self.commit.assert_not_called()

    def test_final_gains_use_same_readback_rotor_map_on_all_four_legs(self):
        run=self.run
        run.rotor_first=True
        run.progress=lambda *_:None
        proposal=bytearray(self.base)
        proposal[2:5]=bytes((9,1,7))
        observed=[]
        def capture(*_):
            with self.lease():
                observed.append(self.live)
        run.recorded_returns=capture
        measurement.compare_controllers(run,bytes(proposal))
        self.assertEqual([p[2:5] for p in observed],[self.base[2:5],proposal[2:5],proposal[2:5],self.base[2:5]])
        self.assertEqual([p[6] for p in observed],[100]*4)
        self.assertTrue(all(p[8:264]==self.base[8:264] for p in observed))
        self.assertEqual(run.metrics["controller_rotor_map"]["source"],"Current saved profile")
        self.assertEqual(self.live,self.base)
        self.commit.assert_not_called()

    def test_effort_repeat_has_distinct_recordings_and_identical_effective_profiles(self):
        proposal=bytearray(self.base)
        proposal[2:5]=bytes((9,1,7))
        self.run.rotor_first=True
        self.run.progress=Mock()
        self.run.metrics['accepted_return_recordings']={}
        recorded=[]
        def capture(label,reverse,preview):
            with self.lease(): recorded.append((label,reverse,self.live))
            self.run.metrics['accepted_return_recordings'][label]=label+'-attempt-2'
            return label
        self.run.recorded_returns=capture
        measurement.compare_controllers(self.run,bytes(proposal))
        aliases=dict(self.run.metrics['accepted_return_recordings'])
        measurement.compare_controllers(self.run,bytes(proposal),repeat=True)
        self.assertEqual(len({row[0] for row in recorded}),8)
        self.assertEqual([row[1:] for row in recorded[:4]],[row[1:] for row in recorded[4:]])
        self.assertTrue(all(row[0].endswith('-repeat') for row in recorded[4:]))
        self.assertTrue(all(self.run.metrics['accepted_return_recordings'][k]==v for k,v in aliases.items()))
        self.assertEqual(self.live,self.base)
        self.commit.assert_not_called()

    def test_planner_velocity_only_trial_binds_device_and_samples_real_abba_settings(self):
        run=self.run
        run.id="test-run"
        run.rotor_first=True
        run.active.update(planner_velocity=True,max_profile_schema=4,precision_mask=255)
        identity=dict(id=run.node,uid=run.uid,run_id=run.id,build_id="verified-041",board=1,motor=1,output=2,timed=2,clock=6_000_000)
        run.metrics["rotor_firmware_identity"]=identity
        run.progress=Mock()
        phases=[]
        def capture(*_):
            with self.lease():
                phases.append(self.live)
        run.recorded_returns=capture
        with patch.object(measurement,"PLANNER_VELOCITY_BUILDS",{"verified-041"}):
            candidate=measurement.profiles.with_planner_velocity(self.base)
            for key,value in (("build_id","other"),("uid","foreign"),("run_id","old")):
                with patch.dict(identity,{key:value}), self.assertRaisesRegex(ValueError,"verified build"):
                    measurement.compare_controllers(run,candidate)
            with patch.dict(run.active,precision_mask=127), self.assertRaisesRegex(ValueError,"feature readback"):
                measurement.compare_controllers(run,candidate)
            self.assertFalse(phases)
            measurement.compare_controllers(run,candidate)
            self.assertEqual(phases,[self.base,candidate,candidate,self.base])
            self.assertEqual([p[7] for p in phases],[13,141,141,13])
            self.assertEqual(self.live,self.base)
            self.assertEqual(measurement.upstream(candidate)[7],1)
            self.assertEqual(measurement.upstream(candidate,controller=True)[7],129)
            self.assertEqual(measurement.upstream(candidate,controller=True,identified_drive=True)[7],137)

    def test_only_the_newly_identified_transform_can_act_on_the_candidate(self):
        self.run.metrics['drive_compensation']=dict(state='candidate')
        self.run.progress=lambda *_:None
        flags=[]
        def capture(*_):
            with self.lease(): flags.append(self.live[7])
        self.run.recorded_returns=capture
        measurement.compare_controllers(self.run,self.base)
        self.assertEqual(flags,[1,9,9,1])
        self.assertEqual(self.live,self.base)

    def test_native_factory_baseline_is_measured_in_native_and_trial_is_released(self):
        self.base=self.live=bytes((1,0,6,12,5,5))+bytes(258)
        self.run.active['payload_hex']=self.base.hex()
        self.assertEqual(measurement.upstream(self.base),self.base)
        trial=measurement.first_dual_profile(self.base)
        self.assertEqual((trial[:8],trial[264:266]),(bytes((2,1,6,12,5,5,0,1)),bytes((4,2))))
        modes=[]
        self.run.progress=lambda *_:None
        def capture(*_):
            with self.lease():
                modes.append(self.live)
                self.assertEqual(self.run.cap,50)
            self.assertEqual(self.live,self.base)
        self.run.recorded_returns=capture
        measurement.compare_controllers(self.run,trial)
        self.assertEqual(modes,[self.base,trial,trial,self.base])
        self.assertIsNone(self.run.tx)
        self.assertEqual(self.run.cap,100)
        self.commit.assert_not_called()

    def test_native_transition_never_activates_dormant_maps_or_increases_drive_limit(self):
        native=bytearray(self.base)
        native[1]=0
        for limit in (5,40):
            native[5]=limit
            trial=measurement.first_dual_profile(bytes(native))
            self.assertEqual(trial[5:8],bytes((min(limit,12),0,1)))
            self.assertEqual(trial[8:264],native[8:264])
            self.assertEqual(trial[266:],native[266:])

    def test_individual_rotor_cannot_enable_dual_on_a_new_native_profile(self):
        from calibration_workflow import Run
        native=bytes((1,0,6,12,5,12))+bytes(258)
        with patch("rotor_acquisition.acquire") as acquire:
            self.assertEqual(Run.rotor_candidate(self.run,native),native)
        acquire.assert_not_called()
        self.assertIn("Start calibration from Preflight",self.run.metrics["rotor_prerequisite"])
        self.assertNotIn("rotor_coverage",self.run.metrics)

    def test_controller_cannot_promote_an_unmeasured_downstream_change(self):
        proposal=bytearray(self.base)
        proposal[272]+=1
        with self.assertRaisesRegex(ValueError,'only the gains'):
            measurement.compare_controllers(self.run,bytes(proposal))
        self.stage.assert_not_called()

    def test_cancelled_acquisition_discards_its_stage_and_reads_the_original_profile(self):
        with self.assertRaises(motion.Cancelled),measurement.using(self.run,measurement.upstream(self.base),'drive'):
            with self.lease():
                self.run.stop.set()
                raise motion.Cancelled('operator stopped the run')
        self.assertTrue(self.run.metrics['measurement_profiles']['drive'][0]['restored'])
        self.assertEqual((self.live,self.staged,self.run.tx),(self.base,None,None))
        self.commit.assert_not_called()
