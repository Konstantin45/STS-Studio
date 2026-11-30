import io
import struct
import threading
import unittest
import zlib
from types import SimpleNamespace
from unittest.mock import patch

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
        self.run=SimpleNamespace(session=self.session,start_port=self.port,node=1,uid=self.uid,tx=None,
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
        if addr==0xA7: return b'PX\1\0'+struct.pack('<III',zlib.crc32(self.live),0,7)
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
