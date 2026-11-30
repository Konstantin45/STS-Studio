"""Timed DS2 and AS5600 commissioning, including failure and restoration paths."""
import io
import struct
from pathlib import Path
import tempfile
import threading
import unittest
import zlib
from types import SimpleNamespace
from unittest.mock import patch

from test_workflow import Servo, workflow, Trace
import as5600_trial as trial
import encoder_health as health
import measurement_profile


class DiagnosticServo(Servo):
    def __init__(self):
        super().__init__()
        self.base_conf = 0xC01
        self.trial = False
        self.status = 32
        self.writes = []
        self.on_begin = None
        self.boundary = 1000
        self.parity = 0
        self.arrival_offset = 0

    def read(self,port,node,addr,length):
        if addr!=0xAB:
            return super().read(port,node,addr,length)
        assert node==self.node and port is self and length==32
        self.seconds+=.001
        now=round(self.seconds*6e6)&0xffffffff
        raw=round(self.position+84)%4096
        if self.boundary == round(self.position) and not self.torque:
            self.parity ^= 1
            raw=(raw+self.parity)%4096
        conf=self.base_conf | (4 if self.trial else 0)
        return trial.PACKET.pack(b"AS",1,9|2*self.trial,now,now-20,now-12,now-5,raw,raw,conf,self.status,111,2010,0,0)

    def write(self,port,node,addr,data,*,guard_readback=False):
        if addr!=0xAB:
            result=super().write(port,node,addr,data,guard_readback=guard_readback)
            if addr==0xa5 and data[0]==2:
                self.goal+=self.arrival_offset
            return result
        assert data[1:]==bytes.fromhex(self.uid) and len(data)==13
        self.writes.append(data[0])
        self.trial=bool(data[0])
        if self.trial and self.on_begin:
            self.on_begin()


class EncoderTests(unittest.TestCase):
    def setUp(self):
        self.board=DiagnosticServo()
        session=SimpleNamespace(serial=self.board,selected=3,devices={3:{"as5600_diagnostics":True}},
                                closed=threading.Event(),lock=threading.RLock(),trace=Trace(2048))
        self.run=workflow.Run(session,{},3,Servo.uid,"sequence","bare",32)
        self.run.center,self.run.lo,self.run.hi,self.run.cap = 1000,968,1032,120
        self.run.sensor_polarity=1
        self.run.stream=io.StringIO()
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.run.directory=Path(tmp.name)
        for name,mock in (("device.read_registers",self.board.read),("device.send_write",self.board.write),
                          ("calibration_motion.time",self.board)):
            self.enterContext(patch(name,mock))

    def test_matched_gear_ratio_in_both_directions_is_required_before_motor_identification(self):
        from guided_calibration import stage_failure
        # Exact unwrapped motor counts at two well-resolved 16-code reversals.
        for up,down,expected in ((345,345,'ok'),(483,483,'ok'),(207,207,'ok'),(200,345,'warning'),
                                 (180,190,'inconclusive'),(580,590,'inconclusive'),
                                 (180,580,'inconclusive'),(100,345,'inconclusive')):
            with self.subTest(up=up,down=down):
                def pose(native,rotor):
                    return [dict(native=native,rotor=rotor,motor_tick=i*30000,output_tick=i*30000) for i in range(5)]
                sensors={k:dict(name=k,state='ok') for k in ('motor','output')}
                report=dict(sensors=sensors,moves=[])
                health.assess_moves(report,[pose(1000,0),pose(1016,16*4*up),pose(1000,16*4*(up-down))])
                health.summarize(self.run,report)
                self.assertEqual(report['state'],expected)
                # An old archived 'warning' cannot turn an incompatible geometry into a qualified prefix.
                legacy=dict(report,state='warning')
                error=stage_failure('encoders',{'encoder_health':legacy})
                if expected=='inconclusive':
                    self.assertIn('345:1',error)
                    self.assertIn(f'{up:.1f}:1',error)
                else:
                    self.assertIsNone(error)

    def test_unhealthy_field_blocks_first_motor_command(self):
        self.board.status=0x10
        with self.assertRaisesRegex(ValueError,"field check failed"):
            health.measure(self.run)
        self.assertEqual(self.board.log,[])
        self.assertEqual(self.run.metrics["encoder_health"]["sensors"]["output"]["state"],"fault")

    def edge_board(self,position,*,outward=False,post_error=False,known_build=True,effort=None):
        b,run=self.board,self.run
        b.position=b.goal=position
        run.center=4063 if position>2048 else 32
        run.lo,run.hi=run.center-32,run.center+32
        run.output_zero=84
        base=bytes((1,1,9,1,7,12,100,0))+bytes(256)
        crc=zlib.crc32(base)
        run.active=dict(generation=13,crc32=crc,payload_hex=base.hex())
        ident=dict(id=b.node,uid=b.uid,board=1,motor=1,output=2,timed=2,clock=6_000_000)
        run.session.devices[b.node].update(ident,caps=16)
        run.metrics["rotor_firmware_identity"]=dict(ident,build_id="8329aef5be0d28f6b5aa5114cabdb4d3"
                                                    if known_build else "old",run_id=run.id)
        run.progress=lambda *args:None
        self.enterContext(patch("profile_transactions._identity",return_value=(bytes.fromhex(b.uid),{})))
        self.enterContext(patch("profile_transactions._status",return_value=dict(generation=13,crc32=crc,flags=0)))
        self.enterContext(patch("profile_transactions.stage_candidate",side_effect=AssertionError("Unexpected flash")))
        self.enterContext(patch("profile_transactions.commit_candidate",side_effect=AssertionError("Unexpected commit")))
        def read(port,node,address,size):
            if address==0xa7:
                return b"PX\1\0"+struct.pack("<III",crc,0,13)
            if address==0xa0:
                return b"DF\1\0"+base[1:6]+bytes(27)+base[6:7]+bytes(3)
            if address==56:
                return struct.pack("<H",round(b.position))+bytes(size-2)
            if (address,size)==(40,27):
                return bytes([b.torque])+bytes(14)+b"\1"+struct.pack("<H",round(b.position))+bytes(9)
            data=b.read(port,node,address,size)
            if address==0xa5:
                data=data[:28]+struct.pack("<HH",run.lo,run.hi)
            if address==0xa1 and post_error and 5 in b.log:
                data=bytearray(data)
                struct.pack_into("<I",data,16,1)
            if address==0xa1 and b.torque and effort is not None:
                data=bytearray(data)
                struct.pack_into("<h",data,68,60)
            return data
        self.enterContext(patch("device.read_registers",read))
        caps=[]
        def write(port,node,address,packet,**kwargs):
            if packet[0]==1:
                caps.append(packet[-1])
            b.write(port,node,address,packet,**kwargs)
            if packet[0]==2 and outward:
                b.goal=b.origin+(4 if position>2048 else -4)
            if packet[0]==2 and effort=="stalled":
                b.goal=b.origin
        self.enterContext(patch("device.send_write",write))
        def qualify(r,report,rows):
            self.assertTrue(r.measurement_setup["direct_pwm_only"])
            self.assertEqual(r.cap,120)
            self.assertFalse(b.torque)
            self.assertEqual(report["moves"],[])
            self.assertEqual(r.metrics["measurement_profiles"]["encoder_positioning"][0]["restored"],True)
            self.assertGreaterEqual((rows[-1]["tick"]-rows[0]["tick"])/6e6,.4)
            self.actual=rows[-1]
        self.qualify=self.enterContext(patch("encoder_direct.qualify",side_effect=qualify))
        return caps

    def assert_inward_entry(self,position):
        caps=self.edge_board(position)
        health.measure_guided(self.run)
        self.qualify.assert_called_once()
        self.assertEqual(caps,[60])
        self.assertEqual([s for s in self.board.log if s!=4],[1,2,5])
        proof=self.run.metrics["encoder_health"]["positioning"]
        self.assertEqual((proof["state"],proof["direction"],proof["positioning_reserve_counts"]),
                         ("verified",-1 if position>2048 else 1,16))
        self.assertEqual(proof["field_before"]["status"],32)
        self.assertEqual(self.run.metrics["encoder_health"]["sensors"]["output"]["status"],32)
        self.assertTrue(proof["final_frame"]["verified"])
        self.assertEqual(proof["final_motor_ticks"],self.actual["rotor"])
        self.assertGreater(abs(self.actual["native"]-self.run.center),2)
        self.assertGreaterEqual(min(self.actual["native"]-self.run.lo,self.run.hi-self.actual["native"]),9)
        self.assertEqual(self.run.active["generation"],13)
        self.assertIsNone(self.run.tx)

    def test_prepares_released_position_from_native_zero(self):
        self.assert_inward_entry(0)

    def test_prepares_released_position_from_native_maximum(self):
        self.assert_inward_entry(4095)

    def test_d98f_upper_edge_seven_counts_before_first_pwm(self):
        # Archive d98f62f7: allowed [4031,4095], center 4063, AS raw 76/77
        # with saved zero 85 = 4087/4088; worst remaining travel 7.
        self.assert_inward_entry(4088)

    def test_eight_passive_counts_make_room_for_one_code_at_next_arm(self):
        self.assert_inward_entry(4087)

    def test_nine_passive_counts_are_enough_without_positioning(self):
        self.edge_board(4086)
        health.measure_guided(self.run)
        self.assertEqual(self.board.log,[])
        self.qualify.assert_called_once()

    def test_normal_direct_measurement_uses_only_new_baseline_and_signed_pulses(self):
        import encoder_direct
        original=encoder_direct.qualify
        self.edge_board(4088)
        self.qualify.side_effect=original
        health.measure_guided(self.run)
        report=self.run.metrics["encoder_health"]
        self.assertEqual(report["state"],"ok")
        self.assertEqual(len(report["moves"]),2)
        self.assertEqual({r["direction"] for r in report["moves"]},{-1,1})
        self.assertEqual(report["pulses"][0]["start_frame"]["released"]["rotor"],report["positioning"]["final_motor_ticks"])
        self.assertEqual(self.board.log.count(2),1)
        self.assertGreaterEqual(self.board.log.count(3),2)
        self.assertEqual(self.run.metrics["direct_encoder_epoch"]["generation"],13)

    def test_direct_encoder_repeats_whole_experiment_after_completed_pulse_sensor_error(self):
        self.direct_encoder_retry(1)

    def test_direct_encoder_rejects_new_error_after_verified_recovery_before_retry_rest(self):
        self.direct_encoder_retry(2)

    def direct_encoder_retry(self,after_recovery):
        import device
        import drive_range
        import encoder_direct
        from acquisition_recovery import AcquisitionInterrupted
        from calibration_attempts import AcquisitionIncomplete
        original=encoder_direct.qualify
        self.edge_board(4086)
        self.qualify.side_effect=original
        self.run.progress=lambda *args,**kwargs:None
        read=device.read_registers
        pulse=drive_range.released_pulse
        counter=0
        def sensor(port,node,address,size):
            data=read(port,node,address,size)
            if address==0xA1 and counter:
                data=bytearray(data);struct.pack_into('<I',data,16,counter)
            return data
        def record(*args,**kwargs):
            nonlocal counter
            result=pulse(*args,**kwargs)
            if not counter:
                counter=1
                result[0].sample('encoder-health-interrupted-release','',0)
            return result
        def recover(run,error,*args,**kwargs):
            nonlocal counter
            self.assertIsInstance(error,AcquisitionInterrupted)
            self.assertEqual(error.release_proof[10],4)
            self.assertIn(error.release_proof[11],(1,2))
            self.assertEqual(self.board.torque,0)
            self.assertNotIn('direct_encoder_epoch',run.metrics)
            self.assertEqual(error.after['motor_errors'],1)
            counter=after_recovery
            return {'id':'new-direct-epoch','verified':True,'errors':{'motor_errors':1,'output_errors':0}}
        with patch('device.read_registers',sensor),patch.object(drive_range,'released_pulse',record), \
                patch.object(health,'_recover_experiment',side_effect=recover) as recovery:
            if after_recovery==1:
                health.measure_guided(self.run)
            else:
                with self.assertRaisesRegex(AcquisitionIncomplete,'after the verified recovery'):
                    health.measure_guided(self.run)
        recovery.assert_called_once()
        self.assertFalse(hasattr(self.run,'acquisition_experiment_epoch'))
        if after_recovery!=1:
            self.assertNotIn('direct_encoder_epoch',self.run.metrics)
            attempts=self.run.metrics['acquisition_experiments']['encoders']
            self.assertEqual([a['state'] for a in attempts],['incomplete','incomplete'])
            self.assertEqual(self.qualify.call_count,1)
            self.assertEqual(self.board.torque,0)
            return
        self.assertEqual(self.qualify.call_count,2)
        attempts=self.run.metrics['acquisition_experiments']['encoders']
        self.assertEqual([a['report']['state'] for a in attempts],['inconclusive','ok'])
        self.assertEqual(len(attempts[0]['report']['moves']),0)
        self.assertEqual(len(attempts[1]['report']['moves']),2)
        self.assertEqual(self.run.metrics['direct_encoder_epoch']['errors']['motor_errors'],1)

    def test_old_build_inside_usable_area_needs_no_positioning(self):
        caps=self.edge_board(33,known_build=False)
        health.measure_guided(self.run)
        self.assertEqual(caps,[])
        self.qualify.assert_called_once()

    def test_old_build_at_edge_gets_no_motion(self):
        caps=self.edge_board(4088,known_build=False)
        with self.assertRaisesRegex(ValueError,"low-speed"):
            health.measure_guided(self.run)
        self.assertEqual(caps,[])
        self.qualify.assert_not_called()

    def test_edge_bad_magnet_blocks_positioning(self):
        caps=self.edge_board(4088)
        self.board.status=0x10
        with self.assertRaisesRegex(ValueError,"field check"):
            health.measure_guided(self.run)
        self.assertEqual(caps,[])
        self.qualify.assert_not_called()

    def test_edge_outward_motion_aborts_and_releases_without_measuring(self):
        self.edge_board(4088,outward=True)
        with self.assertRaisesRegex(ValueError,"outward"):
            health.measure_guided(self.run)
        self.qualify.assert_not_called()
        self.assertEqual((self.board.log[-1],self.board.torque,self.run.cap),(5,0,120))
        self.assertEqual(self.run.metrics["encoder_health"]["positioning"]["state"],"failed")

    def test_edge_post_stop_acquisition_error_aborts_without_measuring(self):
        from acquisition_recovery import AcquisitionInterrupted,one_error
        self.edge_board(4088,post_error=True)
        # The attempt must fail before the outer whole-experiment retry barrier.
        with self.assertRaises(AcquisitionInterrupted) as caught:
            health._measure_guided_attempt(self.run)
        self.assertEqual(caught.exception.kind,'counter_changed')
        self.assertTrue(one_error(caught.exception.before,caught.exception.after))
        self.assertIsNotNone(caught.exception.release_proof)
        self.qualify.assert_not_called()
        self.assertEqual((self.board.log[-1],self.board.torque,self.run.cap),(5,0,120))

    def test_sustained_ceiling_with_both_shafts_moving_inward_can_reach_entry(self):
        self.edge_board(4095,effort="moving")
        health.measure_guided(self.run)
        self.qualify.assert_called_once()
        self.assertEqual(self.run.metrics["encoder_health"]["positioning"]["peak_pwm"],60)

    def test_sustained_ceiling_without_inward_progress_aborts_and_releases(self):
        self.edge_board(4088,effort="stalled")
        with self.assertRaisesRegex(ValueError,"without resolved inward progress"):
            health.measure_guided(self.run)
        self.qualify.assert_not_called()
        self.assertEqual((self.board.log[-1],self.board.torque,self.run.cap),(5,0,120))

    def test_d98f_released_handoff_compares_raw_output_across_native_origins(self):
        import encoder_positioning as entry
        # d98f first released DS2 clock, native/AS pair, MT and edge. A second
        # R56 acquisition can legally anchor the very same 4087/4088 AS band
        # one count lower. Captures here use representative 4 ms spacing.
        run=SimpleNamespace(output_zero=85,lo=4031,hi=4095)
        def sample(i,bias):
            phase=76+i%2
            return dict(tick=2439261147+24000*i,motor_tick=2439259088+24000*i,output_tick=2439259964+24000*i,
                        rotor=515404,motor_raw=7500,output_raw=phase,native=(phase-85)%4096+bias,pwm_tick=1466661480,
                        pwm_seq=548666,applied_pwm=0,motor_errors=3,output_errors=0,
                        motor_sample_count=15128340+8*i,output_sample_count=7564547+4*i)
        tail=[sample(i,0) for i in range(25)]
        quiet=[sample(i,-1) for i in range(25,55)]
        self.assertEqual(entry.observed_band(run,tail),[4087,4088])
        self.assertEqual(entry.observed_band(run,quiet),[4086,4088])
        entry.quiet_handoff(run,tail,quiet,1)
        shifted=[dict(r,output_raw=r["output_raw"]+2,native=r["native"]+2) for r in quiet]
        with self.assertRaisesRegex(ValueError,"changed position"):
            entry.quiet_handoff(run,tail,shifted,1)

    def center_board(self,position):
        import json
        self.edge_board(position)
        r=self.run
        r.args.update(center_bare_shaft=True)
        r.native_limits=(0,4095)
        r.guide=SimpleNamespace(deadline=None)
        (r.directory/"experiment.json").write_text(json.dumps(dict(low=r.lo,center=r.center,high=r.hi)))
        return r

    def test_each_segment_to_midpoint_is_bounded_and_released_on_both_sides(self):
        import calibration_center as center
        r=self.center_board(4088)
        proof=center.prepare_stage(r,"encoders")
        self.assertEqual(proof["state"],"verified")
        self.assertEqual(proof["initial_counts"],4088)
        self.assertEqual(proof["requested_center"],2048)
        self.assertLessEqual(abs(proof["achieved_reference"]-2048),23)
        self.assertGreater(abs(proof["achieved_reference"]-2048),2)
        self.assertEqual((r.lo,r.center,r.hi),(2016,2048,2080))
        self.assertGreater(len(proof["legs"]),8)
        for leg in proof["legs"]:
            self.assertLessEqual(leg["approved_counts"][1]-leg["approved_counts"][0],256)
            self.assertEqual(leg["state"],"released")
            self.assertGreaterEqual(leg["rest_windows"][-1]["output_ms"],400)
            self.assertGreaterEqual(leg["rest_windows"][-1]["motor_ms"],400)
            self.assertEqual(leg["pwm_ceiling"],60)
        self.assertEqual(self.board.log.count(2),self.board.log.count(5))
        self.assertNotIn(3,self.board.log)
        before=list(self.board.log)
        repeat=center.prepare_stage(r,"encoders")
        self.assertEqual(repeat["legs"],[])
        self.assertEqual(self.board.log,before)
        self.assertGreater(repeat["reference_tick"],proof["reference_tick"])

    def test_center_uses_native_midpoint_with_ranged_measurement_on_a_return_test(self):
        import calibration_center as center
        r=self.center_board(1010)
        r.native_limits=(1000,1101)
        r.radius=12
        r.args["radius_counts"]=12
        self.assertTrue(center.requested(r))
        self.assertEqual(center.measurement_arc(r),(1039,1051,1063))
        proof=center.prepare_stage(r,"returns")
        self.assertEqual(proof["requested_center"],1051)
        self.assertLessEqual(abs(proof["achieved_reference"]-1051),3)
        self.assertTrue(all(1000<=leg["approved_counts"][0]<=leg["approved_counts"][1]<=1101 for leg in proof["legs"]))

    def test_center_preserves_legacy_local_and_archive_geometry(self):
        import calibration_center as center
        r=self.center_board(4088)
        for args,fixture in (({},'bare'),({'full_turn_output':True,'radius_counts':32},'bare'),
                ({'full_turn_output':True,'resume_drive_run':'parent'},'bare'),
                ({'center_bare_shaft':True},'mounted'),({'center_bare_shaft':True,'loaded_output':True},'bare')):
            r.args,r.fixture=args,fixture
            self.assertFalse(center.requested(r))
            center.prepare_stage(r,"range")
        self.assertEqual(self.board.log,[])

    def test_common_center_waits_for_both_axes_and_rejects_slow_coast(self):
        import calibration_center as center
        r=self.center_board(2048)
        original=r.arm
        # Constant AS cannot hide very slow MT motion within any 80 ms
        # tail. This exceeds the one-tick noise bound over a full 400 ms.
        def arm():
            guard=original()
            old=guard.record
            def record(*a,**k):
                row=old(*a,**k)
                row["rotor"]+=int(row["tick"]//300_000)
                row["motor_raw"]=row["rotor"]%16384
                return row
            guard.record=record
            return guard
        with patch.object(r,"arm",side_effect=arm),self.assertRaisesRegex(ValueError,"400 ms"):
            center.prepare_stage(r,"range")
        self.assertEqual(self.board.log,[])
        self.assertEqual(r.metrics["stage_preparation"]["range"][0]["state"],"failed")

    def test_midpoint_handoff_to_first_direct_arm_includes_fresh_400_ms_and_shared_frame(self):
        import calibration_center as center
        import encoder_direct
        qualify=encoder_direct.qualify
        run=self.center_board(4088)
        self.qualify.side_effect=qualify
        proof=center.prepare_stage(run,"encoders")
        health.measure_guided(run)
        frame=proof["first_arm"]
        self.assertEqual(frame["state"],"verified")
        self.assertGreater(frame["arm_tick"],frame["rest_windows"][-1]["end_tick"])
        self.assertGreater(frame["zero_tick"],frame["arm_tick"])
        self.assertGreaterEqual(frame["rest_windows"][-1]["motor_ms"],400)
        self.assertEqual(run.metrics["encoder_health"]["state"],"ok")
        self.assertEqual(len(run.metrics["encoder_health"]["moves"]),2)
        self.assertIsNone(run.pending_stage_start)

    def test_changed_pose_before_first_measurement_cannot_start_a_new_lease(self):
        import calibration_center as center
        run=self.center_board(2048)
        proof=center.prepare_stage(run,"range")
        self.board.position+=3
        before=list(self.board.log)
        with self.assertRaisesRegex(ValueError,"changed before the first motion"),run.arm():
            self.fail("motion cannot start from a changed reference")
        self.assertEqual(before,self.board.log)
        self.assertEqual(proof["first_arm"]["state"],"failed")

    def test_interval_begins_after_stop_and_accepts_small_coast_before_settling(self):
        import calibration_center as center
        r=self.center_board(2048)
        base=int(self.board.seconds*6e6)
        r.lo,r.center,r.hi=2016,2048,2080
        self.board.position+=2
        arrival=dict(released_stop=dict(stop_tick=base),motor_ticks=2048*1380,output_raw=(2048+84)%4096)
        proof={}
        rows,_=center.stationary_window(r,"coast",proof,1,arrival=arrival)
        self.assertGreater(rows[0]["motor_tick"],base)
        self.assertGreaterEqual(proof["rest_windows"][-1]["output_ms"],400)
        arrival["released_stop"]["stop_tick"]=rows[-1]["tick"]+6_000_000
        with self.assertRaisesRegex(ValueError,"predate"):
            center.stationary_window(r,"bad",{},1,arrival=arrival)

    def test_slow_register_read_waits_for_a_whole_new_quiet_window(self):
        import calibration_center as center
        import drive_range
        r=self.center_board(2048)
        r.lo,r.hi=2016,2080
        detail={}
        check=drive_range.confirm_quiet_frame
        calls=[]
        def readback(*args,**kwargs):
            calls.append(args[2]["tick"])
            if len(calls)==1:
                raise drive_range.SparseRegisterRead("DS2 bracket took 58 ms")
            return check(*args,**kwargs)
        with patch.object(drive_range,"confirm_quiet_frame",side_effect=readback):
            center.stationary_window(r,"slow",detail,1)
        first,second=detail["rest_windows"]
        self.assertEqual(first["readback_gap"],"DS2 bracket took 58 ms")
        self.assertGreater(second["start_tick"],first["end_tick"])
        self.assertGreaterEqual(second["motor_ms"],400)
        self.assertTrue(second["verified"])
        self.assertEqual(self.board.log,[])
        with patch.object(drive_range,"confirm_quiet_frame",side_effect=drive_range.RangeRejected("encoder errors")) as operation:
            with self.assertRaisesRegex(drive_range.RangeRejected,"encoder errors"):
                center.stationary_window(r,"fault",{},1)
        self.assertEqual(operation.call_count,1)

    def test_first_arm_rejects_old_sensor_frames_reordered_guard_and_wrong_travel(self):
        import calibration_center as center
        from unittest.mock import Mock
        r=self.center_board(2048)
        r.lo,r.hi=2016,2080
        r.measurement_setup={"label":"range"}
        last=dict(native=2048,output_raw=2132,rotor=1380,motor_raw=1380,tick=10_000,
                  motor_tick=9000,output_tick=9000,motor_sample_count=7,output_sample_count=8,
                  motor_errors=0,output_errors=1,applied_pwm=0,pwm_tick=140,pwm_seq=4)
        fresh=dict(last,tick=30_000,motor_tick=23_000,output_tick=25_000,motor_sample_count=10,output_sample_count=11)
        for issue in ("motor stale","output stale","guard after snapshot","wrong bounds","ok"):
            with self.subTest(issue=issue):
                zero=dict(fresh)
                if issue.endswith("stale"):
                    for suffix in ("tick","sample_count"):
                        k=issue.split()[0]+"_"+suffix
                        zero[k]=last[k]
                ack=bytes(28)+struct.pack("<HH",2015 if issue=="wrong bounds" else r.lo,r.hi)
                guard=SimpleNamespace(run=r,token=42,origin=2048,raw_origin=2132,last_guard_ack=(ack,),
                    arm_status_tick=31_000 if issue=="guard after snapshot" else 18_000,sample=Mock(return_value=zero))
                receipt=dict(first_arm={},motor_rest_limit_ticks=1,accepted_counts=[2025,2071])
                if issue=="ok":
                    center.after_first_arm(guard,receipt,[last])
                    self.assertEqual(receipt["first_arm"]["state"],"verified")
                else:
                    with self.assertRaises(ValueError):
                        center.after_first_arm(guard,receipt,[last])
                    self.assertEqual(receipt["first_arm"]["state"],"failed")

    def test_staged_measurement_requires_own_recovered_counter_epoch_before_first_arm(self):
        import calibration_center as center
        r=self.center_board(2048)
        proof=center.prepare_stage(r,"range")
        r.ready_profile_tx=r.tx=119
        r.measurement_setup=dict(generation=proof["generation"],base_crc32=proof["crc32"],record={"encoder_recovery_tx":119})
        # Flash can add I2C errors. Both acquisition clocks continue within the
        # same boot and a torque-off transaction leaves the actual PWM edge intact.
        recovered=r.metrics["post_flash_encoders"]=dict(tx=119,tick=proof["reference_tick"]+900_000,motor_errors=1,output_errors=2,
            warm=20,frames=5,stable_ticks=790_000,applied_pwm=0,rotor=proof["motor_reference"],
            output_raw=(proof["achieved_reference"]+84)%4096,motor_age=1200,output_age=2400,
            motor_tick=proof["reference_tick"]+898800,output_tick=proof["reference_tick"]+897600,
            motor_count=proof["sensor_counts"][0]+290,output_count=proof["sensor_counts"][1]+145,
            pwm_seq=proof["pwm_seq"],pwm_tick=proof["pwm_tick"])
        row=dict(tick=recovered["tick"]+100000,motor_tick=recovered["motor_tick"]+100000,output_tick=recovered["output_tick"]+100000,
                 motor_sample_count=recovered["motor_count"]+32,output_sample_count=recovered["output_count"]+16,
                 rotor=proof["motor_reference"],output_raw=recovered["output_raw"],motor_errors=1,output_errors=2,
                 pwm_seq=proof["pwm_seq"],pwm_tick=proof["pwm_tick"])
        guard=SimpleNamespace(run=r)
        with patch.object(center,"stationary_window",return_value=([row],[2048])), \
             patch.object(measurement_profile,"activate_staged_start"), \
             patch.object(measurement_profile,"verify_staged_start",return_value=({"tx":119},None)):
            center.before_first_arm(guard,proof)
            self.assertEqual(proof["first_arm"]["recovery_tx"],119)
            for key in ("pwm_seq","pwm_tick","motor_count","output_tick","motor_age"):
                bad={"pwm_seq":row["pwm_seq"]+2,"pwm_tick":row["tick"],"motor_count":proof["sensor_counts"][0],
                     "output_tick":proof["sensor_ticks"][1],"motor_age":12000}
                with self.subTest(key=key),patch.dict(recovered,{key:bad[key]}),self.assertRaisesRegex(ValueError,"verified profile transaction"):
                    center.before_first_arm(guard,proof)
            r.measurement_setup["record"]["encoder_recovery_tx"]=120
            with self.assertRaisesRegex(ValueError,"verified profile transaction"):
                center.before_first_arm(guard,proof)

    def test_preparation_progress_never_advances_the_measurement_fraction(self):
        import calibration_center as center
        r=self.center_board(4088)
        r.view["progress"]=0
        center.prepare_stage(r,"range")
        self.assertEqual(r.view["progress"],0)
        self.assertIn("stage_preparation",r.view["metrics"])
        self.assertIn("settled",r.view["message"])

    def test_stationary_proof_survives_a_subsequent_direct_pulse_failure(self):
        with patch("encoder_direct.supported",return_value=True), \
             patch("encoder_direct.qualify",side_effect=ValueError("travel budget")), \
             self.assertRaisesRegex(ValueError,"travel budget"):
            health.measure(self.run)
        for sensor in self.run.metrics["encoder_health"]["sensors"].values():
            self.assertEqual(sensor["rest_check"]["state"],"ok")
            self.assertEqual(sensor["state"],"inconclusive")
            self.assertNotEqual(sensor["rest_check"]["reason"],sensor["reason"])

    def test_moving_released_shaft_blocks_before_the_first_arm(self):
        def drifting(port,node,addr,length):
            data=self.board.read(port,node,addr,length)
            if addr!=0xa1:
                return data
            raw=bytearray(data)
            rotor=round(self.board.seconds*900)
            struct.pack_into("<iH",raw,44,rotor,rotor%16384)
            return bytes(raw)
        with patch("device.read_registers",drifting),self.assertRaisesRegex(ValueError,"acquisition"):
            health.measure(self.run)
        self.assertEqual(self.board.log,[])
        self.assertIn("quiet reference",self.run.metrics["encoder_health"]["sensors"]["motor"]["reason"])

    def test_full_old_and_trial_modes_use_repeatable_windows_and_restore(self):
        health.measure(self.run)
        self.assertEqual(self.run.metrics["encoder_health"]["state"],"ok")
        trial.measure(self.run)
        report=self.run.metrics["as5600"]
        self.assertEqual(len(report["runs"]),12)
        self.assertEqual(report["state"],"retained",report)
        self.assertEqual((self.board.trial,self.board.torque,report["active_conf"]),(False,0,self.board.base_conf))
        self.assertNotIn("as5600_live",self.run.view)
        self.assertIn("as5600-trial-2-negative",(self.run.directory/"as5600-samples.csv").read_text())

    def test_interrupted_hyst_restores_conf_then_repeats_all_four_blocks(self):
        self.hyst_retry(False)

    def test_hyst_rejects_new_error_after_verified_recovery_in_passive_probe(self):
        self.hyst_retry(True)

    def hyst_retry(self,second_error):
        import device
        from acquisition_recovery import AcquisitionInterrupted
        from calibration_attempts import AcquisitionIncomplete
        health.measure(self.run)
        self.run.active={'payload_hex':(bytes((4,1,6,24,5,12,0,1))+bytes(438)).hex()}
        capture=trial.Recorder.capture
        interrupted=False
        counter=0
        read=device.read_registers
        def sensor(port,node,address,size):
            data=read(port,node,address,size)
            if address==0xA1 and counter:
                data=bytearray(data);struct.pack_into('<I',data,16,counter)
            return data
        def record(recorder,row):
            nonlocal interrupted
            capture(recorder,row)
            if recorder.segment=='as5600-trial-1-approach' and not interrupted:
                interrupted=True
                raise AcquisitionInterrupted('one sensor error',kind='counter_changed',before={},after={},context={})
        def recover(*args,**kwargs):
            nonlocal counter
            self.assertFalse(self.board.trial)
            self.assertEqual(self.board.torque,0)
            self.assertEqual(trial.Diagnostic(self.run).wait()['conf'],self.board.base_conf)
            counter=1 if second_error else 0
            return {'id':'fresh-restored-epoch','verified':True,'errors':{'motor_errors':0,'output_errors':0}}
        with patch('device.read_registers',sensor),patch.object(trial.Recorder,'capture',record), \
                patch('acquisition_experiments.recover',side_effect=recover) as recovery:
            if not second_error:
                trial.measure(self.run)
            else:
                with self.assertRaisesRegex(AcquisitionIncomplete,'after the verified recovery'):
                    trial.measure(self.run)
        recovery.assert_called_once()
        attempts=self.run.metrics['acquisition_experiments']['output_filter']
        self.assertFalse(hasattr(self.run,'acquisition_experiment_epoch'))
        if second_error:
            self.assertEqual([a['state'] for a in attempts],['incomplete','incomplete'])
            self.assertEqual(len(self.run.metrics['as5600']['runs']),0)
            self.assertEqual(self.run.metrics['as5600']['state'],'interrupted')
            self.assertEqual((self.board.trial,self.board.torque),(False,0))
            return
        self.assertEqual([len(a['report']['runs']) for a in attempts],[4,12])
        self.assertEqual([a['report']['state'] for a in attempts],['interrupted','retained'])
        self.assertEqual(attempts[0]['restored_conf'],self.board.base_conf)
        self.assertTrue((self.run.directory/'as5600-samples-attempt-1.csv').exists())
        current=(self.run.directory/'as5600-samples.csv').read_text()
        self.assertIn('as5600-baseline-1-rest',current)
        self.assertIn('as5600-baseline-2-negative',current)
        self.assertEqual((self.board.trial,self.board.torque),(False,0))

    def test_hyst_retry_checks_original_conf_again_before_any_motion(self):
        with patch.object(trial,'EncoderMotion') as motion:
            with self.assertRaisesRegex(ValueError,'configuration changed'):
                trial._measure_attempt(self.run,expected_conf=self.board.base_conf+4)
        motion.assert_not_called()

    def test_stable_three_count_offset_passes_using_two_measured_reversals(self):
        self.board.arrival_offset=3
        health.measure(self.run)
        report=self.run.metrics["encoder_health"]
        self.assertEqual(report["state"],"ok")
        self.assertEqual([p["target_error_counts"] for p in report["positions"]],[3]*4)
        self.assertEqual(self.board.log.count(5),4)
        for pose in report["positions"]:
            self.assertGreaterEqual(pose["released_stop"]["window_ms"],150)
            self.assertEqual(pose["stopped_native"],pose["goal"]+3)
        self.assertEqual([p["output_counts"] for p in report["moves"]],[16,-16])

    def check_staged_counters(self,inject=None):
        # Real recovery waits for fresh DS2/A0 samples after one simulated flash error.
        # A5, the four measured arrivals, and all torque releases use the real host path.
        base=bytes((1,1,6,12,5,12,100,0))+bytes(256)
        self.run.active=dict(generation=7,payload_hex=base.hex())
        payload=measurement_profile.upstream(base)
        tx=2105597868
        motor_errors=0
        status=dict(flags=3,stage_tx=tx,generation=7,crc32=zlib.crc32(base))
        def flash(*_):
            nonlocal motor_errors
            self.assertEqual(self.board.torque,0)
            motor_errors+=1
            return tx
        def read(port,node,addr,length):
            if addr==56 and length==8:
                return bytes((232,3,0,0,0,0,120,29))
            if addr==0xa0 and length==32:
                return b"DF\1"+bytes(7)+bytes([16])+bytes(21)
            data=self.board.read(port,node,addr,length)
            if addr==0xa1:
                late=(inject=="before rest" and "post_flash_encoders" in self.run.metrics
                      or inject=="second leg" and self.board.log.count(1)>=2)
                raw=bytearray(data)
                struct.pack_into("<I",raw,16,motor_errors+int(late))
                return bytes(raw)
            return data
        self.enterContext(patch("device.read_registers",read))
        self.enterContext(patch.object(measurement_profile,"_released"))
        self.enterContext(patch.object(measurement_profile,"_verify_live"))
        self.enterContext(patch("profile_transactions._identity",return_value=(bytes.fromhex(self.run.uid),{})))
        self.enterContext(patch("profile_transactions._status",return_value=status))
        self.enterContext(patch("profile_transactions.preview_candidate",
                                return_value=dict(generation=7,crc32=zlib.crc32(payload))))
        stage=self.enterContext(patch("profile_transactions.stage_candidate",side_effect=flash))
        discard=self.enterContext(patch("profile_transactions.discard_candidate"))
        with measurement_profile.using(self.run,payload,"encoders"):
            if inject:
                with self.assertRaisesRegex(ValueError,"acquisition|Encoder acquisition"):
                    health.measure(self.run)
            else:
                health.measure(self.run)
        stage.assert_called_once()
        discard.assert_called_once_with(self.board,3,tx,self.run.uid)
        self.assertEqual(self.board.torque,0)
        recovery=self.run.metrics["post_flash_encoders"]
        self.assertEqual((recovery["tx"],recovery["motor_errors"],recovery["output_errors"]),(tx,1,0))
        return self.run.metrics["encoder_health"]

    def test_stationary_reference_begins_after_single_verified_flash_recovery(self):
        report=self.check_staged_counters()
        self.assertEqual((report["state"],report["sensors"]["motor"]["baseline_errors"]),("ok",1))
        self.assertEqual(self.board.log.count(2),4)

    def test_error_after_flash_recovery_blocks_before_first_motion(self):
        report=self.check_staged_counters("before rest")
        self.assertEqual(report["sensors"]["motor"]["state"],"fault")
        self.assertEqual(self.board.log,[])

    def test_error_between_released_legs_blocks_before_next_motion(self):
        self.check_staged_counters("second leg")
        self.assertEqual(self.board.log.count(2),1)

    def test_motion_requires_stationary_fresh_positions_without_saturation(self):
        guard=health.EncoderMotion(self.run,self.run.stream)
        base=[dict(tick=i*60_000,motor_tick=i*60_000,output_tick=i*60_000,native=1003,
                   rotor=13000+i,applied_pwm=20) for i in range(21)]
        self.assertTrue(guard.settled(base,1000))
        for field,value in (("motor_tick",lambda i:0),("rotor",lambda i:13000+100*i),
                            ("native",lambda i:1000+i//3),("applied_pwm",lambda i:120)):
            with self.subTest(field=field):
                rows=[dict(row,**{field:value(i)}) for i,row in enumerate(base)]
                self.assertFalse(guard.settled(rows,1000))

    def test_alternating_drive_at_the_limit_is_reported_even_at_a_steady_output(self):
        guard=health.EncoderMotion(self.run,self.run.stream)
        rows=[dict(tick=i*24_000,motor_tick=i*24_000,output_tick=i*24_000,native=1629,
                   rotor=6800+i%4*180,applied_pwm=-120 if i%4==0 else 93) for i in range(46)]
        self.assertFalse(guard.settled(rows,1627))
        self.assertEqual(guard.endpoint["signed_pwm_range"],[-120,93])
        self.assertEqual(guard.endpoint["at_ceiling_samples"],12)
        self.assertIn("12/46",guard.settle_failure)

    def test_stuck_motor_signal_and_coast_after_stop_abort_the_encoder_check(self):
        for case in ("stuck","coast"):
            with self.subTest(case=case):
                self.board.goal=self.board.position=1000
                self.board.state=self.board.torque=0
                self.board.log.clear()
                def broken(port,node,addr,length):
                    data=self.board.read(port,node,addr,length)
                    if addr==0xa1 and (case=="stuck" or self.board.state==4):
                        raw=bytearray(data)
                        rotor=0 if case=="stuck" else round(self.board.position*1380)+3000
                        struct.pack_into("<iH",raw,44,rotor,rotor%16384)
                        return bytes(raw)
                    return data
                with patch("device.read_registers",broken),self.assertRaisesRegex(ValueError,"signed reversal|coasted"):
                    health.measure(self.run)
                self.assertEqual(self.board.torque,0)
                self.assertLess(self.board.log.count(2),4)

    def test_already_active_hysteresis_confirms_setting_without_a_comparison(self):
        self.board.base_conf|=4
        trial.measure(self.run)
        report=self.run.metrics["as5600"]
        self.assertEqual((report["state"],report["runs"],self.board.writes,self.board.log),("verified",[],[],[]))

    def test_hysteresis_compares_both_settings_at_the_achieved_noisy_pose(self):
        self.board.arrival_offset=3
        self.board.boundary=1002
        trial.measure(self.run)
        report=self.run.metrics["as5600"]
        self.assertEqual((report["target_count"],len(report["runs"]),report["state"]),(999,12,"retained"))
        self.assertTrue(all(row["usable"] for row in report["runs"]))
        self.assertEqual((self.board.torque,self.board.trial),(0,False))

    def test_stop_during_ambiguous_begin_restores_configuration(self):
        self.board.on_begin=self.run.stop.set
        with self.assertRaises(workflow.Cancelled):
            trial.measure(self.run)
        self.assertEqual(self.board.writes[-2:],[1,0])
        self.assertEqual(self.run.metrics["as5600"]["state"],"interrupted")
        self.assertFalse(self.board.trial)

    def test_bounded_pose_search_is_independent_and_never_writes_for_a_quiet_axis(self):
        self.board.boundary=None
        trial.measure(self.run)
        r=self.run.metrics["as5600"]
        self.assertEqual([p["target_count"] for p in r["probes"]],[1000,999,1001,998,1002])
        self.assertEqual((self.board.writes,r["runs"],r["state"]),([],[],"inconclusive"))
        self.assertEqual(round(self.board.position),1000)

    def test_selects_slight_offset_and_returns_to_nominal_center(self):
        self.board.boundary=999
        trial.measure(self.run)
        r=self.run.metrics["as5600"]
        self.assertEqual((r["target_count"],len(r["runs"])),(999,12))
        self.assertNotIn(r["probes"][-1]["id"],[item["id"] for item in r["runs"]])
        self.assertEqual(round(self.board.position),1000)

    def test_single_count_and_clock_wrap_do_not_flag_faults(self):
        rows=[dict(tick=(2**32-120000+n*120000)%2**32,output_tick=(2**32-120000+n*120000)%2**32,
                   output_errors=3,output_raw=(4095+n%2)%4096) for n in range(17)]
        s=health.stationary(rows,"output")
        self.assertEqual((s["state"],s["stationary_span_counts"]),("ok",1))
        rows[-1]["output_errors"]+=1
        self.assertEqual(health.stationary(rows,"output")["state"],"fault")

    def test_reversed_ab_native_sign_with_angle_and_clock_wrap(self):
        rows=[]
        for i in range(60):
            step=min(i//4,6)
            t=(2**32-50000+60000*i)%2**32
            rows.append(dict(tick=t,angle_tick=t,motor_tick=t,raw=(1-step)%4096,angle=(1-step)%4096,
                             rotor=1380*step,status=0x20,native=1000+step,native_tick=t,goal=1006))
        self.assertTrue(trial.summary(rows,"trial","reverse",1,1,"reverse",-1)["usable"])
        self.assertFalse(trial.summary(rows,"trial","reverse",1,1,"reverse",1)["usable"])

    def test_angle_only_improvement_cannot_qualify(self):
        runs=[]
        for mode in ("baseline","trial"):
            for repeat in (1,2):
                runs.append(dict(mode=mode,kind="rest",direction=0,repeat=repeat,usable=True,
                                 raw_center_counts=4095,rotor_center_counts=100000,raw_rms_counts=.4,
                                 raw_rate_hz=180,angle_rate_hz=175,angle_rms_counts=.4 if mode=="baseline" else 0))
                for sign in (-1,1):
                    runs.append(dict(mode=mode,kind="reverse",direction=sign,repeat=repeat,usable=True,
                                     settled_error_counts=0,lag_raw_earliest_ms=0,lag_raw_latest_ms=5,
                                     lag_angle_earliest_ms=0,lag_angle_latest_ms=5))
        self.assertEqual(trial.decision(runs)[0],"retained")
        for r in runs:
            if r["mode"]=="trial" and r["kind"]=="rest":
                r["raw_rms_counts"]=.1
        self.assertEqual(trial.decision(runs)[0],"qualified")
        runs[-1]["lag_raw_latest_ms"]=20
        self.assertEqual(trial.decision(runs)[0],"retained")

    def test_qualified_setting_merges_into_active_profile_and_verifies_live_conf(self):
        before=bytes([1,1,6,12,5,12,75,0])+bytes(256)
        self.run.active=dict(uid=Servo.uid,generation=9,payload_hex=before.hex())
        self.run.metrics["as5600"]=dict(state="qualified",trial_conf=self.board.base_conf|4)
        self.run.tx=111 # rejected rotor candidate still staged
        saved=dict(self.run.active,generation=10,payload_hex=trial.with_preference(before).hex())
        def commit(port,node,tx,uid,generation,payload):
            self.assertEqual((tx,generation,payload.hex()),(222,9,saved["payload_hex"]))
            self.board.base_conf |= 4
            return saved
        with patch("profile_transactions._read",return_value=self.run.active), \
             patch("profile_transactions.discard_candidate") as discard, \
             patch("profile_transactions.stage_candidate",return_value=222), \
             patch("profile_transactions.commit_candidate",side_effect=commit),patch("calibration_handoff.released_shafts"):
            self.run.finish()
        discard.assert_called_once_with(self.board,3,111,Servo.uid)
        report=self.run.metrics["as5600"]
        self.assertEqual((report["state"],report["generation"],report["active_conf"]),("applied",10,self.board.base_conf))


if __name__=="__main__":
    unittest.main()
