"""Exercise Studio's real return worker against a clocked, addressed fake. No serial port."""
import json
import io
import os
from pathlib import Path
import struct
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"host"))
import calibration_workflow as workflow
from traces import Trace


class Servo:
    uid="0102030405060708090a0b0c"
    def __init__(self):
        self.seconds=0.
        self.node=3
        self.position=self.goal=1000.
        self.torque=self.state=self.seq=self.token=self.reason=0
        self.speed=32
        self.raw0=1084
        self.origin=1000
        self.log=[]

    def monotonic(self):
        self.seconds+=.0005
        return self.seconds

    def write(self, port, node, addr, data):
        assert port is self and node==self.node and addr==0xa5
        op,token=struct.unpack_from("<BI",data)
        self.log.append(op)
        if op==1:
            self.token=token
            self.state,self.seq=1,0
            uid,lo,hi,cap=struct.unpack_from("<12sHHB",data,5)
            assert uid.hex()==self.uid and lo<=self.position<=hi and cap<=120
            self.origin=round(self.position)
            self.raw0=(self.origin+84)%4096
        else:
            assert self.token==token
            if op==5:
                self.state,self.torque=4,0
            else:
                seq=struct.unpack_from("<H",data,5)[0]
                assert seq==self.seq+1
                self.seq=seq
                if op==2:
                    delta,self.speed=struct.unpack_from("<hH",data,7)
                    self.goal=self.origin+delta
                    self.state,self.torque=2,1
                else:
                    assert op==4 and self.state==2

    def read(self, port, node, addr, length):
        assert port is self and node==self.node
        self.seconds+=.004
        if self.torque:
            self.position+=max(-.004*self.speed,min(.004*self.speed,self.goal-self.position))
        now=round(self.seconds*6e6)&0xffffffff
        if addr==40:
            return bytes([self.torque])
        if addr in (55,65):
            return bytes([int(addr==55)])
        if addr==0:
            buf=bytearray(71)
            for address,value in ((11,4095),(16,120),(48,120),(56,round(self.position))):
                struct.pack_into("<H",buf,address,value)
            buf[18],buf[55]=12,1
            return bytes(buf)
        if addr==0xa5:
            return struct.pack("<3sBIHBBIIHHIHH",b"SM\x01",0,self.token,self.seq,self.state,self.reason,
                               now,now+1500000,self.origin,self.raw0,now,968,1032)
        assert addr==0xa1 and length==70
        raw=round(self.position+84)%4096
        rotor=round(self.position*4*345)
        return b"DS\2\0"+struct.pack("<14IIIh",6000000,now,now,0,now,3000,now,0,now,6000,
                                      rotor,raw*65536+rotor%16384,0,0,now,0,0)


class WorkflowTests(unittest.TestCase):
    def test_guided_requires_confirmation_identity_and_a_valid_budget_before_start(self):
        servo=Servo()
        dev=dict(uid=servo.uid,timed=2,caps=63,board=1,motor=1,output=2)
        session=SimpleNamespace(selected=3,serial=servo,scanning=False,devices={3:dev})
        valid=dict(id=3,uid=servo.uid,request_id="guide",guided=True,ready=True)
        with patch.object(threading.Thread,"start") as start, patch("device.send_write") as write:
            for edits in ({"ready":False},{"ready":1},{"uid":"other"},{"max_minutes":0},{"max_minutes":True},
                          {"max_minutes":61},{"stage":"rotor"},{"fixture":"mounted"},{"guided":False},
                          {"guided":1},{"radius_counts":30}):
                with self.subTest(edits=edits),self.assertRaises(ValueError):
                    workflow.execute(session,"calibrate",dict(valid,**edits))
            session.devices[3]=dict(dev,motor=0)
            with self.assertRaisesRegex(ValueError,"magnetic sensors"):
                workflow.execute(session,"calibrate",valid)
            start.assert_not_called()
            write.assert_not_called()

    def test_guided_bounds_select_an_inward_center_near_the_limits(self):
        from guided_calibration import working_arc
        for pos,lo,hi,expected in ((0,0,4095,(32,32)),(4090,0,4095,(4063,32)),
                                   (1002,1000,1030,(1015,15)),(2000,10,4095,(2000,32))):
            self.assertEqual(working_arc(pos,lo,hi),expected)
        for args in ((20,0,20),(20,21,200),(200,0,80)):
            with self.assertRaises(ValueError):working_arc(*args)

    def test_guided_run_releases_confirmed_hold_and_reports_verified_profile(self):
        servo=Servo()
        held=[True]
        profile=dict(uid=servo.uid,generation=11,payload_hex=(bytes([1,1,6,24,5,12,100])+bytes(257)).hex())
        session=SimpleNamespace(lock=threading.RLock(),serial=servo,selected=3,scanning=False,closed=threading.Event(),
            devices={3:dict(uid=servo.uid,timed=2,caps=63,board=1,motor=1,output=2)},trace=Trace(2048))
        def read(port,node,address,length):
            raw=servo.read(port,node,address,length)
            if address==0 and held[0]:
                raw=bytearray(raw)
                raw[40]=1
            return bytes(raw)
        def write(port,node,address,data):
            if address==40:
                self.assertEqual(data,b"\0")
                held[0]=False
            else:
                self.assertFalse(held[0])
                servo.write(port,node,address,data)
        def drive(run):
            run.metrics["motor_model"]=dict(status="fitted",improved=20,levels=30)
        def rotor(run):
            run.metrics["profile_decision"]="Active profile retained after directional cross-validation"
        args=dict(id=3,uid=servo.uid,request_id="guide",guided=True,ready=True)
        with tempfile.TemporaryDirectory() as tmp,patch.dict(os.environ,STS_STUDIO_HOME=tmp), \
             patch("calibration_motion.time",servo),patch("device.read_registers",read),patch("device.send_write",write), \
             patch("profile_transactions._read",return_value=profile),patch.object(workflow.Run,"drive",drive), \
             patch.object(workflow.Run,"rotor",rotor):
            first=workflow.execute(session,"calibrate",args)
            session.calibration_run.thread.join(8)
            end=workflow.status(session)
            self.assertEqual(end["state"],"completed",end["message"])
            self.assertFalse(held[0])
            self.assertEqual(end["metrics"]["device_readback"],dict(torque=0,lock=1,alarm=0,generation=11,map_percent=100))
            self.assertEqual([s["state"] for s in end["steps"]],["completed","completed","skipped","completed","retained","completed","completed"])
            self.assertEqual(end["metrics"]["encoder_health"]["state"],"ok")
            self.assertEqual(end["metrics"]["as5600"]["state"],"skipped")
            self.assertEqual((end["remaining_s"],end["progress"]),(0,1.0))
            saved=json.loads((Path(end["directory"])/"result.json").read_text())
            self.assertEqual(saved["steps"],end["steps"])
            self.assertEqual(workflow.execute(session,"calibrate",args)["run_id"],first["run_id"])

    def test_guided_budget_interrupts_motion_before_another_command_and_preserves_profile(self):
        servo=Servo()
        session=SimpleNamespace(serial=servo,selected=3,lock=threading.RLock(),closed=threading.Event())
        args=dict(guided=True,ready=True,max_minutes=1)
        run=workflow.Run(session,args,3,servo.uid,"sequence","bare",32)
        profile={"uid":servo.uid,"generation":4,"payload_hex":(b"\1"+bytes(263)).hex()}
        def drive(unused):
            run.guide.deadline=0
            workflow.Motion(run,io.StringIO())._command(b"never",3)
        with tempfile.TemporaryDirectory() as tmp,patch("profile_transactions._read",return_value=profile), \
             patch("device.read_registers",servo.read),patch("device.send_write") as write, \
             patch("encoder_health.measure",side_effect=drive),patch("profile_transactions.commit_candidate") as commit:
            run.directory=Path(tmp)/run.id
            run.worker()
            self.assertEqual(run.view["state"],"stopped",run.view["message"])
            self.assertIn("Time limit",run.view["message"])
            self.assertEqual([s["state"] for s in run.view["steps"]],["completed","stopped",*(["skipped"]*5)])
            self.assertEqual(run.metrics["device_readback"]["generation"],4)
            write.assert_not_called()
            commit.assert_not_called()

    def test_guided_refuses_to_release_hold_owned_by_a_timed_motion(self):
        servo=Servo()
        servo.state=2
        session=SimpleNamespace(serial=servo,selected=3,lock=threading.RLock(),closed=threading.Event())
        run=workflow.Run(session,{"guided":True,"ready":True},3,servo.uid,"sequence","bare",32)
        def read(port,node,address,length):
            raw=bytearray(servo.read(port,node,address,length))
            if address==0:raw[40]=1
            return bytes(raw)
        with tempfile.TemporaryDirectory() as tmp,patch("device.read_registers",read),patch("profile_transactions._read",return_value={"uid":servo.uid}), \
             patch("device.send_write") as write,self.assertRaisesRegex(ValueError,"owns this servo"):
            run.directory=Path(tmp)
            run.preflight()
        write.assert_not_called()

    def test_cleanup_checks_servo_identity_and_transaction_before_discard(self):
        uid=Servo.uid
        transaction=37
        for identity,status in ((bytes(12),{}),(bytes.fromhex(uid),{"flags":1,"stage_tx":91})):
            with self.subTest(identity=identity.hex(),status=status), \
                 patch.object(workflow.profiles,"_identity",return_value=(identity,{})), \
                 patch.object(workflow.profiles,"_status",return_value=status), \
                 patch.object(workflow.profiles,"_write") as write,self.assertRaises(ValueError):
                workflow.profiles.discard_candidate(object(),3,transaction,uid)
            write.assert_not_called()

    def test_guided_retains_profile_if_independent_motor_identification_is_rejected(self):
        run=workflow.Run(SimpleNamespace(lock=threading.RLock(),closed=threading.Event()),
                         dict(guided=True,ready=True),3,Servo.uid,"sequence","bare",32)
        run.metrics["motor_model"]=dict(status="rejected",reason="Unstable fitted pole")
        def qualified_rotor():
            run.candidate=b"independent match"
        run.perform("rotor",qualified_rotor)
        self.assertIsNone(run.candidate)
        self.assertEqual(run.guide.steps["rotor"]["state"],"retained")
        self.assertIn("motor model was rejected",run.metrics["profile_decision"])

    def test_interrupted_final_readback_reports_the_profile_actually_in_flash(self):
        servo=Servo()
        session=SimpleNamespace(serial=servo,selected=3)
        run=workflow.Run(session,dict(guided=True,ready=True),3,servo.uid,"sequence","bare",32)
        before={"uid":servo.uid,"generation":4,"payload_hex":bytes(264).hex()}
        payload=bytearray.fromhex(before["payload_hex"])
        payload[6]=75
        after=dict(before,generation=5,payload_hex=payload.hex())
        run.active=before
        with tempfile.TemporaryDirectory() as tmp,patch("profile_transactions._read",return_value=after), \
             patch("device.read_registers",servo.read),patch("device.send_write") as write:
            run.directory=Path(tmp)
            run.interrupted_readback()
            self.assertEqual((session.profile,run.metrics["device_readback"]["map_percent"]),(after,75))
            self.assertIn("generation 5",run.metrics["profile_decision"])
            self.assertEqual(json.loads((Path(tmp)/"active-after.json").read_text()),after)
            write.assert_not_called()

    def test_fixed_output_uses_a_single_expiring_pulse_and_loaded_endpoint(self):
        from fixed_output import pulse
        guard=MagicMock(token=93,seq=0)
        guard.__enter__.return_value=guard
        run=SimpleNamespace(arm=lambda:guard)
        deadline=2000000
        reply=bytearray(32)
        struct.pack_into("<I",reply,16,deadline)
        guard._command.return_value=reply
        stop=bytearray(32)
        stop[:4]=b"SM\x01\x00"
        struct.pack_into("<I",stop,4,guard.token)
        stop[10:12]=bytes((4,2))
        guard.read.side_effect=[stop,b"\0"]
        guard.sample.side_effect=[
            dict(tick=deadline+dt,motor_tick=deadline+dt-100,rotor=rotor,
                 output_raw=4095,applied_pwm=applied)
            for dt,rotor,applied in [(-60000,100,20),(-25000,102,20),(70000,99,0)]]
        endpoint,positions=pulse(run,"test",20,0)
        self.assertEqual((endpoint,positions),(101,[-1]*3))
        guard._command.assert_called_once_with(struct.pack("<BIHhH",3,93,1,20,50),3)
        guard.__exit__.assert_called_once()

    def test_fixed_output_guard_stops_if_fixture_moves(self):
        from fixed_output import pulse
        guard=MagicMock(token=9,seq=0)
        guard.__enter__.return_value=guard
        guard._command.return_value=bytes(32)
        guard.sample.return_value=dict(output_raw=103)
        with self.assertRaisesRegex(ValueError,"moved"):
            pulse(SimpleNamespace(arm=lambda:guard),"guard",10,100)
        guard.__exit__.assert_called_once()

    def test_fixed_return_center_preserves_the_travel_guard(self):
        servo=Servo()
        session=SimpleNamespace(serial=servo, lock=threading.RLock())
        with tempfile.TemporaryDirectory() as tmp, patch.object(workflow.profiles,"_read",return_value={"uid":servo.uid}), \
             patch.object(workflow.device,"read_registers",side_effect=servo.read):
            run=workflow.Run(session,{"center_counts":1010},servo.node,servo.uid,"returns","bare",32)
            run.directory=Path(tmp)
            run.preflight()
            self.assertEqual((run.lo,run.center,run.hi),(978,1010,1042))
            for center in (1100,0,-1,1000.5,True):
                run.args["center_counts"]=center
                with self.subTest(center=center),self.assertRaises(ValueError):
                    run.preflight()
            self.assertFalse(servo.log)

    def test_rejected_motor_fit_preserves_acquisition_and_finishes_independent_stages(self):
        session=SimpleNamespace(lock=threading.RLock(),closed=threading.Event())
        fault=workflow.MotorFitRejected([dict(pwm=40,pole=-.12,interval_s=.008)])
        for stage in ("drive","sequence"):
            with self.subTest(stage=stage),tempfile.TemporaryDirectory() as root:
                run=workflow.Run(session,{},1,Servo.uid,stage,"bare",32)
                run.directory=Path(root)/run.id
                with patch.object(run,"preflight"),patch.object(run,"recenter"), \
                     patch.object(run,"drive_level",return_value=[]) as record,patch.object(run,"sample_periods",return_value=(.0005,.001)), \
                     patch("calibration_workflow.motor_model",side_effect=fault),patch.object(run,"finish") as readback, \
                     patch.object(run,"rotor") as rotor,patch.object(run,"return_report") as returns:
                    run.worker()
                self.assertEqual(record.call_count,run.drive_total)
                self.assertEqual(record.call_count,96)
                long_blocks=[call for call in record.call_args_list if len(call.args)>4]
                self.assertEqual(len(long_blocks),72)
                for call in long_blocks:
                    level,signs,_,_,duration=call.args
                    self.assertLessEqual(level,41)
                    self.assertEqual((duration,len(signs),sum(signs)),(84,12,0))
                    self.assertTrue(all(a==-b for a,b in zip(signs,signs[1:])))
                readback.assert_called_once()
                self.assertEqual(rotor.call_count,int(stage=="sequence"))
                self.assertEqual(returns.call_count,int(stage=="sequence"))
                report=json.loads((run.directory/"motor-model.json").read_text())
                self.assertEqual(report["status"],"rejected")
                self.assertEqual(report["invalid_poles"][0]["pwm"],40)
                self.assertEqual(run.view["metrics"]["motor_model"],report)
                self.assertIn("Motor model rejected",run.view["message"])
                self.assertEqual(run.view["state"],"completed" if stage=="sequence" else "rejected")
                self.assertIsNone(run.candidate)

    def test_drive_accounts_for_delayed_ack_and_device_clock_wrap(self):
        from calibration_motion import Motion
        from unittest.mock import Mock
        motion=Mock()
        motion.seq,motion.token=0,5
        status=bytearray(32)
        now=0xfffff000
        # 52 ms elapsed since the edge, leaving 8 ms on the servo.
        struct.pack_into("<II",status,12,now,(now+48_000)&0xffffffff)
        motion._command.return_value=status
        with patch("calibration_motion.time.monotonic",side_effect=[10.,10.052,10.053]):
            self.assertEqual(Motion.excitation(motion,48,[1],"late"),[])
        motion.sample.assert_not_called()

    def test_only_owned_pulse_deadline_allows_one_fresh_attempt(self):
        from calibration_motion import Motion, PulseExpired
        import contextlib
        servo=Servo()
        shared=SimpleNamespace(serial=servo,selected=3,closed=threading.Event(),lock=threading.RLock())
        run=workflow.Run(shared,{},3,servo.uid,"drive","bare",32)
        motion=Motion(run,io.StringIO())
        motion.token,motion.seq=1234,7
        for token,seq,result,state,reason,can_retry in (
                (1234,6,4,4,2,True),(1234,7,0,4,2,True),(1234,5,4,4,2,False),
                (1234,6,4,4,3,False),(1234,6,4,4,5,False),(888,6,4,4,2,False)):
            reply=struct.pack("<3sBIHBB",b"SM\x01",result,token,seq,state,reason)+bytes(20)
            with patch("device.send_write"),patch("device.read_registers",return_value=reply):
                with self.assertRaises(ValueError) as caught:
                    motion._command(b"",3)
                self.assertEqual(isinstance(caught.exception,PulseExpired),can_retry)
        guard=MagicMock()
        guard.excitation.side_effect=[PulseExpired(),["fresh"]]
        with patch.object(run,"recenter") as recenter,patch.object(run,"arm",side_effect=lambda:contextlib.nullcontext(guard)):
            self.assertEqual(run.drive_level(48,[1,-1],"level",0),["fresh"])
            self.assertEqual(recenter.call_count,2)
            self.assertEqual([c.args[2] for c in guard.excitation.call_args_list],["level-attempt-1","level-attempt-2"])
            guard.excitation.side_effect=PulseExpired()
            with self.assertRaisesRegex(PulseExpired,"twice"):run.drive_level(48,[1],"level",0)
            self.assertEqual(recenter.call_count,4)
            guard.excitation.side_effect=ValueError("travel")
            with self.assertRaisesRegex(ValueError,"travel"):run.drive_level(48,[1],"level",0)
            self.assertEqual(recenter.call_count,5)

    def test_rejected_arm_does_not_stop_another_owner(self):
        servo=Servo()
        servo.state,servo.token=1,1234
        shared=SimpleNamespace(serial=servo,selected=3,closed=threading.Event(),lock=threading.RLock())
        run=SimpleNamespace(session=shared,node=3,uid=servo.uid,lo=990,hi=1010,cap=32,stop=threading.Event())
        with patch("device.send_write") as write, patch("device.read_registers",servo.read):
            motion=workflow.Motion(run,io.StringIO())
            motion.token=5678
            with self.assertRaisesRegex(ValueError,"rejected"):
                with motion: self.fail("Foreign ARM accepted")
            self.assertEqual(write.call_count,1)
            self.assertFalse(motion.armed)

    def test_reference_capture_saves_uid_bound_mount_on_host(self):
        uid=Servo.uid
        regs=bytearray(71)
        regs[18],regs[55]=12,1
        struct.pack_into("<H",regs,11,4095)
        def read(port,node,address,length):
            self.assertEqual(node,3)
            if address==0xa2:
                caps=bytearray(40)
                caps[:4]=b"SC\1\0"
                caps[4:16]=bytes.fromhex(uid)
                caps[35]=node
                return bytes(caps)
            return bytes(regs[address:address+length])
        session=SimpleNamespace(serial=object(),selected=3,devices={3:{"uid":uid}})
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ,STS_STUDIO_HOME=tmp), \
             patch("device.read_registers",side_effect=read),patch("device.send_write") as write, \
             patch("joint_reference.time.sleep"):
            for role,count,angle in (("reference_a",1500,40),("reference_b",2012,-5),("minimum",1024,None),("maximum",2560,None)):
                struct.pack_into("<H",regs,56,count)
                workflow.execute(session,"joint_capture",dict(id=3,role=role,angle_deg=angle,supported_load=True))
            outcome=workflow.execute(session,"joint_save",dict(id=3,name="Elbow",payload_kg=.2))
            profile=outcome["profile"]
            self.assertEqual(json.loads(Path(profile["path"]).read_text())["min_count"],1034)
            self.assertEqual(profile["direction"],-1)
            regs[18]=140
            with self.assertRaisesRegex(ValueError,"frame changed"):
                workflow.execute(session,"joint_save",dict(id=3,name="Elbow",payload_kg=.2))
            write.assert_not_called()

    def test_real_worker_reports_encoder_only_and_releases(self):
        servo=Servo()
        profile={"uid":servo.uid,"generation":0,"payload_hex":bytes(264).hex()}
        session=SimpleNamespace(lock=threading.RLock(),serial=servo,selected=3,scanning=[],closed=threading.Event(),
                devices={3:dict(uid=servo.uid,timed=2,caps=63,board=1,motor=1,output=2)},
                trace=Trace(2048))
        args=dict(id=3,stage="returns",radius_counts=32,request_id="run-once")
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ,STS_STUDIO_HOME=tmp), \
             patch("calibration_motion.time",servo), patch("device.read_registers",servo.read), \
             patch("device.send_write",servo.write), patch("profile_transactions._read",return_value=profile):
            first=workflow.execute(session,"calibrate",args)
            session.calibration_run.thread.join(8)
            end=workflow.status(session)
            self.assertEqual(end["state"],"completed",end["message"])
            self.assertEqual(session.trace.view()["output_frame"], "servo")
            self.assertEqual(end["metrics"]["returns"]["status"],"external_reference_required")
            self.assertEqual(servo.torque,0)
            self.assertEqual(servo.log.count(1),servo.log.count(5))
            self.assertEqual(servo.log.count(2),12)
            self.assertEqual(workflow.execute(session,"calibrate",args)["run_id"],first["run_id"])
            record=json.loads((Path(end["directory"])/"result.json").read_text())
            self.assertEqual(record["id"],3)

    def test_unqualified_fixtures_rejected_before_any_command(self):
        session=SimpleNamespace(serial=object(),selected=3,scanning=[],devices={3:dict(timed=2,caps=63,board=1,motor=1,output=2)})
        for args in (dict(stage="rotor",fixture="mounted"),dict(stage="returns",fixture="mounted")):
            with self.assertRaisesRegex(ValueError,"supported load"):
                workflow.execute(session,"calibrate",dict(args,id=3,request_id="preflight"))

    def test_gain_candidate_holds_caps_and_requires_live_gain_and_feature_readback(self):
        servo=Servo()
        session=SimpleNamespace(serial=servo,closed=threading.Event(),lock=threading.RLock())
        run=workflow.Run(session,{},3,servo.uid,"sequence","bare",32)
        profile=bytes([2,1,6,24,5,12,100,1])+bytes(264)
        run.active=dict(uid=servo.uid,generation=11,payload_hex=profile.hex())
        run.drive_model={"qualified_pwm":[20,60]}
        tuned=dict(state="proposed",candidate_gains=dict(position_gain=8,velocity_kp=18,velocity_ki=7),
                   worst_discrete_pole=.996)
        with tempfile.TemporaryDirectory() as tmp, patch.object(run,"rotor_candidate",return_value=profile), \
             patch("calibration_models.drive_candidate",return_value=profile),patch.object(run,"tune_candidate",return_value=tuned), \
             patch.object(run,"compare_candidate",side_effect=lambda p:setattr(run,"candidate",p)):
            run.directory=Path(tmp)
            run.rotor()
        self.assertEqual(run.candidate,profile[:2]+bytes([8,18,7])+profile[5:])
        run.center,run.amplitude=1000,12
        run.expected_profile=run.candidate
        guard=MagicMock()
        guard.read.return_value=b"DF\1\0"+profile[1:6]+bytes(27)+bytes([100])+bytes(3)
        with patch.object(run,"arm") as arm:
            arm.return_value.__enter__.return_value=guard
            with self.assertRaisesRegex(ValueError,"Live gains"):
                run.sweep(32,False,"candidate")
            guard.move.assert_not_called()
            guard.read.side_effect=[b"DF\1\0"+run.candidate[1:6]+bytes(27)+bytes([100])+bytes(3),b"MP\1\0"+bytes(20)]
            with self.assertRaisesRegex(ValueError,"Live controller features"):
                run.sweep(32,False,"candidate")
            guard.move.assert_not_called()

    def test_candidate_is_committed_only_after_every_planned_stage(self):
        original=b"\1"+bytes(263)
        candidate=bytearray(original)
        candidate[1]=1
        servo=Servo()
        session=SimpleNamespace(serial=servo,closed=threading.Event(),lock=threading.RLock())
        run=workflow.Run(session,{},servo.node,servo.uid,"rotor","bare",32)
        run.active=dict(uid=servo.uid,generation=2,payload_hex=original.hex())
        run.center=1000
        def trial(label,reverse):
            candidate_run="candidate" in label
            score=1 if candidate_run else 2
            return {s:dict(mean_abs_counts=score,rms_pwm=score,final_counts=1000) for s in ("above","below")}
        with tempfile.TemporaryDirectory() as tmp, patch("profile_transactions.stage_candidate",return_value=44), \
             patch("profile_transactions.preview_candidate") as preview, patch.object(run,"returns",side_effect=trial), \
             patch("profile_transactions._read",return_value=run.active), patch("device.read_registers",servo.read), \
             patch("profile_transactions.commit_candidate",return_value=dict(run.active,generation=3,payload_hex=candidate.hex())) as commit:
            run.directory=Path(tmp)
            run.compare_candidate(bytes(candidate))
            self.assertEqual(preview.call_count,2)
            commit.assert_not_called()
            run.stop.set()
            with self.assertRaises(workflow.Cancelled):run.finish()
            commit.assert_not_called()
            run.stop.clear()
            run.finish()
            commit.assert_called_once()
            self.assertIsNone(run.tx)

    def test_losing_direction_retains_the_committed_profile(self):
        servo=Servo()
        session=SimpleNamespace(serial=servo,closed=threading.Event(),lock=threading.RLock())
        run=workflow.Run(session,{},3,servo.uid,"rotor","bare",32)
        run.active=dict(uid=servo.uid,generation=2,payload_hex=bytes(264).hex())
        run.center=1000
        def trial(label,reverse):
            cand="candidate" in label
            return {s:dict(mean_abs_counts=(1 if s=="above" else 3) if cand else 2,rms_pwm=10,final_counts=1000)
                    for s in ("above","below")}
        with tempfile.TemporaryDirectory() as tmp, patch("profile_transactions.stage_candidate",return_value=77), \
                patch("profile_transactions.preview_candidate"),patch.object(run,"returns",side_effect=trial):
            run.directory=Path(tmp)
            run.compare_candidate(bytes([1])*264)
            self.assertIsNone(run.candidate)
            self.assertEqual(run.tx,77)  # Worker discards the staged slot on exit.
