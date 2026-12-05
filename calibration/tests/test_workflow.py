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
import zlib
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
        self.stop_tick=0
        self.pulse_start=self.pulse_end=self.pulse_origin=0
        self.pwm=self.pwm_seq=self.pwm_tick=0
        self.speed=32
        self.raw0=1084
        self.origin=1000
        self.log=[]
        self.profile=None

    def monotonic(self):
        self.seconds+=.0005
        return self.seconds

    def write(self, port, node, addr, data, *, guard_readback):
        assert guard_readback
        assert port is self and node==self.node and addr==0xa5
        op,token=struct.unpack_from("<BI",data)
        self.log.append(op)
        if op==1:
            self.token=token
            self.state,self.seq,self.reason=1,0,0
            uid,lo,hi,cap=struct.unpack_from("<12sHHB",data,5)
            assert uid.hex()==self.uid and lo<=self.position<=hi and cap<=120
            self.origin=round(self.position)
            self.raw0=(self.origin+84)%4096
        else:
            assert self.token==token
            if op==5:
                self.state,self.torque,self.reason=4,0,1
                self.stop_tick=round(self.seconds*6e6)&0xffffffff
                if self.pwm:
                    self.pwm=0
                    self.pwm_seq+=1
                    self.pwm_tick=self.stop_tick
            else:
                seq=struct.unpack_from("<H",data,5)[0]
                assert seq==self.seq+1
                self.seq=seq
                if op==2:
                    delta,self.speed=struct.unpack_from("<hH",data,7)
                    self.goal=self.origin+delta
                    self.state,self.torque=2,1
                elif op==3:
                    duty,width=struct.unpack_from("<hH",data,7)
                    self.state,self.torque,self.reason=3,1,0
                    self.pulse_start,self.pulse_origin=self.seconds,self.position
                    self.pulse_end=self.seconds+width/1000
                    self.pwm=-duty
                    self.pwm_seq+=1
                    self.pwm_tick=round(self.seconds*6e6)
                else:
                    assert op==4 and self.state==2

    def read(self, port, node, addr, length):
        assert port is self and node==self.node
        self.seconds+=.004
        if self.state==3:
            self.position=self.pulse_origin+self.pwm*(min(self.seconds,self.pulse_end)-self.pulse_start)
            if self.seconds>=self.pulse_end:
                self.state,self.reason,self.torque,self.pwm=4,2,0,0
                self.pwm_seq+=1
                self.stop_tick=self.pwm_tick=round(self.pulse_end*6e6)
        elif self.torque:
            self.position+=max(-.004*self.speed,min(.004*self.speed,self.goal-self.position))
        now=round(self.seconds*6e6)&0xffffffff
        if addr==40:
            bank=bytearray(27)
            bank[0],bank[15]=self.torque,1
            struct.pack_into("<H",bank,16,round(self.position))
            return bytes(bank[:length])
        if addr==56 and length==2:
            return round(self.position).to_bytes(2,"little")
        if addr in (55,65):
            return bytes([int(addr==55)])
        if addr==0:
            buf=bytearray(71)
            for address,value in ((11,4095),(16,120),(31,84),(48,120),(56,round(self.position))):
                struct.pack_into("<H",buf,address,value)
            buf[18],buf[55]=12,1
            return bytes(buf[:length])
        if addr==0xa5:
            deadline=round(self.pulse_end*6e6) if self.state==3 or self.reason==2 else now+1500000
            return struct.pack("<3sBIHBBIIHHIHH",b"SM\x01",0,self.token,self.seq,self.state,self.reason,
                               now,deadline,self.origin,self.raw0,self.stop_tick,968,1032)
        if addr==0xa3 and self.profile is not None:
            return b'SP\1'+struct.pack('<BIIIIHBBII',0,self.profile['generation'],self.profile['crc32'],0,0,0,0,0,0,0)
        if addr==0xa0:
            return b'DF\1'+bytes(37)
        assert addr==0xa1 and length==70
        raw=round(self.position+84)%4096
        rotor=round(self.position*4*345)
        # The timer and encoder updates above precede the UART snapshot, which
        # samples its own clock even when the read coincides with pulse expiry.
        self.seconds+=1/6_000_000
        snapshot=round(self.seconds*6e6)&0xffffffff
        return b"DS\2\0"+struct.pack("<14IIIh",6000000,snapshot,now,0,now,3000,now,0,now,6000,
                                      rotor,raw*65536+rotor%16384,0,0,self.pwm_tick,self.pwm_seq,self.pwm)


class WorkflowTests(unittest.TestCase):
    def test_calibration_capabilities_follow_the_requested_stages_and_selected_address(self):
        for node,uid,caps,maps in ((17,'12'*12,18,False),(45,'ab'*12,50,True)):
            dev=dict(id=node,uid=uid,timed=2,clock=6_000_000,caps=caps,board=1,motor=1,output=2,
                     output_correction=maps,as5600_diagnostics=maps)
            s=SimpleNamespace(selected=node,serial=object(),devices={node:dev},scanning=[],lock=threading.RLock())
            for options,required in ((dict(test_stage='returns'),False),(dict(test_stage='preflight'),False),
                    (dict(test_stage='fixed_output'),False),(dict(test_stage='encoders'),True),
                    (dict(test_stage='range'),True),(dict(test_stage='drive'),True),(dict(full_turn_output=True),True)):
                request=dict(guided=True,id=node,uid=uid,ready=True,request_id=str(options),**options)
                with self.subTest(node=node,options=options),patch.object(threading.Thread,'start') as launch:
                    if required and not caps & 32:
                        with self.assertRaisesRegex(ValueError,'temporary profile trials'):workflow.execute(s,'calibrate',request)
                        launch.assert_not_called()
                    else:
                        result=workflow.execute(s,'calibrate',request)
                        self.assertEqual((result['id'],result['uid']),(node,uid))
                        launch.assert_called_once()
        dev.update(output_correction=False,as5600_diagnostics=False)
        for options,error in ((dict(full_turn_output=True),'output map'),(dict(test_stage='output_filter'),'hysteresis')):
            with self.subTest(options=options),patch.object(threading.Thread,'start') as launch:
                with self.assertRaisesRegex(ValueError,error):
                    workflow.execute(s,'calibrate',dict(guided=True,id=node,uid=uid,ready=True,request_id='missing',**options))
                launch.assert_not_called()
        with patch.object(threading.Thread,'start') as launch:
            workflow.execute(s,'calibrate',dict(guided=True,id=node,uid=uid,ready=True,request_id='no-maps'))
            launch.assert_called_once()
        for clock in (None,12_000_000):
            dev['clock']=clock
            with self.subTest(clock=clock),patch.object(threading.Thread,'start') as launch:
                with self.assertRaisesRegex(ValueError,'6 MHz'):
                    workflow.execute(s,'calibrate',dict(id=node,stage='returns',request_id='clock'))
                launch.assert_not_called()

    def test_endpoint_comparison_only_uses_well_sampled_settled_window(self):
        run=MagicMock()
        run.center=1000
        run.amplitude=12
        run.active={"payload_hex":bytes(272).hex()}
        run.output_zero=85
        run.expected_profile=run.staged_payload=run.measurement_setup=None
        def trajectory(times):
            return [dict(tick=t*6000,output_tick=t*6000,native=1001,output_raw=1085,applied_pwm=5) for t in times]
        leg=trajectory([0,75,*range(100,410,10)])
        run.sweep.return_value=[leg]*4
        with self.assertRaises(workflow.ReturnSampleGap):
            workflow.Run.returns(run,"compare-active")
        result=workflow.Run.returns(run,"returns-1",endpoints_only=True)
        self.assertEqual(result["above"],dict(final_counts=1000,raw_final_counts=1000))
        bad=trajectory([0,75,*range(100,280,10),*range(340,410,10)])
        run.sweep.return_value=[bad]*4
        with self.assertRaises(workflow.ReturnSampleGap):
            workflow.Run.returns(run,"returns-1",endpoints_only=True)
        for times in ([10,9,20,30], [10,20,20,30]):
            inconsistent=trajectory(times)
            inconsistent[2]["output_raw"]+=1
            run.sweep.return_value=[inconsistent]*4
            with self.assertRaisesRegex(ValueError,"same timestamp") as error:
                workflow.Run.returns(run,"returns-1",endpoints_only=True)
            self.assertNotIsInstance(error.exception,workflow.ReturnSampleGap)

    def test_guided_requires_confirmation_identity_and_a_valid_budget_before_start(self):
        servo=Servo()
        dev=dict(uid=servo.uid,timed=2,clock=6_000_000,caps=63,board=1,motor=1,output=2)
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

    def test_requested_midpoint_is_separate_from_a_full_output_map(self):
        from guided_calibration import validate_request
        args=dict(guided=True,uid=Servo.uid,ready=True,center_bare_shaft=True)
        for stage in ("encoders","range","controller"):
            validate_request(dict(args,test_stage=stage),Servo.uid)
        validate_request(dict(args,test_stage="returns",fixture="bare",radius_counts=32),Servo.uid)
        validate_request(dict(args,start_stage="preflight"),Servo.uid)
        for extra in (dict(test_stage="preflight"),dict(test_stage="verify"),dict(test_stage="fixed_output"),
                      dict(test_stage="returns",fixture="mounted",supported_load=True,radius_counts=32),
                      dict(center_bare_shaft=1),dict(resume_drive_run="0"*32),dict(center_counts=2000)):
            with self.subTest(extra=extra),self.assertRaises(ValueError):
                validate_request(args|extra,Servo.uid)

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
            devices={3:dict(uid=servo.uid,timed=2,clock=6_000_000,caps=63,board=1,motor=1,output=2)},trace=Trace(2048))
        def read(port,node,address,length):
            raw=servo.read(port,node,address,length)
            if address==0 and held[0]:
                raw=bytearray(raw)
                raw[40]=1
            return bytes(raw)
        def write(port,node,address,data,*,guard_readback=False):
            if address==40:
                self.assertEqual(data,b"\0")
                held[0]=False
            else:
                self.assertFalse(held[0])
                servo.write(port,node,address,data,guard_readback=guard_readback)
        def measured_range(run):
            run.metrics["drive_range"]=dict(state="qualified",working_pwm=[35,60])
            return [35,60],set(),None
        def model(run,*args):
            run.metrics["motor_model"]=dict(status="fitted",qualified_for_control=True,improved=20,levels=30)
        def controller(run):
            run.metrics["controller_tuning"]=dict(state="retained",reason="Active controller qualified.")
        def rotor(run):
            run.metrics["rotor_coverage"]=dict(passed=True)
            run.metrics["profile_decision"]="Active profile retained after directional cross-validation"
        args=dict(id=3,uid=servo.uid,request_id="guide",guided=True,ready=True)
        with tempfile.TemporaryDirectory() as tmp,patch.dict(os.environ,STS_STUDIO_HOME=tmp), \
             patch("calibration_motion.time",servo),patch("device.read_registers",read),patch("device.send_write",write), \
             patch.object(workflow.Run,"measure_upstream",lambda run,key,operation:operation()), \
             patch("measurement_profile.stage_released"), \
             patch("holding_evidence.collect",return_value=dict(state="clear")) as holding, \
             patch("profile_transactions._read",return_value=profile),patch.object(workflow.Run,"prepare_drive_range",measured_range), \
             patch.object(workflow.Run,"record_drive_model",model),patch("commissioning.qualify_controller",controller), \
             patch("commissioning.qualify_rotor",rotor):
            first=workflow.execute(session,"calibrate",args)
            session.calibration_run.thread.join(8)
            end=workflow.status(session)
            self.assertEqual(end["state"],"completed",end["message"])
            holding.assert_called_once()
            self.assertFalse(held[0])
            self.assertEqual(end["metrics"]["device_readback"],dict(torque=0,lock=1,alarm=0,generation=11,map_percent=100,purpose="final"))
            self.assertEqual([s["state"] for s in end["steps"]],["completed","completed","skipped","completed","completed","retained",
                                                                 "skipped","skipped","retained","completed","completed"])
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
        profile={"uid":servo.uid,"generation":4,"payload_hex":(bytes((1,0,6,12,5,12))+bytes(258)).hex(),
                 "max_profile_schema":3,"precision_mask":15}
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
            self.assertEqual([s["state"] for s in run.view["steps"]],["completed","stopped",*(["not_run"]*9)])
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
        with tempfile.TemporaryDirectory() as tmp,patch("device.read_registers",read),patch("profile_transactions._read",return_value={"uid":servo.uid,"generation":11,"payload_hex":(bytes((1,1,6,24,5,12))+bytes(258)).hex()}), \
             patch("device.send_write") as write,self.assertRaisesRegex(ValueError,"owns this servo"):
            run.directory=Path(tmp)
            run.preflight()
        write.assert_not_called()

    def test_native_profile_without_motor_position_support_stops_before_releasing_torque(self):
        servo=Servo()
        session=SimpleNamespace(serial=servo,selected=3,lock=threading.RLock(),closed=threading.Event())
        run=workflow.Run(session,{"guided":True,"ready":True},3,servo.uid,"sequence","bare",32)
        profile=dict(uid=servo.uid,generation=0,max_profile_schema=1,precision_mask=0,
                     payload_hex=(bytes((1,0,6,12,5,12))+bytes(258)).hex())
        def read(port,node,address,length):
            raw=bytearray(servo.read(port,node,address,length))
            if address==0:
                raw[40]=1
            return bytes(raw)
        with tempfile.TemporaryDirectory() as tmp,patch("device.read_registers",read),patch(
                "profile_transactions._read",return_value=profile),patch("device.send_write") as write:
            run.directory=Path(tmp)
            with self.assertRaisesRegex(ValueError,"cannot preview motor-position"):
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
        qualified_rotor=MagicMock()
        with self.assertRaisesRegex(workflow.drive_range.RangeRejected,"Unstable fitted pole"):
            run.perform("rotor",qualified_rotor)
        qualified_rotor.assert_not_called()
        self.assertIsNone(run.candidate)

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

    def test_individual_rotor_stage_reads_servo_after_interruption(self):
        servo=Servo()
        session=SimpleNamespace(lock=threading.RLock(),serial=servo,selected=3,scanning=False,
            closed=threading.Event(),devices={3:dict(uid=servo.uid,timed=2,clock=6_000_000,caps=63,board=1,motor=1,output=2)})
        profile=dict(uid=servo.uid,generation=7,payload_hex=(bytes([1,1,6,24,5,12,75])+bytes(257)).hex())
        expected=dict(torque=0,lock=1,alarm=0,generation=7,map_percent=75,purpose="after_interruption")
        for error,state in ((ValueError,"failed"),(workflow.Cancelled,"stopped"),(workflow.drive_range.RangeRejected,"rejected")):
            def interrupt(run):
                run.metrics["device_readback"]=dict(torque=1,generation=6)
                raise error("acquisition interrupted")
            with self.subTest(state=state),tempfile.TemporaryDirectory() as tmp,patch.dict(os.environ,STS_STUDIO_HOME=tmp), \
                 patch.object(workflow.Run,"rotor",interrupt),patch("device.read_registers",servo.read), \
                 patch("profile_transactions._read",return_value=profile) as read,patch("device.send_write") as write:
                workflow.execute(session,"calibrate",dict(id=3,request_id=state,stage="rotor"))
                session.calibration_run.thread.join(5)
                end=workflow.execute(session,"calibration_status",{})
                self.assertEqual(end["state"],state,end["message"])
                self.assertIn("acquisition interrupted",end["message"])
                self.assertEqual(end["metrics"]["device_readback"],expected)
                self.assertNotIn("tasks",end["individual_evidence"]["verify"])
                directory=Path(end["directory"])
                self.assertEqual(json.loads((directory/"active-after.json").read_text()),profile)
                self.assertEqual(json.loads((directory/"result.json").read_text())["metrics"]["device_readback"],expected)
                self.assertEqual(read.call_count,2)  # preflight and final readback
                write.assert_not_called()

    def test_checkpoint_does_not_complete_final_readback(self):
        import wizard_tasks
        servo=Servo()
        session=SimpleNamespace(serial=servo,selected=3,closed=threading.Event(),lock=threading.RLock())
        run=workflow.Run(session,{},3,servo.uid,"rotor","bare",32)
        run.active=dict(uid=servo.uid,generation=7,payload_hex=bytes(264).hex())
        session.trace=Trace(2048)
        run.lo,run.hi,run.native_limits,run.output_zero,run.stream=968,1032,(0,4095),84,io.StringIO()
        with tempfile.TemporaryDirectory() as directory,patch("device.read_registers",servo.read), \
                patch("profile_transactions._read",return_value=run.active):
            run.directory=Path(directory)
            run.finish(checkpoint=True)
            self.assertEqual(run.metrics["checkpoint_readback"]["purpose"],"checkpoint")
            self.assertNotIn("device_readback",run.metrics)
            self.assertNotIn("verify",wizard_tasks.observations(run.metrics))
            run.finish()
            self.assertEqual(run.metrics["device_readback"]["purpose"],"final")
            self.assertEqual(set(wizard_tasks.observations(run.metrics)["verify"]),{"profile","torque","lock","alarm"})

    def test_filter_receipt_requires_the_committed_preference_and_live_conf(self):
        import zlib
        servo=Servo()
        session=SimpleNamespace(serial=servo,selected=3,closed=threading.Event(),lock=threading.RLock())
        raw=bytes((1,1,6,24,5,12,0,0))+bytes(256)
        before=dict(uid=servo.uid,generation=7,payload_hex=raw.hex(),crc32=zlib.crc32(raw))
        candidate=workflow.as5600_trial.with_preference(raw)
        after=dict(before,generation=8,payload_hex=candidate.hex(),crc32=zlib.crc32(candidate))
        for confirms in (True,False):
            with self.subTest(confirms=confirms), tempfile.TemporaryDirectory() as tmp:
                run=workflow.Run(session,{},3,servo.uid,"output_filter","bare",32)
                run.directory=Path(tmp)
                run.active=before
                run.metrics["as5600"]=dict(state="qualified",baseline_conf=0,trial_conf=4)
                receipt=run.directory/"sensor-profile.json"
                with patch("device.read_registers",servo.read), patch("profile_transactions._read",return_value=before), \
                        patch("profile_transactions.stage_candidate",return_value=37), \
                        patch("profile_transactions.commit_candidate",return_value=after) as commit, \
                        patch("as5600_trial.verify_profile_conf",side_effect=[{"conf":4} if confirms else ValueError("CONF not verified")]):
                    if confirms:
                        run.complete_trial()
                        self.assertEqual(json.loads(receipt.read_bytes()),after)
                        self.assertEqual(run.metrics["as5600"]["active_conf"],4)
                        self.assertTrue(workflow.step_control._profile_chain(run.directory,run.metrics,before,after))
                    else:
                        with self.assertRaisesRegex(ValueError,"CONF not verified"):
                            run.complete_trial()
                        self.assertFalse(receipt.exists())
                    commit.assert_called_once_with(servo,3,37,servo.uid,7,candidate)

    def test_pwm_block_counter_advances_only_after_a_completed_excitation(self):
        with tempfile.TemporaryDirectory() as directory:
            run=SimpleNamespace(metrics={},directory=Path(directory),stream=io.StringIO(),progress=lambda *args:None,
                                drive_level=MagicMock(side_effect=[[{"pwm":50}],OSError("Interrupted pulse")]))
            with self.assertRaisesRegex(OSError,"Interrupted pulse"):
                workflow.Run.record_drive_blocks(run,[50,48],set())
            expected=dict(completed=1,planned=4)
            self.assertEqual(run.metrics["drive_blocks"],expected)
            self.assertEqual(json.loads((run.directory/"drive-block-progress.json").read_bytes()),expected)
            self.assertFalse((run.directory/"drive-capture-complete.json").exists())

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
        struct.pack_into("<IH",stop,4,guard.token,1)
        struct.pack_into("<I",stop,16,deadline)
        struct.pack_into("<I",stop,24,deadline)
        stop[10:12]=bytes((4,2))
        guard.read.side_effect=[stop,b"\0"]
        guard.sample.side_effect=[
            dict(tick=deadline+dt,motor_tick=deadline+dt-100,rotor=rotor,
                 output_raw=4095,applied_pwm=applied,pwm_tick=deadline-299000 if applied else deadline,
                 pwm_seq=1 if applied else 2)
            for dt,rotor,applied in [(-60000,100,-20),(-25000,102,-20),(70000,99,0)]]
        pose=MagicMock(angle=0)
        pose.armed_zero.return_value={"pwm_seq":0}
        endpoint,positions=pulse(run,"test",20,pose)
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
            pulse(SimpleNamespace(arm=lambda:guard),"guard",10,MagicMock(angle=100))
        guard.__exit__.assert_called_once()

    def test_fixed_return_center_preserves_the_travel_guard(self):
        servo=Servo()
        session=SimpleNamespace(serial=servo, lock=threading.RLock())
        with tempfile.TemporaryDirectory() as tmp, patch.object(workflow.profiles,"_read",return_value={"uid":servo.uid,"generation":1,"payload_hex":(bytes((1,1,6,24,5,12))+bytes(258)).hex()}), \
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

    def test_guided_fixture_tests_use_the_confirmed_arc_and_act_only_on_the_selected_stage(self):
        servo=Servo()
        profile=dict(uid=servo.uid,generation=8,payload_hex=(bytes([1,1,6,24,5,12,100])+bytes(257)).hex())
        profile["crc32"]=zlib.crc32(bytes.fromhex(profile["payload_hex"]))
        servo.profile=profile
        dev=dict(uid=servo.uid,timed=2,clock=6_000_000,caps=18,board=1,motor=1,output=2)
        session=SimpleNamespace(lock=threading.RLock(),closed=threading.Event(),serial=servo,selected=3,
                                scanning=False,devices={3:dev},trace=Trace(2048))
        joint=dict(native_frame="0000ff0f0c5400",min_count=980,max_count=1020)
        for test,extra,bounds in (("fixed_output",{},(998,1002,40)),
                                  ("returns",dict(fixture="mounted",supported_load=True,radius_counts=17),(983,1017,120))):
            args=dict(guided=True,test_stage=test,ready=True,uid=servo.uid,id=3,request_id=test,**extra)
            servo.position=servo.goal=1000.
            def fixed_measure(run):
                self.assertEqual(run.metrics["fixed_pwm_ceiling"],40)
                run.metrics["fixed_output"]=dict(levels=[dict(pwm=10,pairs_motor_counts=[12,11,12])])
            with self.subTest(test=test),tempfile.TemporaryDirectory() as tmp,patch.dict(os.environ,STS_STUDIO_HOME=tmp), \
                    patch("calibration_motion.time",servo),patch("device.read_registers",servo.read), \
                    patch("device.send_write",servo.write),patch("profile_transactions._read",return_value=profile), \
                    patch("profile_transactions.read_registers",servo.read), \
                    patch("joint_reference.loaded",return_value=joint),patch("fixed_output.measure",side_effect=fixed_measure) as fixed:
                workflow.execute(session,"calibrate",args)
                run=session.calibration_run
                run.thread.join(5)
                self.assertEqual(run.view["state"],"completed",run.view["message"])
                self.assertEqual((run.lo,run.hi,run.cap),bounds)
                self.assertEqual(list(run.guide.steps),["preflight",test,"verify"])
                self.assertEqual(fixed.call_count,int(test=="fixed_output"))
                self.assertEqual(run.metrics["device_readback"]["torque"],0)
                if test=="fixed_output":
                    self.assertFalse(servo.log)
                else:
                    self.assertEqual(servo.log.count(2),12)

    def test_guided_fixture_parameters_are_scoped_and_confirmed_before_motion(self):
        servo=Servo()
        session=SimpleNamespace(serial=servo,selected=3,scanning=False,
                                devices={3:dict(uid=servo.uid,timed=2,clock=6_000_000,caps=63,board=1,motor=1,output=2)})
        args=dict(id=3,uid=servo.uid,request_id="invalid",guided=True,ready=True)
        for opts in (dict(test_stage="encoders",radius_counts=17),dict(test_stage="returns",radius_counts=True),
                     dict(test_stage="fixed_output",radius_counts=2),dict(test_stage="returns",radius_counts=101),
                     dict(test_stage="returns",fixture="fixed_output"),dict(test_stage="returns",supported_load=True),
                     dict(test_stage="returns",fixture="mounted",supported_load=1,radius_counts=17),
                     dict(test_stage="returns",fixture="mounted",supported_load=True)):
            with self.subTest(opts=opts),self.assertRaises(ValueError):
                workflow.execute(session,"calibrate",dict(args,**opts))
        self.assertFalse(servo.log)

    def test_rejected_motor_fit_preserves_acquisition_and_terminates_an_advanced_sequence(self):
        session=SimpleNamespace(lock=threading.RLock(),closed=threading.Event())
        fault=workflow.MotorFitRejected([dict(pwm=40,pole=-.12,interval_s=.008)])
        for stage in ("drive","sequence"):
            with self.subTest(stage=stage),tempfile.TemporaryDirectory() as root:
                run=workflow.Run(session,{},1,Servo.uid,stage,"bare",32)
                run.directory=Path(root)/run.id
                run.active={"uid":Servo.uid,"generation":1,"payload_hex":(bytes([1,1,6,24,5,12,0])+bytes(257)).hex()}
                levels=list(range(60,44,-1))
                run.center,run.lo,run.hi=1000,968,1032
                def working(unit,save):
                    unit.metrics["drive_range"]=dict(state="qualified",levels=levels,
                        probes=[dict(level=60,working=True,late_increments_motor_counts=[300,300]) for _ in range(4)])
                    return levels
                with patch.object(run,"preflight"),patch.object(run,"final_drive_recenter") as park, \
                     patch.object(run,"check_drive_release") as released, \
                     patch("drive_range.measure",side_effect=working), \
                     patch.object(run,"drive_level",return_value=[]) as record,patch.object(run,"sample_periods",return_value=(.0005,.001)), \
                     patch("calibration_workflow.motor_model",side_effect=fault),patch.object(run,"finish") as readback, \
                     patch.object(run,"interrupted_readback") as retained, \
                     patch.object(run,"rotor") as rotor,patch.object(run,"return_report") as returns:
                    run.worker()
                self.assertEqual(record.call_count,run.drive_total)
                self.assertEqual(record.call_count,4*len(levels))
                long_blocks=[call for call in record.call_args_list if len(call.args)>4]
                self.assertEqual(len(long_blocks),4*len(levels))
                for call in long_blocks:
                    level,signs,_,_,duration=call.args
                    self.assertIn(level,levels)
                    self.assertEqual((duration,len(signs),sum(signs)),(84,12,0))
                    self.assertTrue(all(a==-b for a,b in zip(signs,signs[1:])))
                self.assertEqual(readback.call_count,int(stage=="drive"))
                self.assertEqual(retained.call_count,int(stage=="sequence"))
                if stage=="drive":
                    released.assert_called_once_with(968,1032)
                    park.assert_not_called()
                rotor.assert_not_called()
                returns.assert_not_called()
                report=json.loads((run.directory/"motor-model.json").read_text())
                self.assertEqual(report["status"],"rejected")
                self.assertEqual(report["invalid_poles"][0]["pwm"],40)
                self.assertEqual(run.view["metrics"]["motor_model"],report)
                self.assertIn("PWM 40",run.view["message"])
                self.assertEqual(run.view["state"],"rejected")
                self.assertIsNone(run.candidate)

    def test_drive_accounts_for_delayed_ack_and_device_clock_wrap(self):
        from calibration_motion import Motion
        from unittest.mock import Mock
        motion=Mock()
        motion.seq,motion.token=0,5
        motion.run.metrics={'motor_start_conditions':{'late':{}}}
        motion.confirm_drive_start.return_value=[dict(motor_tick=0,pwm_seq=0)]
        status=bytearray(32)
        now=0xfffff000
        # 52 ms elapsed since the edge, leaving 8 ms on the servo.
        struct.pack_into("<II",status,12,now,(now+48_000)&0xffffffff)
        motion._command.return_value=status
        with patch("calibration_motion.time.monotonic",side_effect=[10.,10.052,10.053]):
            with self.assertRaisesRegex(workflow.drive_range.UnsettledStart,"No driven sample"):
                Motion.excitation(motion,48,[1],"late")
        motion.sample.assert_not_called()

    def test_long_sweep_waits_for_actual_settling_without_relaxing_tolerance(self):
        from calibration_motion import Motion
        for extension,arrives,passes in [(0,2.5,False),(2,2.5,True),(2,9,False)]:
            with self.subTest(extension=extension,arrives=arrives):
                now=[0.]
                motion=MagicMock(spec=Motion)
                motion.position_status_size=Motion.position_status_size
                motion.run=SimpleNamespace(lo=990,hi=1100,metrics={})
                motion.origin,motion.seq,motion.token,motion.last_renewal=1000,0,12,0
                motion.settled=lambda rows,goal: Motion.settled(motion,rows,goal)
                motion.read.side_effect=lambda *_:struct.pack("<4sIHBB",b"SM\1\0",motion.token,motion.seq,2,0)+bytes(20)
                def sample(*_):
                    now[0]+=.01
                    pos=1000 if now[0]<.02 else (1080 if now[0]>arrives else 1077)
                    return dict(native=pos,output_tick=int(now[0]*6e6),output_raw=pos)
                motion.sample.side_effect=sample
                with patch("calibration_motion.time.monotonic",side_effect=lambda:now[0]):
                    if passes:
                        rows=Motion.move(motion,1080,80,"sweep",settling_extension_s=extension)
                        self.assertGreaterEqual(rows[-1]["output_tick"]/6e6,arrives+.15)
                        self.assertLess(now[0],3.1)
                    else:
                        with self.assertRaisesRegex(ValueError,"settle within two counts"):
                            Motion.move(motion,1080,80,"sweep",settling_extension_s=extension)
                        self.assertEqual(motion.run.metrics["last_failed_endpoint"]["final_error_counts"],-3)

    def test_only_owned_pulse_deadline_allows_one_fresh_attempt(self):
        from calibration_motion import Motion, PulseExpired
        import contextlib
        servo=Servo()
        shared=SimpleNamespace(serial=servo,selected=3,closed=threading.Event(),lock=threading.RLock())
        run=workflow.Run(shared,{},3,servo.uid,"drive","bare",32)
        motion=Motion(run,io.StringIO())
        motion.token,motion.seq=1234,7
        motion.arm_deadline=1_500_000
        for token,seq,result,state,reason,can_retry in (
                (1234,6,4,4,2,True),(1234,7,0,4,2,True),(1234,5,4,4,2,False),
                (1234,6,4,4,3,False),(1234,6,4,4,5,False),(888,6,4,4,2,False)):
            reply=struct.pack("<3sBIHBBIIHHIHH",b"SM\x01",result,token,seq,state,reason,
                              2_200_000,2_000_000,1000,1000,2_000_001,980,1020)
            with patch("device.send_write"),patch("device.read_registers",return_value=reply):
                with self.assertRaises(ValueError) as caught:
                    motion._command(b"",3)
                self.assertEqual(isinstance(caught.exception,PulseExpired),can_retry)

        guard=MagicMock()
        guard.excitation.side_effect=[PulseExpired(),["fresh"]]
        run.lo,run.center,run.hi=968,1000,1032
        run.metrics['drive_range']=dict(state='qualified',levels=[48],
            probes=[dict(level=48,working=True,late_increments_motor_counts=[300]) for _ in range(4)])
        with patch.object(run,"recenter") as recenter,patch.object(run,"arm",side_effect=lambda:contextlib.nullcontext(guard)):
            self.assertEqual(run.drive_level(48,[1,-1],"level",0),["fresh"])
            recenter.assert_not_called()
            self.assertEqual([c.args[2] for c in guard.excitation.call_args_list],["level-attempt-1","level-attempt-2"])
            guard.excitation.side_effect=PulseExpired()
            with self.assertRaisesRegex(PulseExpired,"twice"):run.drive_level(48,[1],"level",0)
            recenter.assert_not_called()
            guard.excitation.side_effect=ValueError("travel")
            with self.assertRaisesRegex(ValueError,"travel"):run.drive_level(48,[1],"level",0)
            recenter.assert_not_called()

    def test_motor_rest_retry_releases_each_attempt_and_never_reuses_its_waveform(self):
        import contextlib
        events=[]
        guard=MagicMock()
        report=dict(state='qualified',levels=[48],probes=[dict(level=48,working=True,late_increments_motor_counts=[300]) for _ in range(4)])
        run=SimpleNamespace(recenter=lambda **kw:events.append('center'),metrics={'drive_range':report},
                            lo=968,center=1000,hi=1032,drive_total=2,progress=lambda *a,**k:None)
        @contextlib.contextmanager
        def arm():
            events.append('arm')
            try:
                yield guard
            finally:
                events.append('release')
        run.arm=arm
        failed=workflow.drive_range.UnsettledStart('moving')
        for repeats in ([failed,['verified']], [failed,failed]):
            events.clear()
            guard.excitation.reset_mock()
            guard.excitation.side_effect=repeats
            if isinstance(repeats[-1],Exception):
                with self.assertRaisesRegex(workflow.drive_range.UnsettledStart,'moving'):
                    workflow.Run.drive_level(run,48,[1],'level',0)
            else:
                self.assertEqual(workflow.Run.drive_level(run,48,[1],'level',0),['verified'])
            self.assertEqual(events,['arm','release']*2)
            self.assertEqual([c.args[2] for c in guard.excitation.call_args_list],['level-attempt-1','level-attempt-2'])

    def test_retryable_position_expiry_requires_an_owned_keepalive(self):
        from calibration_motion import Motion, PositionLeaseExpired
        servo=Servo()
        shared=SimpleNamespace(serial=servo,selected=3,closed=threading.Event(),lock=threading.RLock())
        run=workflow.Run(shared,{},3,servo.uid,"returns","bare",32)
        motion=Motion(run,io.StringIO())
        motion.token,motion.seq=1234,7
        motion.arm_deadline=1_500_000
        for opcode,token,reason,retry in ((4,1234,2,True),(2,1234,2,False),(4,777,2,False),(4,1234,3,False)):
            reply=struct.pack("<3sBIHBBIIHHIHH",b"SM\x01",4,token,6,4,reason,
                              2_200_000,2_000_000,1000,1000,2_000_001,980,1020)
            with patch("device.send_write"),patch("device.read_registers",return_value=reply):
                with self.assertRaises(ValueError) as caught:
                    motion._command(bytes([opcode]),2)
                self.assertEqual(isinstance(caught.exception,PositionLeaseExpired),retry)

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
                devices={3:dict(uid=servo.uid,timed=2,clock=6_000_000,caps=63,board=1,motor=1,output=2)},
                trace=Trace(2048))
        args=dict(id=3,stage="returns",radius_counts=32,request_id="run-once")
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ,STS_STUDIO_HOME=tmp), \
             patch("calibration_motion.time",servo), patch("device.read_registers",servo.read), \
             patch("holding_evidence.collect",return_value=dict(state="clear")) as holding, \
             patch("device.send_write",servo.write), patch("profile_transactions._read",return_value=profile):
            first=workflow.execute(session,"calibrate",args)
            session.calibration_run.thread.join(8)
            end=workflow.status(session)
            self.assertEqual(end["state"],"completed",end["message"])
            holding.assert_called_once()
            self.assertEqual(session.trace.view()["output_frame"], "servo")
            self.assertEqual(end["metrics"]["returns"]["status"],"external_reference_required")
            self.assertEqual(servo.torque,0)
            self.assertEqual(servo.log.count(1),servo.log.count(5))
            self.assertEqual(servo.log.count(2),12)
            self.assertEqual(workflow.execute(session,"calibrate",args)["run_id"],first["run_id"])
            record=json.loads((Path(end["directory"])/"result.json").read_text())
            self.assertEqual(record["id"],3)

    def test_unqualified_fixtures_rejected_before_any_command(self):
        session=SimpleNamespace(serial=object(),selected=3,scanning=[],devices={3:dict(timed=2,clock=6_000_000,caps=63,board=1,motor=1,output=2)})
        for args in (dict(stage="rotor",fixture="mounted"),dict(stage="returns",fixture="mounted")):
            with self.assertRaisesRegex(ValueError,"supported load"):
                workflow.execute(session,"calibrate",dict(args,id=3,request_id="preflight"))

    def test_output_only_wizard_requires_clearance_and_runs_only_the_selected_stages(self):
        servo=Servo()
        dev=dict(uid=servo.uid,timed=2,clock=6_000_000,caps=63,board=1,motor=1,output=2,output_correction=True,as5600_diagnostics=True)
        session=SimpleNamespace(serial=servo,selected=3,devices={3:dev},lock=threading.RLock(),
                                closed=threading.Event(),scanning=[])
        args=dict(id=3,uid=servo.uid,guided=True,ready=True,output_only=True,full_turn_output=True,request_id="output")
        for changes in (dict(guided=False),dict(ready=False),dict(full_turn_output=False),dict(output_only=1)):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                workflow.execute(session,"calibrate",dict(args,**changes))
        with patch.object(threading.Thread,"start"):
            workflow.execute(session,"calibrate",args)
        run=session.calibration_run
        self.assertEqual(run.stage,"output_map")
        self.assertEqual(list(run.guide.steps),["preflight","output_map","verify"])
        with tempfile.TemporaryDirectory() as tmp:
            run.directory=Path(tmp)/"output"
            def retain():
                run.metrics["output_correction"]=dict(state="retained",reason="Independent error increased.")
                run.metrics["profile_decision"]="Independent error increased."
            def final():
                run.metrics["device_readback"]=dict(generation=11,map_percent=100)
            with patch.object(run,"preflight"),patch("calibration_center.prepare_stage"),patch.object(run,"output_only",side_effect=retain) as output, \
                 patch.object(run,"finish",side_effect=final),patch.object(run,"drive") as drive, \
                 patch.object(run,"rotor") as rotor,patch("as5600_trial.measure") as trial, \
                 patch("encoder_health.measure") as encoders,patch.object(run,"return_report") as returns:
                run.worker()
            self.assertEqual(run.view["state"],"completed",run.view["message"])
            self.assertEqual(run.guide.steps["output_map"]["state"],"retained")
            output.assert_called_once()
            for skipped in (drive,rotor,trial,encoders,returns): skipped.assert_not_called()

    def test_output_only_rejects_unrelated_profile_changes_and_changed_sensor_settings(self):
        from test_profile_schemas import extended
        import profile_transactions
        session=SimpleNamespace(serial=object(),lock=threading.RLock(),closed=threading.Event())
        run=workflow.Run(session,{},1,Servo.uid,"output_map","bare",32)
        current=extended()
        run.active=dict(payload_hex=current.hex())
        candidate=bytearray(profile_transactions.convert(current,3))
        candidate[7]|=4
        candidate[278]=1
        run.metrics["output_correction"]=dict(state="candidate",reason="Independent fit passed.")
        wrong=bytearray(candidate)
        wrong[4]+=1
        with patch.object(run,"sensor_conf",return_value=0),patch("calibration_models.output_candidate",return_value=bytes(wrong)), \
             patch.object(run,"compare_candidate") as compare,self.assertRaisesRegex(ValueError,"another profile setting"):
            run.output_only()
        compare.assert_not_called()
        with patch.object(run,"sensor_conf",side_effect=[0,4]),patch("calibration_models.output_candidate",return_value=bytes(candidate)), \
             patch.object(run,"compare_candidate",side_effect=lambda p:setattr(run,"candidate",p)), \
             self.assertRaisesRegex(ValueError,"configuration changed"):
            run.output_only()

    def test_full_sequence_reads_the_output_sensor_before_commit_and_after_readback(self):
        import commissioning
        import profile_transactions as profiles
        from test_profile_schemas import extended
        base=extended()
        candidate=bytearray(profiles.convert(base,3))
        candidate[7]|=4
        candidate[288]=2
        new=bytes(candidate)
        old=dict(uid=Servo.uid,generation=12,payload_hex=base.hex(),as5600_diagnostics=True)
        saved=dict(old,generation=13,payload_hex=new.hex())
        session=SimpleNamespace(serial=object(),lock=threading.RLock(),closed=threading.Event())
        for readings in ([4,0],[4,4,0],[4,4,4]):
            with self.subTest(readings=readings),tempfile.TemporaryDirectory() as tmp:
                run=workflow.Run(session,{},1,Servo.uid,"sequence","bare",32)
                run.directory,run.active=Path(tmp),old
                run.metrics["output_correction"]=dict(state="candidate",reason="Independent fit passed.")
                def accept(payload):
                    run.candidate=payload
                    run.tx=17
                with patch.object(run,"sensor_conf",side_effect=readings),patch.object(run,"compare_candidate",side_effect=accept), \
                        patch("calibration_models.output_candidate",return_value=new),patch.object(profiles,"_read",return_value=old), \
                        patch.object(profiles,"commit_candidate",return_value=saved) as commit, \
                        patch.object(workflow.device,"read_registers",side_effect=lambda p,n,a,l:bytes([int(a==55)])):
                    if 0 in readings:
                        with self.assertRaisesRegex(ValueError,"configuration changed"):
                            commissioning.qualify_output(run)
                        self.assertEqual(run.metrics["output_correction"]["state"],"inconclusive")
                    else:
                        commissioning.qualify_output(run)
                        self.assertEqual(run.metrics["output_correction"]["state"],"verified")
                        self.assertEqual(run.active["generation"],13)
                    self.assertEqual(commit.call_count,int(readings[1]==4))
                    self.assertEqual(run.metrics["output_sensor_configuration"]["before_commit"],readings[1])
                    if len(readings)==3:
                        self.assertEqual(run.metrics["output_sensor_configuration"]["after"],readings[2])

    def test_full_sequence_retained_output_reports_its_own_reason_with_legacy_support(self):
        from commissioning import qualify_output
        from test_profile_schemas import extended
        session=SimpleNamespace(serial=None)
        run=workflow.Run(session,{},1,Servo.uid,"sequence","bare",32)
        original=extended()
        run.active=dict(payload_hex=original.hex(),as5600_diagnostics=False)
        run.metrics.update(profile_decision="Stale rotor decision.",output_correction=dict(state="retained",reason="No independent gain."))
        with patch("calibration_models.output_candidate",return_value=original),patch.object(run,"sensor_conf") as read:
            qualify_output(run)
        self.assertEqual(run.metrics["profile_decision"],"No independent gain.")
        self.assertEqual(run.metrics["output_sensor_configuration"]["state"],"unavailable")
        read.assert_not_called()

    def test_output_map_comparison_scores_both_runs_with_identical_reference_and_zero(self):
        from test_profile_schemas import extended
        import profile_transactions
        run=workflow.Run(SimpleNamespace(serial=None),{},1,Servo.uid,"output_map","bare",32)
        original=extended()
        run.active=dict(payload_hex=original.hex())
        proposed=bytearray(profile_transactions.convert(original,3))
        proposed[7]|=4
        proposed[272:400]=bytes([1])*128
        run.staged_payload=bytes(proposed)
        run.center,run.amplitude,run.output_zero,run.cap=1000,12,85,120
        def legs(origin_shift):
            samples=[dict(tick=i*60_000,output_tick=(i*60_000-900)&0xffffffff,applied_pwm=3,pwm_tick=0,pwm_seq=1,
                          native=1001+origin_shift,output_raw=1086) for i in range(24)]
            return [samples]*4
        with patch.object(run,"sweep",side_effect=[legs(0),legs(1)]):
            a=run.returns("compare-1-active")
            b=run.returns("compare-2-candidate")
        self.assertEqual(a,b)
        self.assertAlmostEqual(a["above"]["mean_abs_counts"],.75)
        self.assertEqual(a["above"]["raw_final_counts"],1001)
        for side in ("above","below"):
            self.assertEqual({k:v["state"] for k,v in a[side]["terminal_effort"].items()},
                             {"departure":"clear","return":"clear"})
        self.assertEqual(run.metrics["center_map_change_counts"],.25)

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
             patch("commissioning.checkpoint",return_value=True) as verify:
            run.directory=Path(tmp)
            run.rotor()
        candidate=profile[:2]+bytes([8,18,7])+profile[5:]
        verify.assert_called_once_with(run,"controller",candidate)
        run.center,run.amplitude=1000,12
        run.expected_profile=candidate
        guard=MagicMock()
        guard.read.return_value=b"DF\1\0"+profile[1:6]+bytes(27)+bytes([100])+bytes(3)
        with patch.object(run,"arm") as arm:
            arm.return_value.__enter__.return_value=guard
            with self.assertRaisesRegex(ValueError,"Live gains"):
                run.sweep(32,False,"candidate")
            guard.move.assert_not_called()
            guard.read.side_effect=[b"DF\1\0"+candidate[1:6]+bytes(27)+bytes([100])+bytes(3),b"MP\1\0"+bytes(20)]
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
        def trial(label,reverse,*,endpoints_only):
            self.assertFalse(endpoints_only)
            candidate_run="candidate" in label
            score=1 if candidate_run else 2
            return {s:dict(mean_abs_counts=score,rms_pwm=score,final_counts=1000,settled=True,quiet_ms=180.) for s in ("above","below")}
        with tempfile.TemporaryDirectory() as tmp, patch("profile_transactions.stage_candidate",return_value=44), \
             patch("profile_transactions.preview_candidate") as preview, patch.object(run,"returns",side_effect=trial), \
             patch("profile_transactions._read",return_value=run.active), patch("device.read_registers",servo.read), \
             patch("profile_transactions.commit_candidate",return_value=dict(run.active,generation=3,payload_hex=candidate.hex())) as commit, \
             patch("calibration_handoff.released_shafts"), patch.object(run,"arm") as arm:
            run.directory=Path(tmp)
            arm.return_value.wait_after_staging.side_effect=lambda tx:setattr(run,"ready_profile_tx",tx)
            run.compare_candidate(bytes(candidate))
            arm.return_value.wait_after_staging.assert_called_once_with(44)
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
        def trial(label,reverse,*,endpoints_only):
            self.assertFalse(endpoints_only)
            cand="candidate" in label
            return {s:dict(mean_abs_counts=(1 if s=="above" else 3) if cand else 2,rms_pwm=10,final_counts=1000,settled=True,quiet_ms=180.)
                    for s in ("above","below")}
        with tempfile.TemporaryDirectory() as tmp, patch("profile_transactions.stage_candidate",return_value=77), \
                patch("profile_transactions.preview_candidate"),patch.object(run,"returns",side_effect=trial), \
                patch.object(run,"arm") as arm:
            run.directory=Path(tmp)
            arm.return_value.wait_after_staging.side_effect=lambda tx:setattr(run,"ready_profile_tx",tx)
            run.compare_candidate(bytes([1])*264)
            arm.return_value.wait_after_staging.assert_called_once_with(77)
            self.assertIsNone(run.candidate)
            self.assertEqual(run.tx,77)  # Worker discards the staged slot on exit.
