"""Timed DS2 and AS5600 commissioning, including failure and restoration paths."""
import io
from pathlib import Path
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from test_workflow import Servo, workflow, Trace
import as5600_trial as trial
import encoder_health as health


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

    def write(self,port,node,addr,data):
        if addr!=0xAB:
            return super().write(port,node,addr,data)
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

    def test_unhealthy_field_blocks_first_motor_command(self):
        self.board.status=0x10
        with self.assertRaisesRegex(ValueError,"field check failed"):
            health.measure(self.run)
        self.assertEqual(self.board.log,[])
        self.assertEqual(self.run.metrics["encoder_health"]["sensors"]["output"]["state"],"fault")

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
             patch("profile_transactions.commit_candidate",side_effect=commit):
            self.run.finish()
        discard.assert_called_once_with(self.board,3,111,Servo.uid)
        report=self.run.metrics["as5600"]
        self.assertEqual((report["state"],report["generation"],report["active_conf"]),("applied",10,self.board.base_conf))


if __name__=="__main__":
    unittest.main()
