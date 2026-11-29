"""Independent physical direction, late sustained movement and wizard stage gating."""
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import sys
import struct

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"host"))
import calibration_workflow as workflow
import drive_range
from calibration_motion import Motion


def frames(level,sign,motion):
    mask=2**32-1
    edge=2**32-60_000
    start=2**31-50
    rows=[]
    for ms in range(-80,0,4):
        t=(edge+ms*6000)&mask
        rows.append(dict(motor_tick=t,rotor=start,applied_pwm=0,motor_errors=0,output_errors=0))
    pulses=[]
    for ms in range(1,50,3):
        rotor=(start+sign*motion(ms)+2**31)%(2**32)-2**31
        pulses.append(dict(motor_tick=(edge+ms*6000)&mask,pwm_tick=edge,rotor=rotor,applied_pwm=sign*level))
    return rows,pulses


class DriveRangeTests(unittest.TestCase):
    def test_late_motion_in_signed_motor_ticks_excludes_one_time_take_up(self):
        for sign in (1,-1):
            args=frames(50,sign,lambda ms:60*ms)
            ok=drive_range.assess(*args,50,sign)
            self.assertTrue(ok["working"])
            self.assertEqual(ok["physical_sign"],sign)
            transient=drive_range.assess(*frames(50,sign,lambda ms:1800 if ms>3 else 0),50,sign)
            self.assertTrue(transient["moved"])
            self.assertFalse(transient["working"])
            self.assertGreaterEqual(min(ok["late_increments_motor_counts"]),138)
            slow=drive_range.assess(*frames(50,sign,lambda ms:7*ms),50,sign)
            self.assertTrue(slow["working"])
            self.assertFalse(slow["exceeds_one_output_code"])
            for travel in (lambda ms:0,lambda ms:1800 if ms>3 else 0):
                self.assertFalse(drive_range.assess(*frames(50,sign,travel),50,sign)["working"])
            with self.assertRaisesRegex(drive_range.RangeRejected,"direction"):
                drive_range.assess(*args,50,-sign)
            with self.assertRaisesRegex(drive_range.RangeRejected,"three parts"):
                drive_range.assess(args[0],args[1][:5],50,sign)

    def test_measure_uses_both_repeatable_directions_and_hard_limits(self):
        run=SimpleNamespace(cap=120,metrics={},progress=Mock())
        def probe(run,pwm,sign,repeat):
            minimum=45 if sign>0 else 40
            return dict(level=pwm,physical_sign=sign,repeat=repeat,moved=pwm>=25,working=pwm>=minimum,
                        late_increments_motor_counts=[450,450])
        with patch("drive_range.probe",side_effect=probe):
            self.assertEqual(drive_range.measure(run,Mock()),list(range(60,44,-1)))
        info=run.metrics["drive_range"]
        self.assertEqual(info["motor_threshold_pwm"],dict(positive=25,negative=25))
        self.assertEqual(info["working_threshold_pwm"],dict(positive=45,negative=40))
        self.assertEqual(info["working_pwm"],[45,60])
        self.assertTrue(drive_range.extended_safe(info,47,30))
        self.assertFalse(drive_range.extended_safe(info,47,3))
        self.assertFalse(drive_range.extended_safe(info,43,30))
        run.cap=50
        with patch("drive_range.probe",side_effect=probe):
            self.assertEqual(drive_range.measure(run,Mock()),[50,49,48,47,46,45])
        run.cap=46
        with patch("drive_range.probe",side_effect=probe),self.assertRaisesRegex(drive_range.RangeRejected,"two distinct"):
            drive_range.measure(run,Mock())
        self.assertEqual(run.metrics["drive_range"]["state"],"rejected")
        self.assertTrue(all(r["level"]<=46 for r in run.metrics["drive_range"]["probes"]))

    def test_rejection_before_any_dependent_guided_motion_or_setting(self):
        s=SimpleNamespace(lock=threading.RLock(),closed=threading.Event(),serial=None)
        r=workflow.Run(s,dict(guided=True,ready=True),1,"00"*12,"sequence","bare",32)
        def stage(key,op):
            if key=="range": r.metrics["motor_model"]=dict(status="rejected",qualified_for_control=False,reason="Wrong sign")
        with tempfile.TemporaryDirectory() as folder, patch.object(r,"perform",side_effect=stage) as perform, \
             patch.object(r,"interrupted_readback") as final,patch.object(r,"finish") as commit:
            r.directory=Path(folder)/"run"
            r.worker()
            self.assertEqual(r.view["state"],"rejected")
            self.assertEqual([c.args[0] for c in perform.call_args_list],["preflight","encoders","output_filter","range"])
            final.assert_called_once()
            commit.assert_not_called()

    def test_model_gate_requires_both_heldout_range_and_local_drive_polarity(self):
        levels=list(range(45,61))
        m=dict(validation_method="free_running_pwm",stable_on_levels=True,
               validation=[dict(level=l,samples=120) for l in levels],
               local_response=[dict(level=l,input_gain=2.,decay_per_s=30.) for l in levels],
               validation_bands=[dict(improves_baseline=True) for _ in range(3)])
        self.assertIsNone(drive_range.model_rejection(m,levels,(.0005,.001)))
        for invalid,reason in ((dict(local_response=[dict(level=l,input_gain=-1.,decay_per_s=30.) for l in levels]),"polarity"),
                               (dict(validation_bands=[dict(improves_baseline=False)]*3),"baseline"),
                               (dict(validation=m["validation"][1:]),"every working")):
            self.assertIn(reason,drive_range.model_rejection(dict(m,**invalid),levels,(.0005,.001)))

    def test_high_measured_level_uses_short_device_leases_and_remaining_native_travel(self):
        motor=Mock(seq=0,token=7,origin=32)
        info=dict(state="qualified",levels=list(range(45,61)),
                  probes=[dict(level=60,working=True,late_increments_motor_counts=[500,500]) for _ in range(4)])
        motor.run=SimpleNamespace(lo=0,hi=64,metrics={"drive_range":info})
        ack=bytearray(32)
        struct.pack_into("<II",ack,12,3000,363000)
        motor._command.return_value=ack
        with patch("calibration_motion.time.monotonic",side_effect=(i/100 for i in range(100))):
            Motion.excitation(motor,60,[1,-1],"test",dwell_ms=84)
        commands=[struct.unpack("<BIHhH",c.args[0]) for c in motor._command.call_args_list]
        self.assertEqual([c[3:] for c in commands],[(60,60)]*3+[(-60,60)]*3)
        motor.origin=3
        with self.assertRaisesRegex(ValueError,"travel"):
            Motion.excitation(motor,60,[1,-1],"test",dwell_ms=84)
