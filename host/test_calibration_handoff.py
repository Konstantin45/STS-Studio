"""Exercise the normal read-only handoffs using the two device clocks and an addressed fake."""
import io
import struct
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import calibration_handoff
import calibration_workflow as workflow
import loaded_output
import output_returns
from calibration.tests.test_workflow import Servo
from traces import Trace


class ShaftServo(Servo):
    def __init__(self, condition):
        super().__init__()
        self.condition = condition
        self.samples = 0

    def read(self, port, node, address, length):
        raw = bytearray(super().read(port, node, address, length))
        if address == 0xa1:
            self.samples += 1
            motor = int.from_bytes(raw[44:48], "little")
            if self.condition == "moving_motor":
                motor += 520*self.samples  # Fixed AS and R56, 10,400 motor counts in 80 ms.
            struct.pack_into("<IH", raw, 44, motor, motor % 16384)
            angle = int.from_bytes(raw[50:52], "little")
            struct.pack_into("<H", raw, 50, angle + self.samples%2)
            if self.condition == "stale_motor":
                struct.pack_into("<I", raw, 20, 100)
        elif address == 40 and length == 27 and self.condition == "pending":
            raw[24] = 1
        return bytes(raw)


class HandoffTests(unittest.TestCase):
    def setup_run(self, condition):
        servo = ShaftServo(condition)
        session = SimpleNamespace(serial=servo, selected=3, closed=threading.Event(),
                                  lock=threading.RLock(), trace=Trace(2048))
        run = workflow.Run(session, {}, 3, servo.uid, "returns", "bare", 32)
        run.lo,run.center,run.hi,run.amplitude=968,1000,1032,12
        run.native_limits,run.output_zero,run.stream=(0,4095),84,io.StringIO()
        run.active=dict(uid=servo.uid,generation=7,payload_hex=bytes(264).hex())
        run.directory=Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch("device.read_registers",servo.read))
        self.enterContext(patch("profile_transactions._read",return_value=run.active))
        return run,servo

    def test_arrival_at_exact_target_still_needs_two_released_quiet_axes(self):
        for condition,passed in (("adjacent",True),("moving_motor",False),("stale_motor",False),("pending",False)):
            with self.subTest(condition=condition):
                run,servo=self.setup_run(condition)
                if passed:
                    output_returns.visit(run,1000)
                else:
                    with self.assertRaises(ValueError):
                        output_returns.visit(run,1000)
                self.assertEqual(run.metrics["return_positioning"][0]["state"],"verified" if passed else "unverified")
                self.assertEqual((run.lo,run.center,run.hi),(968,1000,1032))
                self.assertEqual(servo.log,[])

    def test_standalone_verify_distinguishes_verified_profile_from_unsettled_motor(self):
        run,servo=self.setup_run("moving_motor")
        with self.assertRaisesRegex(ValueError,"generation 7 was verified.*released-shaft"):
            run.finish()
        final=run.metrics["final_verification"]
        self.assertEqual((final["profile_state"],final["generation"],final["shafts"]["state"]),("verified",7,"unverified"))
        self.assertGreater(final["shafts"]["rest_windows"][-1]["motor_span"],10400)
        self.assertEqual(servo.log,[])

    def test_moving_motor_blocks_first_or_retry_positioning_command(self):
        for prepare in (lambda r: output_returns.visit(r,1012),output_returns.prepare_retry):
            with self.subTest(prepare=prepare):
                run,servo=self.setup_run("moving_motor")
                run.start_port=servo
                with self.assertRaisesRegex(ValueError,"Both released shafts"):
                    prepare(run)
                self.assertGreater(servo.samples,100)
                self.assertEqual(servo.log,[])

    def test_changing_load_cannot_confirm_readiness_until_motor_and_output_are_quiet(self):
        for condition,passed in (("adjacent",True),("moving_motor",False)):
            with self.subTest(condition=condition):
                run,servo=self.setup_run("adjacent")
                run.guide=SimpleNamespace(stage_start=0,deadline=None)
                run.fixture="constant_torque"
                run.lo,run.hi=20,80  # The user put the load at 1000 while released.
                report=dict(nominal_torque_nm=.1,confirmations=[])
                event=threading.Event()
                def acknowledge(timeout):
                    servo.condition=condition
                    return True
                event.wait=acknowledge
                with patch.object(loaded_output,"released",return_value=1000),patch.object(
                        loaded_output.threading,"Event",return_value=event):
                    if passed:
                        loaded_output.wait_load(run,"negative",report)
                    else:
                        with self.assertRaisesRegex(ValueError,"Both released shafts"):
                            loaded_output.wait_load(run,"negative",report)
                self.assertEqual(len(report["confirmations"]),int(passed))
                phase=report["load_settling"]["negative"]
                self.assertEqual(phase["before_handling"]["state"],"verified")
                self.assertEqual(phase["after_confirmation"]["state"],"verified" if passed else "unverified")
                self.assertEqual((run.lo,run.hi),(20,80))
                self.assertEqual(servo.log,[])

    def test_positioning_requires_own_stop_and_an_entire_post_stop_interval(self):
        run,servo=self.setup_run("adjacent")
        servo.token,servo.seq,servo.state,servo.reason=27,4,4,1
        guard=SimpleNamespace(token=27,seq=4,release_receipt=servo.read(servo,3,0xa5,32),errors=None)
        with self.subTest("valid"):
            detail={}
            calibration_handoff.released_shafts(run,"post-stop",detail,area=(989,1011),positioning=guard)
            self.assertEqual(detail["rest_windows"][-1]["output_span"],1)
            self.assertTrue(989<=min(detail["observed_counts"])<=max(detail["observed_counts"])<=1011)
            self.assertGreater(detail["first_post_stop"]["motor_tick"],detail["stop_tick"])
        guard.token=28
        with self.assertRaisesRegex(ValueError,"own STOP"):
            calibration_handoff.released_shafts(run,"foreign",{},area=(989,1011),positioning=guard)
        self.assertEqual(servo.log,[])

    def test_first_acquisition_before_stop_is_excluded_on_both_axes(self):
        run,servo=self.setup_run("adjacent")
        stop=100_000
        status=bytearray(32)
        status[:4]=b"SM\1\0"
        struct.pack_into("<IHBB",status,4,27,4,4,1)
        struct.pack_into("<I",status,24,stop)
        guard=SimpleNamespace(token=27,seq=4,release_receipt=bytes(status),errors=None)
        def frame(tick,motor,output):
            return dict(tick=tick,motor_tick=motor,output_tick=output)
        windows=[[frame(stop+1,stop-60,stop),frame(stop+150_000,stop+150_000,stop+149_950),
                  frame(stop+2_500_000,stop+2_499_990,stop+2_499_980)],
                 [frame(stop+2_501_000,stop+2_500_890,stop+2_500_990),
                  frame(stop+5_000_000,stop+4_999_890,stop+4_999_990)]]
        def capture(*args):
            return windows.pop(0),[1000]
        end=bytearray(status)
        struct.pack_into("<I",end,12,stop+5_000_100)
        with patch("released_condition.stationary_window",side_effect=capture) as observed,patch.object(
                calibration_handoff,"idle_guard",side_effect=[status,end]):
            detail={}
            calibration_handoff.released_shafts(run,"post-stop",detail,area=(989,1011),positioning=guard)
        self.assertEqual(observed.call_count,2)  # First capture has only 391.7 ms of valid coverage.
        self.assertEqual(detail["first_post_stop"],dict(motor_tick=stop+2_500_890,output_tick=stop+2_500_990))
        self.assertEqual(servo.log,[])
