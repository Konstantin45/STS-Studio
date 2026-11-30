import io
import json
import struct
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import device
from bare_sweep import BareSweep
from loaded_output_sweep import LoadedOutputSweep
from acquisition_recovery import AcquisitionInterrupted


class BareSweepTests(unittest.TestCase):
    def setUp(self):
        self.directory=Path(self.enterContext(tempfile.TemporaryDirectory()))
        run=SimpleNamespace(session=SimpleNamespace(serial=object()),node=1,fixture="bare",metrics={},
                            directory=self.directory,cap=120)
        self.guard=BareSweep(run,io.StringIO())
        self.guard.leg="rotor-1-1"
        self.guard.token,self.guard.seq=41,13
        self.guard.endpoint=dict(goal=1675,tick=device.MASK-20_000,bracket_ticks=10_000,
                                 lease_native=1673,motor_ticks=185511,arrived=True,accepted=False)

    def test_sensor_fault_in_post_stop_rest_keeps_only_the_existing_owned_release(self):
        for fault in (None,"foreign","sequence","missing"):
            with self.subTest(fault=fault):
                guard=self.guard
                error=AcquisitionInterrupted("one sensor error in released rest",kind="counter_changed",
                    before={"motor_errors":0,"output_errors":0},after={"motor_errors":1,"output_errors":0},context={})
                receipt=struct.pack("<3sBIHBBIIHHIHH",b"SM\1",0,guard.token+int(fault=="foreign"),
                    guard.seq+int(fault=="sequence"),4,1,11000,0,1672,1750,10000,1620,1684)
                def released():
                    guard.release_receipt=None if fault=="missing" else receipt
                with patch.object(guard,"release",side_effect=released) as release,patch.object(
                        guard,"_released_rest",side_effect=error):
                    with self.assertRaises(AcquisitionInterrupted) as caught:
                        guard.__exit__(None,None,None)
                self.assertIs(caught.exception,error)
                release.assert_called_once()  # No second STOP while handling the rest failure.
                self.assertEqual(error.release_proof,receipt if fault is None else None)
                self.assertFalse(guard.endpoint["accepted"])
                self.assertIn("sensor error",guard.endpoint["error"])

    def test_powered_arrival_preserves_local_motion_direction_and_saturation_limits(self):
        def arrival(travel,out,pwm,handler):
            self.guard.endpoint.update(output_span=out,motor_span=max(travel)-min(travel))
            return handler(self.guard,[{"applied_pwm":p} for p in pwm],[1673,1673+out],travel)
        # A single residual advance is compatible with a verified stop after release.
        self.assertTrue(arrival([-2268,-1850,-2254,-500,0],2,[67,-50],BareSweep._arrival_motion))
        self.assertFalse(self.guard.endpoint["accepted"])
        self.assertFalse(arrival([-2268,0],2,[67],LoadedOutputSweep._arrival_motion))
        for motor,out,pwm in (([-2100,-130, -2000,0],1,28),([-1,0],3,40),([-2800,0],1,40),([-1,0],1,-120)):
            with self.subTest(motor=motor,out=out,pwm=pwm):
                self.assertFalse(arrival(motor,out,[pwm],BareSweep._arrival_motion))

    def test_archived_fourth_rotor_leg_reaches_usable_start_with_residual_motor_error(self):
        g=self.guard
        g.run.lo,g.run.hi=1584,1692
        g.next_start=(1632,1644)
        g.record_rotor=True
        g.launch=(1594,-60737)
        receipt=dict(goal=1638,present=1633,lease_native=1634,motor_ticks=-1477,motor_error=2961)
        g.endpoint=dict(receipt)
        self.assertTrue(g._arrival_tracking())
        self.assertEqual((g.endpoint["output_travel_counts"],g.endpoint["motor_travel_ticks"]),(40,59260))
        self.assertFalse(LoadedOutputSweep._arrival_tracking(g))
        for change in (dict(lease_native=1631),dict(present=1645),dict(motor_ticks=-61000),
                       dict(motor_ticks=90000),dict(motor_error=100000)):
            with self.subTest(change=change):
                g.endpoint=dict(receipt,**change)
                self.assertFalse(g._arrival_tracking())
        g.launch=(1627,-13000)
        g.endpoint=dict(receipt)
        self.assertFalse(g._arrival_tracking())
        self.assertIn("full motor turn",g.settle_failure)

    def test_short_positioning_at_start_inside_overlap_is_distinct_from_rotor_capture(self):
        g=self.guard
        g.run.lo,g.run.hi=0,28
        g.next_start=(0,10)
        g.launch=(7,3200)
        g.endpoint=dict(goal=4,present=7,lease_native=7,motor_ticks=3200,motor_error=-3100)
        self.assertTrue(g._arrival_tracking())
        g.endpoint["motor_ticks"]+=10000
        self.assertFalse(g._arrival_tracking())
        g.endpoint["motor_ticks"]-=10000
        g.record_rotor=True
        self.assertFalse(g._arrival_tracking())

    def run_release(self,case="ok"):
        clock=[0.]
        wrap=device.MASK
        stop=10_000
        state=(4,2 if case=="expiry" else 1)
        status=struct.pack("<3sBIHBBIIHHIHH",b"SM\1",0,self.guard.token,self.guard.seq,*state,
                           stop+1000,0,1672,1750,stop,1620,1684)
        self.guard.release_receipt=None if case=="missing" else status
        if case=="owner": self.guard.token+=1
        def read(addr,n):
            if (addr,n)==(56,2):
                return struct.pack("<H",1676 if case=="outside" else 1673)
            self.assertEqual((addr,n),(40,1))
            return bytes([int(case=="torque")])
        self.guard.read=read
        def sample(*args):
            clock[0]+=.008
            index=round(clock[0]/.008)
            t=stop+int(clock[0]*6_000_000)+(400000 if case=="late" else 0)
            if case in ("gap","long_gap") and index>8: t+=96_000 if case=="gap" else 300_000
            if case=="device_deadline" and index>3: t+=18_000_000
            native=1673+int(index%2==0)
            rotor=185511+min(index*25,175)
            if case=="drift": rotor=185511+10*index
            if case=="coast": native=1676
            if case=="shaft": rotor=190000
            return dict(tick=t&wrap,motor_tick=(t-100)&wrap,
                        output_tick=(t-(61000 if case=="stale" else 250))&wrap,native=native,rotor=rotor,
                        output_raw=native,motor_raw=rotor%16384,motor_sample_count=(t-stop)//3000,
                        output_sample_count=(t-stop)//6000,motor_errors=0,output_errors=0,
                        pwm_seq=7+int(case=="edge" and index>5),pwm_tick=stop,applied_pwm=int(case=="pwm"))
        self.guard.sample=Mock(side_effect=sample)
        with patch("bare_sweep.time.monotonic",side_effect=lambda:clock[0]):
            self.guard.__exit__(None,None,None)

    def test_each_released_leg_needs_both_shafts_stationary_on_device_clocks(self):
        self.run_release()
        proof=self.guard.endpoint["released_stop"]
        self.assertGreaterEqual(proof["window_ms"],150.)
        self.assertLessEqual(proof["motor_span"],1)
        self.assertEqual(proof["output_span"],1)
        self.assertEqual(proof["peak_coast_motor"],175)
        self.assertTrue(self.guard.endpoint["accepted"])
        saved=json.loads((self.directory/"sweep-endpoints.jsonl").read_text())
        self.assertEqual(saved,self.guard.endpoint)
        self.assertEqual(self.guard.sample.call_args.args,("rotor-1-1-release","",0))

    def test_two_adjacent_codes_are_quiet_and_only_a_replaced_gap_needs_a_warning(self):
        self.run_release()
        self.assertNotIn("measurement_retries",self.guard.run.metrics)
        self.guard.stage="output_map"
        self.run_release("gap")
        self.assertEqual(self.guard.endpoint["released_stop"]["resolved_intervals"],1)
        self.assertNotIn("measurement_retries",self.guard.run.metrics)
        self.run_release("long_gap")
        warnings=self.guard.run.metrics["measurement_retries"]
        self.assertEqual(list(warnings),["output_map"])
        self.assertIn("58.0 ms",warnings["output_map"][0]["reason"])
        self.assertEqual(self.guard.endpoint["released_stop"]["output_span"],1)

    def test_released_native_and_raw_must_still_be_in_the_next_start_area(self):
        self.guard.next_start=(1672,1674)
        self.run_release()
        self.guard.next_start=(1672,1674)
        with self.assertRaisesRegex(ValueError,"outside the next start area"):
            self.run_release("outside")
        self.assertFalse(self.guard.endpoint["accepted"])
        self.guard.next_start=(1672,1673)
        with self.assertRaisesRegex(ValueError,"outside the next start area"):
            self.run_release()

    def test_expired_lease_coasting_or_unverified_observations_cannot_finish_the_leg(self):
        for case in ("expiry","missing","owner","late","device_deadline","drift","coast","shaft","stale","edge","pwm","torque"):
            with self.subTest(case=case):
                with self.assertRaises(ValueError):
                    self.run_release(case)
                self.assertFalse(self.guard.endpoint["accepted"])
                saved=json.loads((self.directory/"sweep-endpoints.jsonl").read_text().splitlines()[-1])
                self.assertFalse(saved["accepted"])
                self.assertTrue(saved["error"])

    def test_loaded_fixture_cannot_select_the_bare_motion_path(self):
        self.guard.run.fixture="loaded"
        with patch.object(LoadedOutputSweep,"__enter__") as arm,self.assertRaisesRegex(ValueError,"unloaded"):
            self.guard.__enter__()
        arm.assert_not_called()


if __name__=="__main__":
    unittest.main()
