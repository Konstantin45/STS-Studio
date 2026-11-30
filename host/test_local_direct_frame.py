"""Bounded drive preparation shares the raw frame of full-turn direct PWM."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import drive_range
from calibration_motion import direct_native_frame


class LocalDirectFrameTests(unittest.TestCase):
    def recorded_start(self,raw_origin=2203):
        # Run 684eb251... last released and rejected zero are exact archive rows.
        # Its rejected ARM was not archived. Test BOTH raw origins consistent
        # with native = raw - 86, with a separately acquired fresh bracket.
        quiet=dict(tick=3404897876,motor_tick=3404896027,rotor=40439,output_tick=3404894246,
            output_raw=2203,motor_raw=7671,native=2118,pwm_tick=3403696375,pwm_seq=45127,
            applied_pwm=0,motor_sample_count=3997877,output_sample_count=1999057,motor_errors=1,output_errors=1)
        bracket=dict(verified=True,released_tick=quiet["tick"],register_native=2117,canonical=[2118,2117,2118],
            raw=[2202,2203],before_tick=3404920000,after_tick=3404950000)
        rows=[dict(quiet,tick=3404873715,output_raw=2202,native=2117),dict(quiet,native_bracket=bracket)]
        zero=dict(quiet,tick=3405187428,motor_tick=3405186551,output_tick=3405182252,
            output_raw=2202,native=2116,motor_sample_count=3997974,output_sample_count=1999105)
        guard=SimpleNamespace(origin=raw_origin-86,raw_origin=raw_origin,arm_status_tick=3405100000,
            errors=dict(motor_errors=1,output_errors=1))
        run=SimpleNamespace(lo=2058,hi=2148,cap=60,output_zero=85,
            measurement_setup=dict(label="drive",direct_pwm_only=True),
            metrics=dict(pwm_start_errors=[1,1],drive_range=dict(
                capture_window=dict(origin_policy="released_pose_v1"),
                probes=[dict(level=60,working=True,physical_sign=-1,displacement_motor_counts=5000,
                             signed_output_travel_counts=3,start_excursion_counts=6)])))
        rest=dict(native=2118,motor_phase=7671,released_output_counts=[2117,2118],native_bracket=bracket)
        return run,guard,rows,zero,rest

    def test_684_preparation_compares_same_raw_frame_before_command(self):
        for raw_origin in (2202,2203):
            with self.subTest(raw_origin=raw_origin):
                run,guard,rows,zero,rest=self.recorded_start(raw_origin)
                self.assertTrue(direct_native_frame(run))
                def pulse(run,level,sign,width,label,*,before):
                    before(guard,zero)
                    raise RuntimeError("ready for independently bounded PWM")
                with patch.object(drive_range,"released_pulse",side_effect=pulse), \
                        self.assertRaisesRegex(RuntimeError,"ready for independently bounded PWM"):
                    drive_range.prepare_launch(run,(2097,2109),"684-local",initial=(rows,rest,0),required_bounds=(2095,2111))
                proof=run.metrics["last_pwm_start_check"]
                self.assertEqual(proof["state"],"verified")
                self.assertEqual((proof["motor_change_ticks"],proof["released_canonical"],proof["zero_canonical"]),(0,[2117,2118],2117))
                self.assertEqual((proof["zero_native"],proof["arm_native"]),(2116,raw_origin-86))

    def test_local_capture_requires_independent_released_native_bracket(self):
        run,guard,rows,zero,rest=self.recorded_start()
        rows[-1].pop("native_bracket")
        with self.assertRaisesRegex(drive_range.UnsettledStart,"register bracket"):
            drive_range.checked_direct_start(run,guard,rows,zero,0,"missing-bracket")

    def test_actual_motion_or_invalid_evidence_still_rejects_before_pwm(self):
        for changes,reason in ((dict(output_raw=2201,native=2115),"AS readings"),
                (dict(rotor=40448,motor_raw=7680),"motor moved"),
                (dict(pwm_seq=45128),"PWM edge"),(dict(output_errors=2),"error counters"),
                (dict(output_tick=3405000000),"stale"),(dict(motor_sample_count=3997877),"clock"),
                (dict(native=2114),"coordinates disagree")):
            run,guard,rows,zero,_=self.recorded_start()
            with self.subTest(changes=changes),self.assertRaisesRegex(ValueError,reason):
                drive_range.checked_direct_start(run,guard,rows,dict(zero,**changes),0,"invalid")
        run,guard,rows,zero,_=self.recorded_start()
        run.lo=2117
        with self.assertRaisesRegex(drive_range.RangeRejected,"approved travel"):
            drive_range.checked_direct_start(run,guard,rows,zero,0,"native-limit")

    def test_position_control_and_unidentified_frames_are_not_reclassified(self):
        run,_,_,_,_=self.recorded_start()
        run.measurement_setup["direct_pwm_only"]=False
        self.assertFalse(direct_native_frame(run))
        run.measurement_setup["direct_pwm_only"]=True
        run.metrics["drive_range"]["capture_window"].pop("origin_policy")
        self.assertFalse(direct_native_frame(run))


if __name__=="__main__":
    unittest.main()
