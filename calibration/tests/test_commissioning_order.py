import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "host"))
from commissioning import calibrated_sequence
from output_returns import compare_positions, feedback_goal, local_regression


def samples(error, effort=35):
    return {side:dict(final_counts=100+error, mean_abs_counts=abs(error), rms_pwm=effort)
            for side in ("below","above")}


class OrderedCommissioningTests(unittest.TestCase):
    def test_feedback_goal_compares_worst_return_gap_across_seam(self):
        def pair(a,b):
            return {"above":{"final_counts":a},"below":{"final_counts":b}}
        runs={"active":[pair(4095,1),pair(100,100)],"candidate":[pair(4095,0),pair(100,101)]}
        result=feedback_goal(runs,.05)
        self.assertTrue(result["qualified"])
        self.assertEqual(result["candidate_deg"],360/4096)
        runs["candidate"]=[pair(4094,1)]
        self.assertFalse(feedback_goal(runs,.05)["qualified"])
        self.assertTrue(feedback_goal(runs,.3)["qualified"])

    def test_four_pose_policy_keeps_resolution_and_flags_repeated_worsening(self):
        runs=dict(active=[samples(0),samples(.5)], candidate=[samples(1),samples(1)])
        self.assertFalse(local_regression(runs,100))
        runs["candidate"]=[samples(2),samples(3)]
        self.assertIn("settled error",local_regression(runs,100))
        runs["candidate"]=[samples(0,39),samples(0,38)]
        self.assertIn("RMS drive",local_regression(runs,100))

    def test_completed_and_interrupted_map_checks_preserve_the_original_window(self):
        with tempfile.TemporaryDirectory() as folder:
            run=SimpleNamespace(guide=True, fixture="bare", args=dict(full_turn_output=True),
                directory=Path(folder), metrics=dict(output_correction={}), center=1200, lo=1168, hi=1232, radius=32)
            def matched(*args):
                pair={side:dict(final_counts=run.center,mean_abs_counts=3,rms_pwm=25) for side in ("above","below")}
                return dict(active=[pair,pair],candidate=[pair,pair])
            run.matched_returns=matched
            with patch("output_returns.visit") as visit:
                self.assertTrue(compare_positions(run))
                self.assertEqual([c.args[1] for c in visit.call_args_list],[1200,2224,3248,176,1200])
            self.assertEqual(len(run.metrics["output_return_positions"]),4)
            run.matched_returns=Mock(side_effect=ValueError("Encoder stopped"))
            with patch("output_returns.visit"),self.assertRaisesRegex(ValueError,"Encoder stopped"):
                compare_positions(run)
            self.assertEqual((run.center,run.lo,run.hi),(1200,1168,1232))
            self.assertEqual(run.metrics["output_correction"]["local_returns"]["state"],"incomplete")

    def test_next_acquisition_uses_the_verified_controller_or_stops(self):
        old=bytes([2,1,6,24,5,12,100,1])+bytes(264)
        gains=dict(position_gain=8,velocity_kp=18,velocity_ki=7)
        target=old[:2]+bytes(gains.values())+old[5:]
        for qualified, stable_baseline in ((True, True), (False, False), (False, True)):
            with tempfile.TemporaryDirectory() as folder:
                run=SimpleNamespace(args={}, metrics={}, gui_stage=Mock(), directory=Path(folder), active={"payload_hex":old.hex()},
                    drive_model={},tune_candidate=Mock(return_value=dict(state="proposed",reason="candidate",
                        worst_discrete_pole=.99,baseline_worst_discrete_pole=.98 if stable_baseline else 1.01,
                        candidate_gains=gains)),rotor_candidate=Mock(return_value=target if qualified else old))
                def decide(r,name,payload):
                    self.assertEqual((name,payload),("controller",target))
                    if qualified:
                        r.active["payload_hex"]=target.hex()
                    else:
                        r.metrics["commissioning"]={"controller":{"reason":"settled error increased"}}
                    return qualified
                with patch("commissioning.checkpoint",side_effect=decide), \
                     patch("calibration_models.drive_candidate",return_value=old):
                    if qualified:
                        calibrated_sequence(run)
                        run.rotor_candidate.assert_called_once_with(target)
                    elif stable_baseline:
                        calibrated_sequence(run)
                        run.rotor_candidate.assert_called_once_with(old)
                        self.assertTrue(run.metrics["commissioning"]["controller"]["using_baseline"])
                    else:
                        with self.assertRaisesRegex(ValueError,"before rotor"):
                            calibrated_sequence(run)
                        run.rotor_candidate.assert_not_called()
