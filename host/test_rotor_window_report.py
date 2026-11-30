import unittest

from calibration.analysis import ROTOR_PLANNER_SELECTION
from rotor_window_report import annotate, summarize, table
from wizard_evidence import attach


def acquisition():
    references={}
    speeds=[6,8,10,6]
    for i,speed in enumerate(speeds,1):
        for repeat in ("","-repeat"):
            for n in range(1,5):
                start=0xffffffff-300_000
                references[f"rotor-{i}{repeat}-{n}"]=dict(
                    state="captured",speed=speed,command_windows=[[start,(start+2_400_000)&0xffffffff]],turns=[])
    return dict(sample_selection=ROTOR_PLANNER_SELECTION,sweep_speeds=speeds,reference=references,
                fit_recording_prefix="rotor",attempts=[dict(prefix="rotor")])


class RotorWindowReportTests(unittest.TestCase):
    def test_count_only_recorded_legs_of_the_planned_supplement(self):
        capture=acquisition()
        capture["coverage_supplement_enabled"]=True
        extra=dict(fold=2,speed=8,label="rotor-2-supplement",state="planned",
                   decreasing_before=[0]*16,increasing_before=[3]*16)
        capture["supplemental_sweeps"]=[extra]
        refs=capture["reference"]
        for leg in (1,2):
            refs[f"rotor-2-supplement-{leg}"]=dict(state="captured",speed=8,command_windows=[[0,24_000_000]],
                                                 turns=[dict(accepted=True),dict(accepted=True)])
        refs["rotor-3-supplement-1"]=dict(refs["rotor-2-supplement-1"],speed=10)
        report=summarize(capture,"rotor")
        self.assertEqual((report["legs"],report["expected_legs"],report["supplemental_legs"]),(34,36,2))
        self.assertEqual((report["turns"],report["qualified"]),(4,4))
        self.assertIn("including 2 additional moves",table(report)["rows"][1][0][1])
        for leg in (3,4):
            refs[f"rotor-2-supplement-{leg}"]=dict(refs["rotor-2-supplement-1"])
        coverage=dict(passed=False,reason="Some phases lack samples.",recording_prefix="rotor",
                      folds=[dict(fold=1,speed=6,holdout=dict(decreasing=[0]*16,increasing=[3]*16))])
        annotate(coverage,capture)
        self.assertEqual(coverage["reason"],"Some phases lack samples.")
        extra.update(state="captured",decreasing_after=[3]*16,increasing_after=[4]*16)
        annotate(coverage,capture,dict(recording_prefix="rotor",turns=[
            dict(leg="rotor-2-1",speed_counts_s=8),dict(leg="rotor-2-supplement-1",speed_counts_s=8)]))
        report=coverage["planner_timing"]
        self.assertEqual((report["legs"],report["qualified"],report["moving_legs"],report["diagnostic_legs"]),(36,8,1,32))
        self.assertIn("1 of 32 base moves",table(report)["note"])
        self.assertIn("pass 1 at 6 counts/s (decreasing)",coverage["reason"])
        self.assertEqual(coverage["phase_coverage_reason"],"Some phases lack samples.")

    def test_missing_observation_windows_are_distinct_from_mechanical_failure(self):
        capture=acquisition()
        coverage=dict(passed=False,reason="Sparse phase bins.",recording_prefix="rotor",source="live")
        diag=dict(recording_prefix="rotor",turns=[dict(leg="rotor-1-1",speed_counts_s=6.04),
                  dict(leg="rotor-1-1",speed_counts_s=6.04),dict(leg="rotor-trial-2-1",speed_counts_s=8.1)])
        annotate(coverage,capture,diag)
        self.assertFalse(coverage["passed"])
        self.assertEqual(coverage["phase_coverage_reason"],"Sparse phase bins.")
        self.assertIn("Motor steadiness remains undetermined",coverage["reason"])
        timing=coverage["planner_timing"]
        self.assertEqual([(r["speed"],r["legs"],r["longest_s"]) for r in timing["speeds"]],
                         [(6,16,.4),(8,8,.4),(10,8,.4)])
        self.assertAlmostEqual(timing["speeds"][0]["nominal_pair_s"],2*16384/(1380*6))
        steps=attach([dict(id="rotor",state="rejected",detail="Sparse phase bins.")],
                     dict(rotor_coverage=coverage,rotor_acquisition=capture),archived=True,expand_legacy=False)
        rotor=steps[0]
        self.assertEqual(rotor["detail"],coverage["reason"])
        self.assertEqual(rotor["state"],"rejected")
        self.assertEqual(rotor["trial_report"]["rows"][0][1][0],"0.40 s")
        self.assertIn("a full turn on 1 of 32 moves",rotor["trial_report"]["note"])

    def test_scope_current_attempt_and_legacy_and_partial_disable_firm_diagnosis(self):
        capture=acquisition()
        self.assertIsNone(summarize(capture,"rotor-trial"))
        self.assertIsNone(summarize(dict(capture,sample_selection="motor_velocity_target_q4_steady_turns_v2"),"rotor"))
        capture["reference"].pop("rotor-3-2")
        coverage=dict(passed=False,reason="Original fault",recording_prefix="rotor")
        annotate(coverage,capture)
        self.assertEqual((coverage["planner_timing"]["legs"],coverage["reason"]),(31,"Original fault"))

    def test_nominal_duration_is_an_estimate_and_actual_motor_turns_have_their_own_outcome(self):
        capture=acquisition()
        longer=capture["reference"]["rotor-1-1"]
        # Two nominal turns take 3.958 s. At the admissible upper speed they might fit in 3.5 s.
        longer["command_windows"]=[[0,21_000_000]]
        coverage=dict(passed=False,reason="Sparse bins",recording_prefix="rotor")
        annotate(coverage,capture)
        self.assertEqual(coverage["reason"],"Sparse bins")
        longer["turns"]=[dict(accepted=False)]*2
        annotate(coverage,capture)
        self.assertIn("Measured 2 complete motor turns",coverage["reason"])
        coverage=dict(passed=True,reason="Covered",recording_prefix="rotor")
        annotate(coverage,capture)
        self.assertEqual(coverage["reason"],"Covered")
