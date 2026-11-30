import unittest

from wizard_trials import matched, stage_report


class TrialReportTests(unittest.TestCase):
    def setUp(self):
        self.baseline="0301061805006401"
        self.candidate="0301090107006401"
        above=dict(quiet_ms=160,settled=True,final_counts=1381)
        below=dict(quiet_ms=28,settled=False,final_counts=1383)
        pair=dict(above=above,below=below)
        self.pairs=dict(active=[dict(above=above,below=above)]*2,candidate=[pair,dict(above=above,below=above)])
        self.receipt=dict(base=self.baseline,proposed=self.candidate,stored=self.baseline,accepted=False,comparisons=self.pairs)

    def test_gains_are_reported_in_physical_approach_directions_and_only_after_readback(self):
        report=matched("controller",self.receipt,1381)
        rows=report["rows"]
        self.assertEqual(rows[0][0],["6 / 24 / 5","Kept"])
        self.assertEqual(rows[1][0],["9 / 1 / 7","Tested · not saved"])
        self.assertEqual(rows[1][1],["1/2 settled","28 ms minimum · 0.18° worst final error"])
        self.assertEqual(rows[1][2][0],"2/2 settled")
        self.assertIsNone(matched("controller",dict(self.receipt,stored=None),1381))
        self.assertIsNone(matched("controller",dict(self.receipt,accepted=True),1381))
        self.assertEqual(matched("controller",dict(self.receipt,accepted=True,stored=self.candidate),1381)["rows"][1][0][1],"Saved and verified")

    def test_both_loads_retained_for_backlash(self):
        self.assertIsNone(matched("backlash",self.receipt,0))
        neg=dict(self.pairs,candidate=[dict(below=dict(settled=True,quiet_ms=155),above=dict(settled=True,quiet_ms=155))])
        result=matched("backlash",self.receipt,0,dict(positive=self.pairs,negative=neg))["rows"]
        self.assertEqual(len(result),4)
        self.assertIn("Positive load",result[1][0][0])
        self.assertIn("Negative load",result[3][0][0])
        self.assertEqual(result[1][1][0],"1/2 settled")
        self.assertEqual(result[3][1][0],"1/1 settled")

    def test_qualified_search_and_independent_scores(self):
        probes=[dict(level=n,physical_sign=s,working=True) for s in (-1,1) for n in (50,60)]
        rows=stage_report("range",dict(drive_range=dict(probes=probes,working_pwm=[50,60])))["rows"]
        self.assertEqual(rows[0],[["5% PWM","Lower limit"],["1/1 sustained",""],["1/1 sustained",""]])
        data=dict(motor_model=dict(validation_bands=[dict(pwm=[50,55],relative_rmse=.48,improves_baseline=True)]))
        self.assertEqual(stage_report("drive",data)["rows"][0][1][0],"52.0% lower")

    def test_running_and_inconclusive_measurements_remain_renderable(self):
        for pwm in (None,[],[None,60]):
            for probes in (None,[],[dict(level=50,working=False,physical_sign=-1)]):
                self.assertIsNone(stage_report("range",dict(drive_range=dict(working_pwm=pwm,probes=probes))))
        for bands in (None,[None],[dict(relative_rmse=None,pwm=None)]):
            self.assertIsNone(stage_report("drive",dict(motor_model=dict(validation_bands=bands))))
        self.assertIsNone(stage_report("controller",dict(commissioning=None)))

    def test_rejected_range_still_shows_observations_without_naming_a_working_limit(self):
        probes=[dict(level=level,physical_sign=1,working=level==55) for level in (40,45,50,55)]
        result=stage_report("range",dict(drive_range=dict(state="rejected",working_pwm=None,probes=probes)))
        self.assertEqual([r[0] for r in result["rows"]],[[f"{n}% PWM","Tested"] for n in ("4.5","5","5.5")])
        self.assertEqual(result["rows"][-1][1][0],"No readings")
        self.assertEqual(result["rows"][-1][2][0],"1/1 sustained")
        self.assertIn("No working range",result["note"])

    def test_fallback_settings_and_latest_outcome_remain_distinct(self):
        first=matched("controller",self.receipt,0)
        latest=matched("controller",dict(self.receipt,accepted=True,stored=self.candidate),0)
        result=stage_report("controller",dict(controller_first_trial=dict(trial_report=first),
                            commissioning=dict(controller=dict(trial_report=latest))))
        self.assertEqual(len(result["rows"]),4)
        self.assertEqual(result["rows"][0][0][1],"Trial 1 · Reference")
        self.assertEqual(result["rows"][-1][0][1],"Trial 2 · Saved and verified")
