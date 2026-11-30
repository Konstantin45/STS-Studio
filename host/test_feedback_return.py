import io
import csv
import json
import os
import unittest
from collections import defaultdict
from pathlib import Path
from types import SimpleNamespace

from feedback_return import FeedbackReturnMotion


class ReturnObservationTests(unittest.TestCase):
    def setUp(self):
        run = SimpleNamespace(center=1635,node=1,metrics={},output_zero=85,session=SimpleNamespace(serial=None))
        self.motion = FeedbackReturnMotion(run,io.StringIO())
        self.motion.segment = "return-from-above"
        self.motion.approach_direction = -1
        self.motion.output_comparison = True

    def trace(self, first=1647, final=1638):
        result=[]
        for n in range(51):
            p = first if n==0 else final
            result.append(dict(native=p,output_raw=p+85,rotor=p*1380,tick=30000*n,
                               motor_tick=30000*n-300,output_tick=30000*n-900))
        return result

    def test_measured_miss_keeps_fixed_target_and_requires_the_actual_approach(self):
        self.assertTrue(self.motion.settled(self.trace(),1635))
        miss=self.motion.run.metrics["observed_return_misses"][self.motion.segment]
        self.assertEqual((miss["goal"],miss["final_error_counts"],miss["limit_counts"]),(1635,3,2))
        for first,last in [(1638,1638),(1623,1638)]:
            self.assertFalse(self.motion.settled(self.trace(first,last),1635))

    def test_motion_and_clock_gap_are_not_scored_as_settled(self):
        for final in (1635,1638):
            rows=self.trace(final=final)
            rows[-1]["rotor"]+=1600
            self.assertFalse(self.motion.settled(rows,1635))
            self.assertFalse(self.motion.settled(self.trace(final=final)[:-7]+self.trace(final=final)[-1:],1635))

    def test_fixed_time_comparison_records_instability_without_certifying_rest(self):
        self.motion.compare_at_fixed_time=True
        rows=self.trace(final=1635)
        rows[-1]["rotor"]+=1700
        self.assertTrue(self.motion.settled(rows,1635))
        self.assertFalse(self.motion.return_observation["settled"])
        self.assertTrue(self.motion.return_observation["within_target_band"])
        self.assertFalse(self.motion.settled(self.trace(1635,1635),1635))

    def test_adjacent_output_codes_and_motor_correction_have_separate_clocks_and_units(self):
        self.motion.compare_at_fixed_time=True
        rows=self.trace(final=1635)
        for i,row in enumerate(rows[1:],1):
            row["output_raw"]+=i%2
        self.assertTrue(self.motion.settled(rows,1635))
        obs=self.motion.return_observation
        self.assertTrue(obs["settled"])
        self.assertEqual((obs["output_span_counts"],obs["output_quiet_ms"],obs["motor_span_ticks"]),(1,200,0))
        for i,row in enumerate(rows[-5:]):
            row["rotor"]+=i*500
        self.assertTrue(self.motion.settled(rows,1635))
        obs=self.motion.return_observation
        self.assertFalse(obs["settled"])
        self.assertEqual((obs["quiet_ms"],obs["motor_quiet_ms"],obs["output_quiet_ms"]),(10,10,200))
        self.assertEqual(obs["motor_span_ticks"],2000)
        self.assertAlmostEqual(obs["motor_span_output_counts"],2000/1380)

    def test_archived_2d86_reproduces_the_16_ms_departure_and_197_ms_return(self):
        from calibration_archive import _replay_controller_stops
        from output_returns import settling_evidence
        from wizard_evidence import comparison_rows
        from wizard_trials import matched
        archive=Path(os.environ.get("STS_STUDIO_TEST_ARCHIVE",Path(os.environ.get("LOCALAPPDATA","."))/"sts-studio/calibrations"))
        folder=archive/"564a574c30343107484b3735/id-1/2d86152910894d87a548af8b52dcbbc2"
        if not (folder/"samples.csv").is_file():
            self.skipTest("The recorded 2d86 controller A/B comparison is unavailable.")
        metrics=json.loads((folder/"result.json").read_bytes())["metrics"]
        receipt=json.loads((folder/"controller-comparison.json").read_bytes())
        groups=defaultdict(list)
        with (folder/"samples.csv").open(newline="") as stream:
            for row in csv.DictReader(stream):
                stage=row["stage"]
                if stage.startswith("compare-controller-"):
                    groups[stage].append(row)
                elif groups and stage.startswith("rotor-"):
                    break
        pairs=receipt["comparisons"]
        self.assertTrue(_replay_controller_stops(pairs,metrics,groups,2058))
        legs=pairs["candidate"][0]["above"]["settling_legs"]
        upper,ret=legs["departure"],legs["return_to_target"]
        self.assertEqual((upper["output_span_counts"],upper["motor_span_ticks"]),(1,2252))
        self.assertAlmostEqual(upper["output_quiet_ms"],197,delta=.1)
        self.assertAlmostEqual(upper["motor_quiet_ms"],16,delta=.1)
        self.assertAlmostEqual(ret["quiet_ms"],197,delta=.1)
        self.assertFalse(upper["settled"])
        self.assertTrue(ret["settled"])
        self.assertIn("approach to the starting point 16.0 ms",settling_evidence(pairs)["reason"])
        self.assertIn("return to target 197.0 ms (passed)",settling_evidence(pairs)["reason"])
        text=str(comparison_rows(pairs))
        self.assertIn("2252 ticks",text)
        self.assertIn("1.63 output counts",text)
        self.assertIn("Approach 16 ms minimum",str(matched("controller",receipt,2058)))
        # A different run's trace or a truncated final window must not produce a per-axis score.
        pairs=json.loads((folder/"controller-comparison.json").read_bytes())["comparisons"]
        groups["compare-controller-2-candidate-1"]=groups["compare-controller-2-candidate-1"][:-8]
        self.assertFalse(_replay_controller_stops(pairs,metrics,groups,2058))
        self.assertNotIn("settling_legs",pairs["active"][0]["above"])
