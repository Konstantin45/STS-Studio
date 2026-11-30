import io
import unittest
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
