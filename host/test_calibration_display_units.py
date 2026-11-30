"""PWM presentation uses percent without changing the recorded firmware units."""
from copy import deepcopy
import unittest

from guided_calibration import Guide
from wizard_evidence import attach, comparison_rows


class DisplayUnitsTests(unittest.TestCase):
    def test_live_range_and_legacy_archive_use_the_same_percent_interval(self):
        for resumed in (False, True):
            with self.subTest(resumed=resumed):
                metrics={'drive_range':{'state':'qualified','working_pwm':[50,60]}}
                if resumed:
                    metrics['resumed_drive']={'run_id':'source'}
                original=deepcopy(metrics)
                guide=Guide(None)
                guide.end_step('range',metrics)
                action='Restored validated recording' if resumed else 'Both directions qualified'
                expected=f'{action} at 5–6% PWM.'
                self.assertEqual(guide.steps['range']['detail'],expected)
                legacy={'id':'range','state':'completed','detail':f'{action} at 50–60 PWM.'}
                projected=attach([legacy],metrics,archived=True)[0]
                self.assertEqual(projected['detail'],expected)
                self.assertIn(['Working interval','5–6% PWM'],projected['facts'])
                self.assertEqual(metrics,original)
                self.assertEqual(legacy['detail'],f'{action} at 50–60 PWM.')

    def test_range_failure_reason_is_preserved(self):
        reason='Both directions must sustain motion at the allowed ceiling.'
        result=attach([{'id':'range','state':'rejected','detail':reason}],
                      {'drive_range':{'working_pwm':[50,60]}},archived=True)[0]
        self.assertEqual(result['detail'],reason)

    def test_legacy_comparison_effort_is_explicit_percent(self):
        pairs={'active':[{'above':{'mean_abs_counts':1,'rms_pwm':50}}],
               'candidate':[{'above':{'mean_abs_counts':.5,'rms_pwm':40}}]}
        original=deepcopy(pairs)
        self.assertIn('5.00% → 4.00% PWM RMS',comparison_rows(pairs)[0][1])
        self.assertEqual(pairs,original)


if __name__=='__main__':
    unittest.main()
