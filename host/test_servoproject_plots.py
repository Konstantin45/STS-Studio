import copy
import unittest

from servoproject_plots import stage_plots
from servoproject_profile import REVISION
from wizard_evidence import attach


class PlotProjectionTests(unittest.TestCase):
    def test_original_points_gaps_reference_and_stage_are_preserved(self):
        source = dict(schema=1, upstream_revision=REVISION, stage='rotor', time_axis='Source time.', plots=[
            dict(title='Rotor samples', x_unit='phase', y_unit='source PWM units', series=[
                dict(label='Lower sample branch', style='r.', x=[1, 1], y=[2, None]),
                dict(label='Lower sample branch', style='r.', x=[2, 2], y=[3, 4]),
                dict(label='Calculated force map', style='g-', x=[0, 2048], y=[1, 1]),
                dict(label='Zero', style='k--', x=[0, 2048], y=[0, 0])])])
        before = copy.deepcopy(source)
        plots = stage_plots('rotor', source)
        self.assertEqual(source, before)
        self.assertEqual(len(plots[0]['series']), 3)
        cloud, curve, zero = plots[0]['series']
        self.assertEqual(cloud['x'], [1, 1, None, 2, 2])
        self.assertEqual(cloud['y'], [2, None, None, 3, 4])
        self.assertTrue(cloud['points_only']); self.assertFalse(curve['points_only'])
        self.assertEqual(zero['y'], [0, 0]); self.assertEqual(zero['dash'], [5, 4])
        self.assertEqual(stage_plots('drive', source), [])
        metrics = dict(servoproject_plots=dict(rotor=source))
        self.assertNotIn('plots', attach([dict(id='rotor', state='pending')], metrics)[0])
        # Large source bundles are published as immutable files first. State
        # polling must not inline or re-encode these arrays.
        self.assertNotIn('plots', attach([dict(id='rotor', state='completed')], metrics)[0])


if __name__ == '__main__': unittest.main()
