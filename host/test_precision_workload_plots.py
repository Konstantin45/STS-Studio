import copy
import json
import unittest

from test_precision_trial_evidence import snapshot
from wizard_evidence import attach


class PrecisionWorkloadPlotTests(unittest.TestCase):
    def test_live_and_archived_results_show_every_workload_without_short_duplicate(self):
        for key in ('observer', 'trajectory_feedforward'):
            record, _ = snapshot(key)
            for metrics in (record['metrics'], json.loads(json.dumps(record['metrics']))):
                row = attach(copy.deepcopy(record['steps']), metrics)[0]
                graphs = [p for p in row['plots'] if 'travel · Tracking' in p['title']]
                self.assertEqual(len(graphs), 3)
                self.assertEqual([p['title'] for p in graphs], [
                    '2.81°/s · 1.05° travel · Tracking',
                    '5.27°/s · 4.22° travel · Tracking',
                    '7.03°/s · 5.62° travel · Tracking'])
                self.assertTrue(all(len(p['series']) == 4 for p in graphs))
                self.assertNotIn('Tracking against the measured planner', [p['title'] for p in row['plots']])


if __name__ == '__main__':
    unittest.main()
