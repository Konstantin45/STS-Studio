import copy
import json
import unittest

from test_precision_trial_evidence import snapshot
from wizard_evidence import attach


class PrecisionWorkloadPlotTests(unittest.TestCase):
    def test_accepted_medium_exposes_numeric_effort_for_each_actual_case(self):
        for key in ('observer','trajectory_feedforward'):
            record,_=snapshot(key)
            for metrics in (record['metrics'],json.loads(json.dumps(record['metrics']))):
                matrix=metrics[key]['workload_matrix']
                self.assertEqual([r['assessment']['outcome'] for r in matrix['results']],
                                 ['no_benefit','accepted','no_benefit'])
                row=attach(copy.deepcopy(record['steps']),metrics)[0]
                self.assertEqual(row['state'],'verified')
                effort=[(label,detail) for label,detail in row['facts'] if 'Moving RMS drive' in detail]
                self.assertEqual(len(effort),12)
                for prefix,holding in (('2.81°/s · 1.05° travel','3.00% → 3.00%'),
                                       ('5.27°/s · 4.22° travel','3.00% → 2.00%'),
                                       ('7.03°/s · 5.62° travel','3.00% → 3.00%')):
                    details=[detail for label,detail in effort if label.startswith(prefix)]
                    self.assertEqual(len(details),4)
                    self.assertTrue(all('Holding RMS drive '+holding in detail for detail in details))
                self.assertFalse(any(label in ('Below · 1','Above · 1','Below · 2','Above · 2')
                                     for label,_ in row['facts']))

    def test_incomplete_matrix_displays_only_recorded_case_facts(self):
        record,_=snapshot()
        metrics=record['metrics']
        metrics['observer']['workload_matrix']['results']=metrics['observer']['workload_matrix']['results'][:1]
        row=attach([dict(id='observer',state='failed')],metrics)[0]
        effort=[label for label,detail in row['facts'] if 'Moving RMS drive' in detail]
        self.assertEqual(len(effort),4)
        self.assertTrue(all(label.startswith('2.81°/s · 1.05° travel') for label in effort))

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
