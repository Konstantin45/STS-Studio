"""The actual be404 unchanged-profile qualification must be visible without a fake commit."""
import copy
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import commissioning
from controller_standing import project
from guided_calibration import Guide
from wizard_evidence import attach
from wizard_tasks import observations


FIXTURE=Path(__file__).with_name('testdata')/'controller_standing_be404.json'


class StandingControllerTests(unittest.TestCase):
    def setUp(self):
        self.data=json.loads(FIXTURE.read_text(encoding='utf8'))
        self.metrics=self.data['snapshot']['metrics']
        self.receipt=self.data['standing']

    def test_actual_physical_receipt_publishes_complete_tasks_and_same_profile_report(self):
        proof=project(self.receipt,self.metrics,self.data['center'])
        self.assertEqual(proof['state'],'verified')
        self.assertEqual(proof['generation'],16)
        self.assertEqual(list(proof['gains'].values()),[6,12,5])
        self.metrics['controller_standing']=proof
        rows={r['id']:r for r in attach(self.data['snapshot']['steps'],self.metrics)}
        row=rows['controller']
        self.assertEqual(row['state'],'completed')
        self.assertEqual({k:v[0] for k,v in row['tasks'].items()},
                         dict(candidate='completed',compare='verified',stored='verified'))
        self.assertEqual([r[0] for r in row['trial_report']['rows']],
                         [['6 / 12 / 5','Installed A · verified'],['6 / 12 / 5','Installed B · verified']])
        self.assertIn('same installed profile',row['trial_report']['note'])
        self.assertNotIn('candidate',str(row['plots']).lower())
        self.assertEqual(rows['rotor']['tasks']['trial'][0],'skipped')
        self.assertNotIn('controller',self.metrics['commissioning'])
        self.assertIsNone(self.metrics['controller_tuning']['candidate_gains'])

    def test_actual_receipt_is_published_by_successful_worker_without_profile_commit(self):
        with tempfile.TemporaryDirectory() as folder:
            run=SimpleNamespace(directory=Path(folder),active=dict(payload_hex=self.receipt['base'],generation=16),
                metrics=self.metrics,fixture='bare',center=2048,drive_model={},rotor_first=True,
                tune_candidate=Mock(return_value=self.metrics['controller_tuning']))
            with patch('calibration_models.drive_candidate',return_value=bytes.fromhex(self.receipt['base'])), \
                 patch('measurement_profile.compare_controllers',return_value=self.receipt['comparisons']) as physical, \
                 patch('commissioning.checkpoint') as commit:
                commissioning.qualify_controller(run)
            physical.assert_called_once()
            commit.assert_not_called()
            self.assertEqual(run.metrics['controller_standing']['pair_count'],4)
            self.assertEqual(json.loads((Path(folder)/'controller-standing.json').read_bytes()),self.receipt)
            guide=Guide(None,test_stage='controller')
            guide.end_step('controller',run.metrics)
            self.assertEqual(guide.steps['controller']['state'],'completed')

    def test_missing_failed_changed_and_unread_profiles_do_not_become_completed(self):
        changes=[lambda r,m:r['comparisons']['active'].pop(),
                 lambda r,m:r['comparisons']['candidate'][0]['above'].update(settled=False),
                 lambda r,m:m['controller_tuning'].update(worst_discrete_pole=1.01),
                 lambda r,m:m['controller_tuning'].update(candidate_gains={'position_gain':7}),
                 lambda r,m:m['measurement_profiles']['controller-active'][0].update(restored=False),
                 lambda r,m:m['measurement_profiles']['controller-active'][0].update(crc32=0),
                 lambda r,m:m['measurement_profiles']['controller-candidate'][0].update(generation=17),
                 lambda r,m:m['measurement_profiles'].clear()]
        for change in changes:
            receipt,metrics=copy.deepcopy((self.receipt,self.metrics))
            change(receipt,metrics)
            self.assertIsNone(project(receipt,metrics,2048))

    def test_identical_quantized_proposal_and_isolated_measurement_profiles_are_named_honestly(self):
        self.metrics['controller_tuning'].update(state='proposed',
            candidate_gains=self.metrics['controller_tuning']['baseline_gains'].copy())
        for records in self.metrics['measurement_profiles'].values():
            for record in records:
                record['crc32']=12345
        proof=project(self.receipt,self.metrics,2048)
        self.assertEqual(proof['state'],'verified')
        self.assertIn('same isolated measurement profile',proof['trial_report']['note'])
        self.assertNotIn('same installed profile',proof['trial_report']['note'])

    def test_optional_rotor_retry_is_not_skipped_while_capture_runs_or_when_it_was_used(self):
        steps=[dict(id='rotor',state='running')]
        self.assertNotIn('trial',attach(steps,self.metrics)[0].get('tasks',{}))
        self.metrics['rotor_acquisition']['attempts'].append(dict(prefix='rotor-trial',state='incomplete'))
        steps[0]['state']='failed'
        self.assertEqual(attach(steps,self.metrics)[0]['tasks']['trial'][0],'stopped')

    def test_archive_detail_and_chain_list_recover_the_existing_standing_receipt(self):
        from calibration_archive import read_run,list_runs
        record=self.data['snapshot']
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp)
            folder=root/record['uid']/f"id-{record['id']}"/record['run_id']
            folder.mkdir(parents=True)
            for name,data in (('wizard-progress.json',record),('controller-standing.json',self.receipt),
                              ('experiment.json',dict(center=2048))):
                (folder/name).write_text(json.dumps(data),encoding='utf8')
            archive=list_runs(root,include_stage_results=True)[0]
            self.assertEqual(archive['stage_results']['controller']['state'],'completed')
            detailed=read_run(root,archive)
            for rows in (archive['chain_steps'],detailed['steps']):
                controller=next(row for row in rows if row['id']=='controller')
                self.assertEqual(controller['state'],'completed')
                self.assertEqual(controller['tasks']['stored'][0],'verified')
            raw=json.loads((folder/'wizard-progress.json').read_bytes())
            self.assertNotIn('controller_standing',raw['metrics'])

    def test_feedforward_trial_only_records_fit_without_claiming_holdout_passed(self):
        self.metrics['trajectory_feedforward']=dict(fit_state='trial_only',fit_reason='Physical capture uncertainty includes no change.')
        tasks=observations(self.metrics)['trajectory_feedforward']
        self.assertEqual(tasks['fit'][0],'completed')
        self.assertEqual(tasks['holdout'][0],'inconclusive')


if __name__=='__main__':
    unittest.main()
