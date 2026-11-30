"""An accepted physical trial can complete a stage while its offline result stays inconclusive."""
import copy
import json
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import commissioning
from precision_trial_evidence import checkpoint_proof,displayed_proof
from precision_trials import activity
import test_precision_trials as trial_fixture
from wizard_evidence import attach


def snapshot(key='observer'):
    """Real-shaped scored matrix, produced by the existing physical-comparison fixture."""
    fixture=trial_fixture.PrecisionTrialTests()
    try:
        run,report,base,candidate,runs,_=fixture.exercise()
        report.update(fit_state='trial_only',state='trial_only',
                      fit_reason='Offline prediction remains unresolved; the qualified model permits a physical trial.')
        if key=='trajectory_feedforward':
            candidate=bytearray(candidate);candidate[7]=(candidate[7]&~16)|32;candidate=bytes(candidate)
            run.metrics[key]=run.metrics.pop('observer')
            for row in report['workload_matrix']['results']:
                for record in row['activity'].values():
                    record['flags']*=4;record['required']*=4
                    for side,proof in list(record['returns'].items()):
                        raw=bytearray.fromhex(proof['observer_hex']);raw[3]*=4
                        features=base[7] if record['profile']=='active' else candidate[7]
                        record['returns'][side]=activity(raw,[{'motor_tick':proof['first_motor_tick']},
                            {'motor_tick':proof['last_motor_tick']}],key,side,features,proof['token'])
        for row in report['workload_matrix']['results']:
            for pairs in row['comparisons'].values():
                for pair in pairs:
                    for endpoint in pair.values():
                        endpoint.update(mean_abs_counts=0.,rms_pwm=endpoint['tracking']['effort']['hold'])
        run.metrics['comparison']=runs
        run.active['generation']=16
        saved=dict(run.active,generation=17,payload_hex=candidate.hex())
        run.session=SimpleNamespace(profile=saved)
        run.check=Mock();run.finish=Mock();run.tx=None
        def compare(payload):
            run.candidate=payload
            run.metrics['comparison']=runs
        run.compare_candidate=compare
        assert commissioning.checkpoint(run,key,candidate)
        report.update(state='verified',generation=17)
        record=dict(guided=True,uid='ab'*12,run_id='cd'*16,chain_id='cd'*16,stage='sequence',
                    state='running',current_stage='output_map',sequence=[key,'output_map'],
                    steps=[dict(id=key,state='verified'),dict(id='output_map',state='running')],metrics=run.metrics)
        receipt=json.loads((run.directory/(key+'-comparison.json')).read_bytes())
        return record,receipt
    finally:
        fixture.doCleanups()


class PrecisionTrialEvidenceTests(unittest.TestCase):
    def test_checkpoint_and_projection_keep_the_holdout_inconclusive(self):
        for key in ('observer','trajectory_feedforward'):
            with self.subTest(key=key):
                record,receipt=snapshot(key)
                report=record['metrics'][key]
                proof=checkpoint_proof(key,receipt,report)
                self.assertEqual(proof,receipt['physical_trial_qualification'])
                row=attach(record['steps'],record['metrics'])[0]
                self.assertEqual(row['state'],'verified')
                self.assertEqual(row['physical_trial_qualification'],proof)
                self.assertEqual(row['tasks']['holdout'],['inconclusive',report['fit_reason']])
                self.assertEqual(row['tasks']['compare'][0],'verified')
                self.assertEqual(row['tasks']['stored'][0],'verified')

    def test_missing_activity_failed_matrix_and_unverified_readback_cannot_earn_proof(self):
        record,receipt=snapshot()
        report=record['metrics']['observer']
        for change in ('readback','generation','retained','activity','missing_case','no_benefit'):
            with self.subTest(change=change):
                event,fit=copy.deepcopy((receipt,report))
                if change=='readback':event['stored']=event['base']
                if change=='generation':event['generation']=16
                if change=='retained':event['accepted']=False
                if change=='activity':fit['activity_passed']=False
                if change=='missing_case':event['workload_matrix']['results'].pop()
                if change=='no_benefit':event['workload_matrix']['assessment']['outcome']='no_benefit'
                self.assertIsNone(checkpoint_proof('observer',event,fit))

    def test_stale_or_changed_matrix_cannot_reuse_the_display_proof(self):
        record,_=snapshot()
        metrics=record['metrics'];event=metrics['commissioning']['observer'];report=metrics['observer']
        self.assertIsNotNone(displayed_proof('observer',event,report))
        report['workload_matrix']['results'][-1]['activity'].popitem()
        self.assertIsNone(displayed_proof('observer',event,report))
        self.assertNotIn('physical_trial_qualification',attach(record['steps'],metrics)[0])


if __name__=='__main__':
    unittest.main()
