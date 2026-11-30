"""No hardware: replay measured 41ad endpoints and exercise the bounded decision path."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from calibration_motion import Cancelled
from calibration_workflow import Run, matched_assessment
from commissioning import compare_controller, checkpoint


DATA=json.loads((Path(__file__).parent/'testdata/controller_41ad_rms_outlier.json').read_text())


class ControllerRepeatTests(unittest.TestCase):
    def setUp(self):
        directory=self.enterContext(tempfile.TemporaryDirectory())
        self.run=SimpleNamespace(directory=Path(directory),center=2048,amplitude=12,output_zero=85,
            lo=1800,hi=2300,cap=120,rotor_first=True,args={},metrics={},check=Mock(),
            active=dict(uid='device',generation=14,payload_hex=DATA['base']))
        self.candidate=bytes.fromhex(DATA['proposed'])
        self.first=deepcopy(DATA['comparisons'])

    def second(self,*,wider_baseline=False):
        runs=deepcopy(self.first)
        for pair in runs['candidate']:
            pair['above']['tracking']['effort']['hold']=9
        if wider_baseline:
            for pair in runs['active']:
                pair['above']['tracking']['effort']['hold']=25
        return runs

    def test_actual_41ad_has_one_typed_retry_eligible_issue(self):
        before=deepcopy(self.first)
        result=matched_assessment(self.run,self.first,'controller')
        self.assertEqual(result.outcome,'inconclusive')
        self.assertTrue(result.retry_eligible)
        issue,=result.effort_issues
        self.assertEqual((issue['side'],issue['metric'],issue['outside'],issue['total']),
                         ('above','holding_rms',1,2))
        self.assertEqual(issue['envelope_upper_pwm'],12)
        self.assertEqual(before,self.first)

    def test_one_repeat_preserves_both_reports_and_can_resolve_incumbent_scatter(self):
        second=self.second(wider_baseline=True)
        with patch('measurement_profile.compare_controllers',side_effect=[self.first,second]) as capture:
            runs,result=compare_controller(self.run,self.candidate)
        self.assertEqual(result.outcome,'accepted')
        self.assertEqual(capture.call_count,2)
        self.assertEqual(capture.call_args_list[0].args,(self.run,self.candidate))
        self.assertEqual(capture.call_args_list[1].args,(self.run,self.candidate))
        self.assertEqual(capture.call_args_list[1].kwargs,{'repeat':True})
        self.assertEqual(runs,{n:[*self.first[n],*second[n]] for n in ('active','candidate')})
        report=json.loads((self.run.directory/'controller-comparison-batches.json').read_text())
        self.assertEqual(report['assessment']['batch_count'],2)
        self.assertTrue(report['assessment']['repeat_requested'])
        self.assertEqual([b['assessment']['outcome'] for b in report['comparison_batches']],['inconclusive','accepted'])
        self.assertEqual(self.run.metrics['comparison_settling']['controller']['active']['total'],8)

    def test_clean_repeat_does_not_discard_original_outlier_or_try_a_third_time(self):
        second=self.second()
        self.assertEqual(matched_assessment(self.run,second,'controller').outcome,'accepted')
        with patch('measurement_profile.compare_controllers',side_effect=[self.first,second]) as capture:
            runs,result=compare_controller(self.run,self.candidate)
        self.assertEqual(result.outcome,'inconclusive')
        self.assertFalse(result.retry_eligible)
        self.assertEqual(capture.call_count,2)
        self.assertEqual(len(runs['candidate']),4)
        self.assertGreater(runs['candidate'][0]['above']['tracking']['effort']['hold'],13)

    def test_hard_failures_and_multiple_outliers_never_request_an_effort_repeat(self):
        def hunting(r): r['candidate'][1]['below']['terminal_effort']['return']['state']='hunting'
        def baseline(r): r['active'][1]['below']['terminal_effort']['return']['state']='hunting'
        def tracking(r): r['candidate'][1]['below']['tracking'].update(lower=10,upper=11)
        def final(r): r['candidate'][1]['below']['final_counts']=2055
        def ceiling(r): r['candidate'][1]['below']['terminal_effort']['return']['limit_pwm']=110
        def both(r): r['candidate'][1]['above']['tracking']['effort']['hold']=30
        def two_issues(r): r['candidate'][1]['below']['tracking']['effort']['hold']=40
        for change in (hunting,baseline,tracking,final,ceiling,both,two_issues):
            with self.subTest(change=change.__name__):
                runs=deepcopy(self.first)
                change(runs)
                with patch('measurement_profile.compare_controllers',return_value=runs) as capture:
                    _,result=compare_controller(self.run,self.candidate)
                self.assertFalse(result.retry_eligible)
                self.assertNotEqual(result.outcome,'accepted')
                self.assertEqual(capture.call_count,1)

    def test_second_batch_hunting_and_tracking_regression_are_not_hidden_by_wider_envelope(self):
        for kind in ('hunting','tracking'):
            with self.subTest(kind=kind):
                second=self.second(wider_baseline=True)
                if kind=='hunting': second['active'][1]['above']['terminal_effort']['return']['state']='hunting'
                else: second['candidate'][1]['below']['tracking'].update(lower=10,upper=11)
                with patch('measurement_profile.compare_controllers',side_effect=[self.first,second]):
                    _,result=compare_controller(self.run,self.candidate)
                self.assertEqual(result.outcome,'rejected')

    def test_effort_repeat_needs_an_existing_repeated_benefit(self):
        runs=deepcopy(self.first)
        runs['candidate']=deepcopy(runs['active'])
        runs['candidate'][0]['above']['tracking']['effort']['hold']=30
        with patch('measurement_profile.compare_controllers',return_value=runs) as capture:
            _,result=compare_controller(self.run,self.candidate)
        self.assertFalse(result.retry_eligible)
        self.assertEqual(capture.call_count,1)

    def test_different_benefit_in_second_batch_does_not_replace_original_repeated_benefit(self):
        second=self.second(wider_baseline=True)
        for active,candidate in zip(second['active'],second['candidate']):
            candidate['below']=deepcopy(active['below'])
        with patch('measurement_profile.compare_controllers',side_effect=[self.first,second]):
            _,result=compare_controller(self.run,self.candidate)
        self.assertEqual(result.outcome,'no_benefit')

    def test_changed_profile_or_geometry_cannot_start_repeat(self):
        for field in ('profile','geometry'):
            with self.subTest(field=field):
                old=deepcopy(self.run.active)
                def capture(*_):
                    if field=='profile': self.run.active['payload_hex']='00'
                    else: self.run.amplitude+=1
                    return self.first
                with patch('measurement_profile.compare_controllers',side_effect=capture) as acquisition:
                    _,result=compare_controller(self.run,self.candidate)
                self.assertEqual(result.outcome,'rejected')
                self.assertIn('changed before',result.reason)
                self.assertEqual(acquisition.call_count,1)
                self.run.active=old

    def test_cancelled_repeat_keeps_first_batch_without_staging_candidate(self):
        self.run.session=SimpleNamespace(serial=object(),lock=threading.RLock())
        self.run.node=1
        self.run.uid='device'
        self.run.stage=self.run.comparison_stage='controller'
        self.run.candidate=self.run.tx=self.run.staged_payload=None
        with patch('measurement_profile.compare_controllers',side_effect=[self.first,Cancelled('Stopped')]), \
             patch('as5600_trial.qualified',return_value=False), \
             patch('profile_transactions.stage_candidate') as stage:
            with self.assertRaises(Cancelled):
                Run.compare_candidate(self.run,self.candidate)
        stage.assert_not_called()
        self.assertIsNone(self.run.candidate)
        report=json.loads((self.run.directory/'controller-comparison-batches.json').read_text())
        self.assertEqual(report['comparison_batches'][0]['comparisons'],self.first)
        self.assertEqual(report['assessment']['repeat_error']['type'],'Cancelled')

    def test_checkpoint_archives_aggregate_and_batches_and_only_stages_after_final_acceptance(self):
        self.run.session=SimpleNamespace(serial=object(),lock=threading.RLock())
        self.run.node=1
        self.run.uid='device'
        self.run.stage='controller'
        self.run.candidate=self.run.tx=self.run.staged_payload=None
        self.run.compare_candidate=lambda candidate:Run.compare_candidate(self.run,candidate)
        def finish(**_):
            self.assertEqual(len(self.run.metrics['controller_comparison_batches']),2)
            self.run.session.profile=dict(self.run.active,generation=15,payload_hex=self.candidate.hex())
        self.run.finish=finish
        with patch('measurement_profile.compare_controllers',side_effect=[self.first,self.second(wider_baseline=True)]), \
             patch('as5600_trial.qualified',return_value=False), \
             patch('profile_transactions.stage_candidate',return_value=42) as stage, \
             patch('profile_transactions.discard_candidate'):
            self.assertTrue(checkpoint(self.run,'controller',self.candidate))
        self.assertEqual(stage.call_count,1)
        saved=json.loads((self.run.directory/'controller-comparison.json').read_text())
        self.assertEqual((saved['accepted'],saved['assessment']['outcome'],saved['assessment']['batch_count']),
                         (True,'accepted',2))
        self.assertEqual(len(saved['comparisons']['candidate']),4)
        self.assertEqual(saved['comparison_batches'][0]['comparisons'],self.first)
        self.assertEqual(saved['base'],DATA['base'])
        self.assertEqual(saved['proposed'],saved['stored'])

    def test_four_pair_prerequisite_reader_requires_both_batches_and_replays_last_pair(self):
        from calibration_step_control import _controller_proven
        from calibration.controller import GAIN_NAMES
        with patch('measurement_profile.compare_controllers',side_effect=[self.first,self.second(wider_baseline=True)]):
            runs,result=compare_controller(self.run,self.candidate)
        receipt=dict(base=DATA['base'],proposed=DATA['proposed'],stored=DATA['proposed'],
            accepted=True,base_generation=14,generation=15,comparisons=runs,
            comparison_batches=self.run.metrics['controller_comparison_batches'],
            assessment=self.run.metrics['controller_comparison_assessment'])
        metrics=dict(controller_tuning=dict(state='verified',worst_discrete_pole=.98,
                stored_gains=dict(zip(GAIN_NAMES,self.candidate[2:5]))),
            commissioning=dict(controller=dict(accepted=True,generation=15)))
        current=SimpleNamespace(active=dict(payload_hex=DATA['proposed']))
        def proven(record):
            with patch('calibration_step_control._read_record',return_value=record), \
                 patch('calibration_step_control._controller_center',return_value=2048):
                return _controller_proven(current,self.run.directory,metrics)
        self.assertTrue(proven(receipt))
        def no_batches(r): r.pop('comparison_batches')
        def no_retry(r): r['comparison_batches'][0]['assessment']['retry_eligible']=False
        def omitted(r): r['comparisons']['candidate'].pop()
        def last_regression(r): r['comparisons']['candidate'][3]['below']['tracking'].update(lower=10,upper=11)
        def changed_geometry(r): r['comparisons']['candidate'][3]['below']['tracking']['from_counts']+=1
        def concealed_outlier(r):
            for p in r['comparisons']['active'][2:]: p['above']['tracking']['effort']['hold']=12
        for mutate in (no_batches,no_retry,omitted,last_regression,changed_geometry,concealed_outlier):
            with self.subTest(mutate=mutate.__name__):
                changed=deepcopy(receipt)
                mutate(changed)
                self.assertFalse(proven(changed))

    def test_rotor_single_outlier_is_visible_measurement_detail_without_warning(self):
        from guided_calibration import completion_message, stage_warnings
        from wizard_evidence import attach
        note=dict(metric='holding_rms',baseline_pwm=[15,4],candidate_pwm=[4,27.8144549],
                  envelope_upper_pwm=15,allowance_pwm=1,reason='Measured holding RMS PWM increased in one of two returns.')
        metrics=dict(map_effort_warnings=dict(rotor=[note]),
            commissioning=dict(rotor=dict(accepted=True,effort_warnings=[note])),
            device_readback=dict(generation=14,torque=0,lock=1,alarm=0))
        steps=[dict(id='rotor',state='verified',warnings=[note]),dict(id='verify',state='verified')]
        self.assertEqual(stage_warnings(metrics,'rotor'),[])
        shown=attach(steps,metrics)
        self.assertNotIn('warnings',shown[0])
        self.assertIn(['Measurement note',note['reason']],shown[0]['facts'])
        result=dict(guided=True,state='completed',stage='sequence',steps=steps,metrics=metrics)
        self.assertNotIn('Warnings',completion_message(result))
        note['candidate_pwm']=[20,28]
        self.assertEqual(stage_warnings(metrics,'rotor'),[note])
        self.assertIn('Warnings on Rotor map',completion_message(result))


if __name__=='__main__': unittest.main()
