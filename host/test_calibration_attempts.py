"""Unfinished preparation preserves receipts, but never erases measured failures."""
import copy
import csv
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import calibration_attempts as attempts
import calibration_step_control as control
import drive_range
from test_calibration_start_stage import PROFILE


class IncompleteAttemptTests(unittest.TestCase):
    def setUp(self):
        self.root=Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.folder=self.root/('a'*32)
        self.folder.mkdir()
        self.basis=dict(version=2,build='same-build',native_settings='same-units',sensors=[1,1,2,2,6000000])
        self.run=SimpleNamespace(directory=self.root/('f'*32),node=1,uid=PROFILE['uid'],active=dict(PROFILE),
                                 args={},metrics=dict(commissioning_basis=self.basis))
        self.pending=dict(level=60,physical_sign=-1,repeat=1)
        self.report=dict(state='rejected',start_method='released_direct_pwm_v1',working_pwm=None,levels=[],
            current_pwm=60,physical_sign=-1,repeat=1,
            probes=[dict(level=40,physical_sign=1,repeat=1,working=False),
                    dict(level=45,physical_sign=1,repeat=1,working=True)],
            acquisition_outcome=drive_range.PreparationIncomplete('no launch').receipt('range',**self.pending))
        self.result=dict(run_id=self.folder.name,id=1,uid=PROFILE['uid'],fixture='bare',guided=True,state='rejected',
            test_stage='range',steps=[dict(id='range',state='rejected')],metrics=dict(
                commissioning_basis=self.basis,selected_stage_sensor_conf=4,drive_range=self.report,
                pwm_start_errors=[2,1],device_readback=dict(torque=0,lock=1,alarm=0,generation=PROFILE['generation']),
                measurement_profiles=dict(range=[dict(restored=True,drive_path='A5 direct PWM with released starts',
                    generation=PROFILE['generation'],base_crc32=PROFILE['crc32'],crc32=PROFILE['crc32'])])))
        self.rows=[dict(stage='threshold-45-+1-1-attempt-1',applied_pwm=45,native=2070,motor_errors=2,output_errors=1),
                   dict(stage='released',applied_pwm=0,native=2077,motor_errors=2,output_errors=1)]
        self.save()

    def save(self):
        for name,value in (('result.json',self.result),('drive-range.json',self.report),
                           ('active-before.json',PROFILE),('active-after.json',PROFILE)):
            (self.folder/name).write_text(json.dumps(value))
        with (self.folder/'samples.csv').open('w',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=list(self.rows[0]))
            writer.writeheader()
            writer.writerows(self.rows)

    def accepted(self):
        folder=self.root/('b'*32)
        folder.mkdir()
        record=copy.deepcopy(self.result)
        record.update(run_id=folder.name,state='completed')
        record['steps']=[dict(id='range',state='completed')]
        record['metrics']['drive_range']=dict(state='qualified',working_pwm=[45,60])
        for name,value in (('result.json',record),('active-before.json',PROFILE),('active-after.json',PROFILE)):
            (folder/name).write_text(json.dumps(value))
        return folder

    def test_typed_preparation_keeps_old_receipt_and_partial_observations(self):
        classified=attempts.incomplete_stages(self.run,self.folder,self.result,4)
        self.assertEqual(set(classified),{'range'})
        attempts.remember(self.run,classified)
        attempts.check_range(self.run,[45,60])
        with self.assertRaisesRegex(ValueError,'completed 4% PWM probe'):
            attempts.check_range(self.run,[40,60])
        self.assertEqual(self.result['steps'][0]['state'],'rejected')
        self.assertNotIn('probes',self.run.metrics['incomplete_prerequisite_attempts'][0])

    def test_latest_input_skips_incomplete_but_not_completed_bad_probe_in_domain(self):
        accepted=self.accepted()
        selected=control._latest_input(self.run,[self.folder,accepted],'range',4)
        self.assertEqual(selected[0],accepted)
        self.report['probes'][0]['level']=50
        self.save()
        with self.assertRaisesRegex(ValueError,'completed 5% PWM probe'):
            control._latest_input(self.run,[self.folder,accepted],'range',4)

    def test_complete_failed_quality_is_still_latest_evidence(self):
        accepted=self.accepted()
        self.report.pop('acquisition_outcome')
        self.save()
        with self.assertRaisesRegex(ValueError,'did not pass'):
            control._latest_input(self.run,[self.folder,accepted],'range',4)

    def test_saved_model_uses_accepted_range_and_ignores_older_incomplete_attempt(self):
        model_folder=self.accepted()
        record=json.loads((model_folder/'result.json').read_text())
        record['steps']=[dict(id='drive',state='completed')]
        record['metrics']['motor_model']=dict(status='fitted',qualified_for_control=True)
        (model_folder/'result.json').write_text(json.dumps(record))
        model=dict(status='fitted',qualified_for_control=True,qualified_pwm=[45,60])
        with patch.object(control,'_refit_model',return_value=(model,(.0005,.001))):
            selected=control._saved_model(self.run,[self.folder,model_folder],4)
        self.assertEqual(selected[0],model_folder)
        self.assertEqual(selected[1]['operating_pwm'],[45,60])
        # An accepted range newer than the unfinished attempt replaces its
        # partial observations. It cannot invalidate the newer measurement.
        latest=self.root/('c'*32)
        latest.mkdir()
        current=copy.deepcopy(record)
        current.update(run_id=latest.name,test_stage='range')
        current['steps']=[dict(id='range',state='completed')]
        current['metrics']['drive_range']['working_pwm']=[55,60]
        for name,value in (('result.json',current),('active-before.json',PROFILE),('active-after.json',PROFILE)):
            (latest/name).write_text(json.dumps(value))
        self.report['probes'][0]['level']=55
        self.save()
        self.run.incomplete_inputs={}
        with patch.object(control,'_refit_model',return_value=(model,(.0005,.001))):
            selected=control._saved_model(self.run,[latest,self.folder,model_folder],4)
        self.assertEqual(selected[1]['operating_pwm'],[55,60])
        self.assertEqual(self.run.incomplete_inputs,{})

    def test_history_preserves_old_pass_without_relabeling_current_attempt(self):
        import calibration_history
        accepted=self.accepted()
        os.utime(accepted/'result.json',ns=(1,1))
        self.run.guide=SimpleNamespace(steps={'controller':{}})
        self.run.metrics['selected_stage_sensor_conf']=4
        calibration_history.record_prerequisite_steps(self.run)
        rows=self.run.metrics['prerequisite_steps']
        self.assertEqual([(r['id'],r['source_run']) for r in rows],[('range',accepted.name)])
        self.assertEqual(self.result['steps'][0]['state'],'rejected')

    def test_incomplete_attempt_requires_same_conditions_release_and_no_pending_pulse(self):
        original=copy.deepcopy(self.result)
        original_rows=copy.deepcopy(self.rows)
        for case in ('build','sensor','torque','restore','errors','pending-pulse','measured-pending','profile'):
            with self.subTest(case=case):
                self.result=copy.deepcopy(original)
                self.report=self.result['metrics']['drive_range']
                self.rows=copy.deepcopy(original_rows)
                m=self.result['metrics']
                if case=='build':m['commissioning_basis']['build']='other'
                elif case=='sensor':m['selected_stage_sensor_conf']=0
                elif case=='torque':m['device_readback']['torque']=1
                elif case=='restore':m['measurement_profiles']['range'][0]['restored']=False
                elif case=='errors':self.rows[-1]['motor_errors']=3
                elif case=='pending-pulse':self.rows.insert(0,dict(self.rows[0],stage='threshold-60--1-1-attempt-1',applied_pwm=-60))
                elif case=='measured-pending':self.report['probes'].append(dict(self.pending,working=False))
                self.save()
                if case=='profile':(self.folder/'active-before.json').write_text(json.dumps(dict(PROFILE,generation=13)))
                self.assertEqual(attempts.incomplete_stages(self.run,self.folder,self.result,4),{})

    def test_legacy_complete_preparation_budget_is_structural_not_message_matching(self):
        self.report.pop('acquisition_outcome')
        series='pwm-prepare-threshold-60--1-1-attempt-1'
        self.result['metrics']['pwm_preparation']=[dict(series=series,attempt=i,stop_tick=100+i,
            released_end_counts=2077,accepted_interval_counts=[2065,2074]) for i in range(1,13)]
        self.rows[-1]['stage']=series+'-direct-12-released'
        self.result['message']='Unrelated localized wording'
        self.save()
        self.assertEqual(set(attempts.incomplete_stages(self.run,self.folder,self.result,4)),{'range'})
        self.result['metrics']['pwm_preparation'][-1].pop('stop_tick')
        self.assertEqual(attempts.incomplete_stages(self.run,self.folder,self.result,4),{})

    def test_measure_writes_typed_preparation_but_not_quality_rejection(self):
        for error,typed in ((drive_range.PreparationIncomplete('no launch'),True),
                            (drive_range.RangeRejected('bad measured response'),False)):
            run=SimpleNamespace(cap=60,metrics={},progress=lambda *a:None)
            saved=[]
            with patch.object(drive_range,'probe',side_effect=error),self.assertRaises(drive_range.RangeRejected):
                drive_range.measure(run,lambda report:saved.append(copy.deepcopy(report)))
            final=saved[-1]
            self.assertEqual(final['state'],'rejected')
            self.assertEqual('acquisition_outcome' in final,typed)
            if typed:
                self.assertEqual(final['acquisition_outcome']['pending'],dict(level=10,physical_sign=1,repeat=1))


if __name__=='__main__':
    unittest.main()
