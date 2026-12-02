import copy
import hashlib
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import servoproject_calibration as workflow
import servoproject_profile as profile
import servoproject_slot as slot
import servoproject_setup as setup
import test_servoproject_calibration as fixtures


class FirmwareContinuationTests(unittest.TestCase):
    setUp=fixtures.WorkflowTests.setUp
    run_job=fixtures.WorkflowTests.run_job
    configuration=fixtures.WorkflowTests.configuration
    old_build='370657d0d3d3ca9eec9b6b7e37e49e8f'
    new_build='6146dab727867fb1eccca1ddb629e80c'

    def prepare_failure(self):
        self.configuration(model_bytes=4892)
        self.reconfigure(build_id=self.old_build)
        def fail_baseline(run,key):
            self.perform(run,key)
            if key=='rotor':raise ValueError('First baseline return acquisition failed')
        with patch.object(workflow.Run,'perform',fail_baseline):before=self.run_job()
        self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],31)
        self.performed=[];self.runtime.save.reset_mock();self.runtime.snapshot.reset_mock()
        return before

    def reconfigure(self,**changes):
        value=json.loads(self.config['_source_bytes']);value.update(changes)
        raw=(json.dumps(value,indent=2)+'\n').encode()
        self.config.clear();self.config.update(value,sha256=hashlib.sha256(raw).hexdigest(),_source_bytes=raw)
        return raw

    def test_reviewed_build_rechecks_controller_then_continues_without_repeating_first_four_stages(self):
        before=self.prepare_failure();previous=Path(before['directory'])
        original={name:(previous/name).read_bytes() for name in ('result.json','configuration.json')}
        after_config=self.reconfigure(build_id=self.new_build)
        after=self.run_job(request_id='continue-023',chain_id=before['chain_id'],start_stage='controller')
        self.assertEqual(after['state'],'completed')
        self.assertEqual(self.performed,['controller','rotor','output_map','returns','verify'])
        self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],255)
        self.assertTrue(all(next(s for s in after['steps'] if s['id']==key)['state']=='completed'
                            for key in workflow.PLAN[:4]))
        change=after['metrics']['configuration_changes'][-1]
        self.assertEqual(change['changes'],{'build_id':dict(before=self.old_build,after=self.new_build)})
        self.assertEqual(change['before_sha256'],before['configuration_sha256'])
        self.assertEqual(change['after_sha256'],hashlib.sha256(after_config).hexdigest())
        self.assertEqual(change['acquisition_firmware']['verified_slot_sha256'],before['committed_slot_sha256'])
        self.assertEqual(change['acquisition_firmware']['expected_slot_sha256'],before['committed_slot_sha256'])
        for name,data in original.items():self.assertEqual((previous/name).read_bytes(),data)
        self.assertEqual((Path(after['directory'])/'configuration.json').read_bytes(),after_config)

    def test_unreviewed_build_or_other_setting_changes_remain_rejected_before_io(self):
        before=self.prepare_failure();old=copy.deepcopy(self.config)
        for changes in (dict(build_id='99'*16),dict(build_id=self.new_build,model_bytes=4844),
                        dict(build_id=self.new_build,drive_acquisition_period_s=.01),
                        dict(build_id=self.new_build,arm=dict(pwm_max=121))):
            self.config.clear();self.config.update(copy.deepcopy(old));self.reconfigure(**changes)
            with self.subTest(changes=changes),self.assertRaisesRegex(ValueError,'completed prerequisites'):
                self.run_job(request_id=str(changes),chain_id=before['chain_id'],start_stage='controller')
        self.runtime.snapshot.assert_not_called();self.runtime.save.assert_not_called()
        self.config.clear();self.config.update(copy.deepcopy(old));self.reconfigure(build_id=self.new_build)
        missing=dict(before);missing.pop('committed_slot_sha256')
        with self.assertRaisesRegex(ValueError,'exact committed profile hash'):
            workflow.configuration_change(missing,Path(before['directory'])/'result.json',self.config,'controller')

    def test_changed_device_profile_never_runs_rotor_or_claims_verified_migration(self):
        before=self.prepare_failure();self.reconfigure(build_id=self.new_build)
        current=self.runtime.current;p=profile.decode(current['body']);p['maximum_velocity']+=1
        self.raw=slot.encode(profile.encode(p),native49=current['native49'],generation=current['generation']+1)
        self.runtime.current=slot.decode(self.raw)
        after=self.run_job(request_id='changed-slot',chain_id=before['chain_id'],start_stage='controller')
        self.assertEqual(after['state'],'failed');self.assertIn('Committed profile changed',after['message'])
        self.assertEqual(self.performed,[]);self.runtime.save.assert_not_called()
        self.assertNotIn('verified_slot_sha256',after['metrics']['configuration_changes'][-1]['acquisition_firmware'])
        retry=self.run_job(request_id='changed-slot-again',chain_id=before['chain_id'],start_stage='controller')
        self.assertEqual(retry['state'],'failed');self.assertIn('Committed profile changed',retry['message'])
        self.assertEqual(self.performed,[]);self.runtime.save.assert_not_called()

    def prepare_drive_failure(self):
        transitions=[(pair,proof) for pair,proof in workflow.REVIEWED_FIRMWARE_CONTINUATIONS.items()
                     if pair[0]==self.new_build and proof.get('calculators')]
        self.assertEqual(len(transitions),1)
        pair,proof=transitions[0]
        self.configuration(model_bytes=4892,setup_calculator='old-pinned')
        self.reconfigure(build_id=pair[0])
        def fail_model(run,key):
            self.perform(run,key)
            if key=='drive':raise ValueError('Original PWM table endpoint 1025 was rejected')
        with patch.object(workflow.Run,'perform',fail_model):before=self.run_job()
        self.assertEqual(profile.decode(self.runtime.current['body'])['provenance']['stage_mask'],7)
        self.performed=[];self.runtime.snapshot.reset_mock();self.runtime.save.reset_mock()
        return before,pair,proof

    def test_reviewed_pwm_domain_and_pinned_calculator_repeat_drive_only_after_saved_prerequisites(self):
        before,pair,proof=self.prepare_drive_failure();previous=Path(before['directory'])
        original={name:(previous/name).read_bytes() for name in ('result.json','configuration.json')}
        self.reconfigure(build_id=pair[1],setup_calculator='uint16-pinned')
        identities={'old-pinned':proof['calculators']['before'],'uint16-pinned':proof['calculators']['after']}
        with patch.object(setup,'artifact_identity',side_effect=identities.__getitem__) as identify:
            after=self.run_job(request_id='continue-024',chain_id=before['chain_id'],start_stage='drive')
        self.assertEqual(after['state'],'completed')
        self.assertEqual(self.performed,['drive','controller','rotor','output_map','returns','verify'])
        self.assertEqual([c.args[0] for c in identify.call_args_list],['old-pinned','uint16-pinned'])
        change=after['metrics']['configuration_changes'][-1]
        self.assertEqual(set(change['changes']),{'build_id','setup_calculator'})
        self.assertEqual(change['acquisition_firmware']['calculators'],proof['calculators'])
        self.assertEqual(change['acquisition_firmware']['verified_slot_sha256'],before['committed_slot_sha256'])
        for name,data in original.items():self.assertEqual((previous/name).read_bytes(),data)

    def test_calculator_migration_rejects_unpinned_or_wrong_variant_and_other_settings_before_io(self):
        before,pair,proof=self.prepare_drive_failure();old=copy.deepcopy(self.config)
        identities={'old-pinned':proof['calculators']['before'],'uint16-pinned':proof['calculators']['after'],
                    'wrong-variant':proof['calculators']['before']}
        cases=[(dict(build_id=pair[1],setup_calculator='wrong-variant'),'calculator'),
               (dict(build_id=pair[1]),'completed prerequisites'),
               (dict(build_id='99'*16,setup_calculator='uint16-pinned'),'completed prerequisites'),
               (dict(build_id=pair[1],setup_calculator='uint16-pinned',drive_acquisition_period_s=.02),'completed prerequisites')]
        for index,(changes,message) in enumerate(cases):
            self.config.clear();self.config.update(copy.deepcopy(old));self.reconfigure(**changes)
            with self.subTest(changes=changes),patch.object(setup,'artifact_identity',side_effect=identities.__getitem__),\
                    self.assertRaisesRegex(ValueError,message):
                self.run_job(request_id='invalid-calculator-'+str(index),chain_id=before['chain_id'],start_stage='drive')
        self.config.clear();self.config.update(copy.deepcopy(old));self.reconfigure(build_id=pair[1],setup_calculator='unpinned')
        with patch.object(setup,'artifact_identity',side_effect=ValueError('Unpinned calculator artifact')),\
                self.assertRaisesRegex(ValueError,'Unpinned'):
            self.run_job(request_id='unpinned',chain_id=before['chain_id'],start_stage='drive')
        self.runtime.snapshot.assert_not_called();self.runtime.save.assert_not_called()


if __name__=='__main__':unittest.main()

