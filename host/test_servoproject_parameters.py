"""Source profile values stay exact, stage-local and separate from activation."""
import copy
import unittest

import servoproject_profile as codec
from servoproject_parameters import record, record_transaction, table
from test_servoproject_profile import fixture
from wizard_parameters import table as wizard_table


class SourceParameterTests(unittest.TestCase):
    def setUp(self):
        generator, args = fixture()
        self.body, _ = codec.from_artifacts(generator, **args)

    def report(self, stage):
        return table(stage, record(stage, calculated=self.body, stored=self.body))

    def test_acknowledged_save_is_not_shown_as_readback_or_applied(self):
        result=record_transaction('controller',dict(state='acknowledged',intended_profile_hex=self.body.hex(),readback=False))
        self.assertIn('calculated',result)
        self.assertNotIn('stored',result);self.assertNotIn('applied',result)
        self.assertEqual(table('controller',result)['rows'][0][2:4],['Not recorded','Not recorded'])

    def test_loaded_setup_receipt_projects_only_unchanged_source_parameters(self):
        receipt=dict(intended_profile_hex=(self.body+bytes(48)).hex(),stored_profile_hex=(self.body+bytes(48)).hex())
        result=record_transaction('controller',receipt)
        self.assertEqual(result['stored']['body_hex'],self.body.hex())
        self.assertEqual(len(bytes.fromhex(receipt['stored_profile_hex'])),4892)
        with self.assertRaises(ValueError):record_transaction('controller',dict(receipt,stored_profile_hex=(self.body+b'\0').hex()))

    def test_full_maps_are_not_resized_or_legacy_pwm_scaled(self):
        report = self.report('rotor')
        self.assertEqual([len(section['rows']) for section in report['sections']], [512, 512])
        self.assertEqual(report['sections'][0]['rows'][0], ['[0]', '-32768', 'Not recorded', '-32768'])
        self.assertEqual(report['sections'][0]['rows'][-1][1], '32767')
        self.assertEqual(report['rows'][0][-2], 'model effort units')
        output = self.report('output_map')
        self.assertEqual(len(output['sections'][0]['rows']), 1025)
        self.assertEqual(output['sections'][0]['rows'][-1][1], '512')
        self.assertIn('16', output['rows'][1][-1])

    def test_source_matrices_use_original_row_order_and_float32_precision(self):
        report = self.report('observer')
        poly = next(s for s in report['sections'] if s['title'].startswith('polyK'))
        original = codec.decode(self.body)['plant']['poly_k']
        self.assertEqual(len(poly['rows']), 21)
        self.assertEqual(poly['rows'][7][0], '[1, 0]')
        for row, number in zip(poly['rows'], original):
            self.assertEqual(codec.source_float32(row[1]), number)

    def test_commit_readback_does_not_claim_runtime_application(self):
        old = codec.decode(self.body)
        old['initial_gains']['position_speed'] = 17
        old_body = codec.encode(old)
        report = table('controller', record('controller', calculated=self.body, applied=old_body, stored=self.body))
        self.assertEqual(report['rows'][0][1:4], ['50', '17', '50'])
        evidence = record_transaction('controller', dict(intended_profile_hex=self.body.hex(), stored_profile_hex=self.body.hex()))
        self.assertNotIn('applied', evidence)
        self.assertEqual(table('controller', evidence)['rows'][0][2], 'Not recorded')

    def test_unknown_or_damaged_source_record_never_falls_back_to_old_gains(self):
        evidence = record('controller', calculated=self.body)
        legacy = dict(controller_tuning=dict(candidate_gains=dict(position_gain=99)))
        self.assertIsNone(wizard_table('controller', legacy))
        for field, value in [('stage', 'rotor'), ('schema', 4), ('upstream_revision', 'other')]:
            wrong = dict(evidence, **{field: value})
            result = wizard_table('controller', dict(legacy, servoproject_parameters=dict(controller=wrong)))
            self.assertEqual(result['rows'], [])
            self.assertIn('does not match', result['note'])
        damaged = copy.deepcopy(evidence)
        damaged['calculated']['body_hex'] = '00' + damaged['calculated']['body_hex'][2:]
        damaged['calculated']['sha256'] = '0' * 64
        self.assertEqual(table('controller', damaged)['rows'], [])

    def test_values_belong_only_to_a_stage_that_ran(self):
        from wizard_evidence import attach
        metrics = dict(servoproject_parameters=dict(rotor=record('rotor', stored=self.body)))
        pending = attach([dict(id='rotor', state='pending')], metrics)[0]
        self.assertNotIn('parameter_table', pending)
        completed = attach([dict(id='rotor', state='completed')], metrics)[0]
        self.assertEqual(len(completed['parameter_table']['sections'][0]['rows']), 512)

    def test_model_stage_shows_source_artifact_before_other_maps_exist(self):
        generator, _ = fixture()
        generator['model_parameters'] = [2.5, 17.25, 3, 0.125]
        evidence = record('drive', generator=generator)
        report = table('drive', evidence)
        rows = {row[0]: row for row in report['rows']}
        self.assertEqual(rows['a'][1:4], ['2.5', 'Not recorded', 'Not stored directly'])
        self.assertEqual(rows['emf'][1], '0.125')
        self.assertNotIn('calculated', evidence)
        self.assertEqual(len(next(s for s in report['sections'] if s['title'].startswith('pwmComp'))['rows']), 256)
        self.assertNotIn('maxVelocity', rows)  # Not inferred from an unrelated configuration.


if __name__ == '__main__':
    unittest.main()
