"""Display projection of measured coefficients, including an actual retained trial."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

from calibration_archive import list_runs
from wizard_evidence import attach
from wizard_parameters import hydrate, table


class ParameterTests(unittest.TestCase):
    def setUp(self):
        self.fixture=json.loads((Path(__file__).parent/'testdata/parameters_30101.json').read_bytes())
        self.metrics=hydrate(self.fixture['metrics'], lambda name:self.fixture['files'].get(name,{}))

    def rows(self, stage, metrics=None):
        report=table(stage,self.metrics if metrics is None else metrics)
        return {row[0]:row[1:] for row in report['rows']}

    def test_actual_retained_controller_never_labels_proposal_as_applied(self):
        rows=self.rows('controller')
        self.assertEqual(rows['Position P'][:2],['9','6'])
        self.assertEqual(rows['Speed P'][:2],['1','12'])
        self.assertEqual(rows['Speed I'][:2],['7','5'])
        self.assertEqual(self.fixture['metrics']['commissioning']['controller']['accepted'],False)

    def test_actual_disabled_observer_and_signed_maps_use_firmware_units(self):
        observer=self.rows('observer')
        self.assertEqual(observer['Feature enabled'][:2],['On','Off'])
        self.assertEqual(observer['Minimum model drive'][:3],['5','Off','% PWM'])
        self.assertEqual(observer['Maximum model drive'][:3],['6','Off','% PWM'])
        self.assertEqual(observer['Position correction'][:2],['0.404816','Off'])
        self.assertEqual(self.rows('output_map')['Angle correction map'][:3],
            ['128 coefficients; -2 to 2.25']*2+['output counts'])
        self.assertEqual(self.rows('rotor')['Periodic force map'][:3],
            ['128 coefficients; -0.9 to 1']*2+['% PWM'])

    def test_model_is_not_presented_as_a_saved_firmware_coefficient(self):
        rows=self.rows('drive')
        self.assertEqual(rows['Damping'][:2],['0','Host model'])
        self.assertEqual(rows['Input gain'][0],'455.592')

    def test_hysteresis_trial_is_separate_from_restored_readback(self):
        rows=self.rows('output_filter',dict(as5600=dict(trial_conf=4,active_conf=0)))
        self.assertEqual(rows['Hysteresis'][:3],['1','0','output counts'])

    def test_absent_readback_remains_unknown_and_pending_step_has_no_parameters(self):
        report=self.rows('controller',dict(controller_tuning=dict(candidate_gains=dict(position_gain=7))))
        self.assertEqual(report['Position P'][:2],['7','Not recorded'])
        self.assertIsNone(table('controller',{}))
        self.assertIsNone(table('controller',dict(commissioning=None)))
        steps=attach([dict(id='controller',state='pending',parameter_table={'rows':[['stale']]})],self.metrics)
        self.assertNotIn('parameter_table',steps[0])
        done=attach([dict(id='controller',state='retained')],self.metrics)
        self.assertEqual(done[0]['parameter_table']['rows'][0][1:3],['9','6'])

    def test_wrong_checkpoint_generation_or_damaged_profile_cannot_supply_values(self):
        for mutate in ('generation','payload'):
            files=copy.deepcopy(self.fixture['files'])
            if mutate=='generation': files['controller-comparison.json']['generation']+=1
            else: files['controller-comparison.json']['stored']='00'
            metrics=hydrate(self.fixture['metrics'],lambda name:files.get(name,{}))
            report=table('controller',metrics)
            if mutate=='generation': self.assertIsNone(report)
            else: self.assertEqual(report['rows'][0][2],'Not recorded')
        self.assertNotIn('parameters',self.fixture['metrics']['commissioning']['controller'])

    def test_archive_chain_projection_restores_old_record_parameters_without_file_changes(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);uid='a'*24;run='b'*32;directory=root/uid/'id-1'/run
            directory.mkdir(parents=True)
            result=dict(id=1,uid=uid,run_id=run,chain_id=run,stage='sequence',guided=True,state='completed',
                steps=[dict(id='controller',state='retained')],metrics=self.fixture['metrics'])
            for name,data in dict(self.fixture['files'],**{'result.json':result}).items():
                (directory/name).write_text(json.dumps(data),encoding='utf-8')
            original={p.name:p.read_bytes() for p in directory.iterdir()}
            records=list_runs(root,uid=uid,include_stage_results=True)
            row=records[0]['chain_steps'][0]['parameter_table']['rows'][0]
            self.assertEqual(row[1:3],['9','6'])
            self.assertEqual(original,{p.name:p.read_bytes() for p in directory.iterdir()})


if __name__=='__main__':
    unittest.main()
