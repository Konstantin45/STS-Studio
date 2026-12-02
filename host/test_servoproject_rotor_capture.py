import copy
import json
import math
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

from servoproject_calibration import Run
from servoproject_bootstrap import bootstrap_profile
import servoproject_profile as profile
import servoproject_slot as slot
from servoproject_rotor import plot_experiments
from host.test_servoproject_archive import native


class RotorCaptureTests(unittest.TestCase):
    def setUp(self):
        folder=tempfile.TemporaryDirectory();self.addCleanup(folder.cleanup)
        self.run=object.__new__(Run);self.run.directory=Path(folder.name)
        self.run.id='11'*16;self.run.stop=threading.Event();self.run.metrics={}
        self.run.steps={'rotor':{}}
        self.run.config={'acquisition_period_s':.02,'drive_acquisition_period_s':.01}
        self.run.plots=Mock();self.run.parameters=Mock();self.run.progress=Mock()
        base,_=bootstrap_profile(maximum_velocity=1000,chain_id='11'*16)
        p=profile.decode(base);p['flags']=profile.INTERNAL_FF;p['provenance']['stage_mask']=31
        self.before=profile.encode(p)
        self.rt=self.run.runtime=Mock();self.rt.install_pending=False
        self.rt.current=slot.decode(slot.encode(self.before,native49=native(),generation=8))
        def save(body,purpose):
            self.rt.current=slot.decode(slot.encode(body,native49=native(),generation=self.rt.current['generation']+1))
            return {'intended_profile_hex':body.hex()}
        self.rt.save.side_effect=save
        self.rt.returns.return_value={'motor_rms_rad':.001,'output_gap_rad':.002,'output_scatter_rad':.001}
        self.fit=self.enterContext(patch('servoproject_rotor.fit',return_value=(
            SimpleNamespace(cogging=[2]*512,reducedFriction=[3]*512),{})))
        self.enterContext(patch('diagnostics.servoproject_oracle.plot_export.export_plots',return_value={'plots':[]}))

    def rows(self,count):
        return [[i*.01,0,5*math.sin(phase*math.pi/32)+(3 if sample%2 else -3),phase*32]
                for i,(sample,phase) in enumerate((s,p) for s in range(count) for p in range(64))]

    def captures(self,attempts):
        queue=iter(attempts);prepared=[]
        def capture(recipe,stage):
            self.assertEqual((recipe.level,recipe.period),(0,.01))
            prepared.append(self.rt.current['body'])
            self.assertTrue(all(body==prepared[0] for body in prepared))
            rows=next(queue)
            if isinstance(rows,Exception):raise rows
            result={'rows':rows,'provenance':recipe.provenance,'cadence':{'mean_device_period_s':.01}}
            (self.run.directory/(stage+'-capture.json')).write_text(json.dumps(result))
            return result
        self.rt.capture.side_effect=capture

    def test_sparse_then_complete_pools_unchanged_rows_and_keeps_independent_time_series(self):
        first,second=self.rows(8),self.rows(8);original=copy.deepcopy([first,second])
        self.captures([first,second]);self.run.perform('rotor')
        self.assertEqual(self.rt.capture.call_count,2);self.fit.assert_called_once_with(first+second)
        self.assertEqual([first,second],original)
        evidence=json.loads((self.run.directory/'rotor-experiments.json').read_bytes())
        self.assertTrue(evidence['complete']);self.assertEqual(evidence['phase_samples'],[16]*64)
        self.assertEqual([(e['file'],e['row_start'],e['row_count']) for e in evidence['experiments']],
                         [('rotor-capture.json',0,512),('rotor-2-capture.json',512,512)])
        for name in ('rotor-baseline-controller','rotor-candidate'):
            saved=next(profile.decode(c.args[0]) for c in self.rt.save.call_args_list if c.args[1]==name)
            self.assertEqual(saved['flags'],profile.INTERNAL_FF)
            self.assertEqual(saved['initial_gains'],profile.decode(self.before)['initial_gains'])
        bundle={'plots':[{'id':'servoproject-rotor-3','series':[{'label':'PWM','x':[r[0] for r in first+second],
                    'y':[r[2] for r in first+second]}]}]}
        plotted=plot_experiments(bundle,first+second,evidence['experiments'])['plots'][0]['series']
        self.assertEqual(len(plotted),2)
        self.assertEqual([s['x'] for s in plotted],[[r[0]-rows[0][0] for r in rows] for rows in original])
        self.assertIn('experiment 2',plotted[1]['label'])

    def test_sufficient_coverage_with_failed_fit_never_recaptures_and_restores_saved_stages(self):
        self.captures([self.rows(16)]);self.fit.side_effect=ValueError('held-out improvement failed')
        with self.assertRaisesRegex(ValueError,'held-out improvement'):self.run.perform('rotor')
        self.rt.capture.assert_called_once();self.fit.assert_called_once()
        self.assertEqual(self.rt.current['body'],self.before)
        self.assertEqual(profile.decode(self.rt.current['body'])['provenance']['stage_mask'],31)

    def test_incomplete_second_experiment_is_not_pooled_and_restores_accepted_profile(self):
        failure=TimeoutError('second capture interrupted')
        self.captures([self.rows(8),failure])
        with self.assertRaises(TimeoutError) as caught:self.run.perform('rotor')
        self.assertIs(caught.exception,failure);self.assertEqual(self.rt.capture.call_count,2)
        self.fit.assert_not_called();self.assertEqual(self.rt.current['body'],self.before)
        evidence=json.loads((self.run.directory/'rotor-experiments.json').read_bytes())
        self.assertFalse(evidence['complete']);self.assertEqual(evidence['phase_samples'],[8]*64)
        self.assertEqual(len(evidence['experiments']),1)

    def test_exceeded_return_guideline_retains_all_trials_and_candidate_map(self):
        self.captures([self.rows(16)])
        baseline=[dict(motor_rms_rad=.001+x,output_gap_rad=.002,output_scatter_rad=.001)
                  for x in (0,.0001,.0002)]
        candidate=[dict(row,motor_rms_rad=.1) for row in baseline]
        self.rt.returns.side_effect=baseline+candidate
        self.run.perform('rotor')
        report=self.run.metrics['rotor_returns']
        self.assertEqual(report['baseline'],baseline);self.assertEqual(report['candidate'],candidate)
        self.assertEqual(len(report['checks']),3);self.assertFalse(report['passed'])
        self.assertEqual(report['assessment'],'exceeded');self.assertTrue(report['informational'])
        motor=report['checks'][0]
        self.assertAlmostEqual(motor['upper_bound'],.0011+.0002+2*(2*math.pi/4096/32))
        self.assertIn(f"{motor['upper_bound']:.9g} rad",report['reason'])
        self.assertFalse(motor['median_passed']);self.assertTrue(motor['spread_passed'])
        self.assertTrue(all(check['median_passed'] and check['spread_passed'] for check in report['checks'][1:]))
        candidate_body=next(c.args[0] for c in self.rt.save.call_args_list if c.args[1]=='rotor-candidate')
        self.assertEqual(self.rt.current['body'],candidate_body)
        self.assertNotIn('rotor-restore',[c.args[1] for c in self.rt.save.call_args_list])


if __name__=='__main__':unittest.main()
