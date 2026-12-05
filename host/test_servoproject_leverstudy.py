import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import servoproject_leverstudy as study
import servoproject_manual as manual
import servoproject_profile as profile
from test_servoproject_manual import run_at


class LeverStudyTests(unittest.TestCase):
    def prepare(self,folder):
        run=run_at(folder,'lever_load');rt=run.runtime
        rt.native=bytes(49);rt.install_pending=False
        rt.save=lambda body,purpose,**kw: rt.current.update(body=body,generation=rt.current['generation']+1)
        report=dict(kind='lever_load',uid=run.uid,profile_generation=28,profile_body_crc32=123,
            fixture=manual.fixture(run.args))
        return run,report,profile.decode(rt.current['body'])

    def test_candidates_change_one_factor_and_restore_after_completed_measurement(self):
        with tempfile.TemporaryDirectory() as folder:
            run,report,p=self.prepare(folder);before=run.runtime.current['body'];seen=[]
            def measured(run,trial,candidate,**kw):
                self.assertEqual(profile.decode(run.runtime.current['body'])['initial_gains'],candidate['initial_gains'])
                seen.append(kw['center_rad']);trial.update(center_rad=1.,holds=[],receipts=[])
            with patch.object(manual,'_lever',side_effect=measured):study.measure(run,report,p)
            self.assertEqual(seen,[None,1.,1.,1.]);self.assertEqual(run.runtime.current['body'],before)
            self.assertTrue(report['profile_restore_verified']);self.assertEqual(len(report['trials']),4)
            self.assertTrue((Path(folder)/'gain-study-before.bin').exists())
            names,gains=zip(*study.conditions(p['initial_gains']))
            self.assertEqual(gains[0],gains[-1]);self.assertEqual(gains[0],p['initial_gains'])
            for candidate,field in ((gains[1],'velocity_speed'),(gains[2],'inertia')):
                self.assertEqual({k for k in candidate if candidate[k]!=gains[0][k]},{field})

    def test_failed_candidate_restores_baseline_and_keeps_completed_trial(self):
        with tempfile.TemporaryDirectory() as folder:
            run,report,p=self.prepare(folder);before=run.runtime.current['body']
            def measured(run,trial,candidate,**kw):
                trial.update(center_rad=1.,holds=[],receipts=[])
                if len(report['trials'])==2:raise ValueError('measurement failed')
            with patch.object(manual,'_lever',side_effect=measured),self.assertRaisesRegex(ValueError,'measurement failed'):
                study.measure(run,report,p)
            self.assertEqual(run.runtime.current['body'],before)
            self.assertTrue(report['profile_restore_verified']);self.assertTrue(report['trials'][0]['complete'])
            self.assertFalse(report['trials'][1]['complete'])

    def test_confirmation_runs_only_candidate_for_longer_then_restores(self):
        with tempfile.TemporaryDirectory() as folder:
            run,report,p=self.prepare(folder);before=run.runtime.current['body']
            report['fixture']['gain_confirmation']=True
            def measured(run,trial,candidate,**kw):
                self.assertEqual(kw['hold_seconds'],30.)
                self.assertEqual(candidate['initial_gains']['velocity_speed'],study.conditions(p['initial_gains'])[1][1]['velocity_speed'])
                trial.update(center_rad=1.,holds=[],receipts=[])
            with patch.object(manual,'_lever',side_effect=measured) as capture:study.measure(run,report,p)
            self.assertEqual(capture.call_count,1);self.assertEqual(run.runtime.current['body'],before)
            self.assertTrue(report['profile_restore_verified'])

    def test_interrupted_write_does_not_start_another_flash_transaction(self):
        with tempfile.TemporaryDirectory() as folder:
            run,report,p=self.prepare(folder);count=[]
            def save(*args,**kwargs):
                count.append(1);run.runtime.install_pending=True;raise OSError('write interrupted')
            run.runtime.save=save
            with self.assertRaisesRegex(OSError,'interrupted'):study.measure(run,report,p)
            self.assertEqual(len(count),1);self.assertIn('restoration_required',run.metrics)
            self.assertFalse(report['profile_restore_verified'])

    def test_baseline_confirmation_keeps_profile_without_flash_writes(self):
        with tempfile.TemporaryDirectory() as folder:
            run,report,p=self.prepare(folder);before=dict(run.runtime.current)
            report['fixture'].update(gain_confirmation=True,gain_confirmation_condition='baseline')
            def measured(run,trial,candidate,**kw):
                self.assertEqual(kw['hold_seconds'],30.)
                self.assertEqual(candidate['initial_gains'],p['initial_gains'])
                trial.update(center_rad=1.,holds=[],receipts=[])
            with patch.object(run.runtime,'save') as save,patch.object(manual,'_lever',side_effect=measured):
                study.measure(run,report,p)
            save.assert_not_called();self.assertEqual(run.runtime.current,before)
            self.assertTrue(report['profile_restore_verified'])

    def test_same_physical_center_after_reboot_wrap_and_no_motion_if_fixture_displaced(self):
        with tempfile.TemporaryDirectory() as folder:
            run,report,p=self.prepare(folder)
            manual._lever(run,report,p,center_rad=1+2*math.pi,approaches=(1,-1),hold_seconds=.2)
            self.assertAlmostEqual(report['center_rad'],1)
            self.assertEqual(len(report['holds']),4)
            run.runtime.released()
            with self.assertRaisesRegex(ValueError,'confirmed return arc'):
                manual._lever(run,{},p,center_rad=1.2)

    def test_confirmed_return_is_slow_and_separate_from_holding_windows(self):
        with tempfile.TemporaryDirectory() as folder:
            run,report,p=self.prepare(folder)
            manual._lever(run,report,p,center_rad=.2,approaches=(1,-1),hold_seconds=.2,recenter_max_deg=90)
            self.assertAlmostEqual(report['center_rad'],.2)
            self.assertGreater(len(report['preparation']['rows']),100)
            self.assertLess(report['preparation']['rows'][-1]['receipt']['cycle_tick'],report['holds'][0]['rows'][0]['receipt']['cycle_tick'])
            self.assertEqual(len(report['holds']),4)

    def test_study_requires_explicit_boolean_and_reboot_plot_epochs_are_separate(self):
        with tempfile.TemporaryDirectory() as folder:
            run,report,p=self.prepare(folder)
            self.assertNotIn('gain_study',manual.fixture(run.args))
            self.assertTrue(manual.fixture(dict(run.args,gain_study=True))['gain_study'])
            with self.assertRaises(ValueError):manual.fixture(dict(run.args,gain_study=1))
        bundle=dict(plots=[dict(title='Output',series=[dict(label='Position',x=[0,.5,1],y=[1,2,3])])])
        with patch.object(manual,'plot_bundle',return_value=bundle):
            out=study.plots(dict(trials=[dict(condition='before'),dict(condition='after')]))
        series=out['plots'][0]['series'];self.assertEqual(series[0]['x'],[0,.5,1]);self.assertEqual(series[1]['x'],[2,2.5,3])
        self.assertIn('Reboot downtime omitted',out['time_axis'])

    def test_bare_confirmation_needs_explicit_fixture_and_no_fictitious_load(self):
        with tempfile.TemporaryDirectory() as folder:
            run,_,_=self.prepare(folder)
            args=dict(run.args,fixture='bare',gain_study=True,gain_confirmation=True,unloaded_confirmed=True,load_mass_g=0,lever_distance_mm=0)
            self.assertEqual(manual.fixture(args)['type'],'bare')
            for update in (dict(unloaded_confirmed=False),dict(gain_confirmation=False),dict(load_mass_g=200)):
                with self.assertRaises(ValueError):manual.fixture(dict(args,**update))


if __name__=='__main__':unittest.main()
