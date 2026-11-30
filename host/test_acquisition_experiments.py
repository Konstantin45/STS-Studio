import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

import acquisition_experiments as experiments
from acquisition_recovery import AcquisitionInterrupted


class ExperimentRetryTests(unittest.TestCase):
    def setUp(self):
        folder=tempfile.TemporaryDirectory();self.addCleanup(folder.cleanup)
        self.run=SimpleNamespace(directory=Path(folder.name),metrics={},stream=io.StringIO(),
            active={'payload_hex':'0401'},measurement_setup=None,cap=120,progress=Mock())
        self.error=AcquisitionInterrupted('one read failed',kind='counter_changed',before={},after={},context={})

    def test_restarts_entire_experiment_and_archives_partial_rows_and_report(self):
        reports=[]
        def measure():
            rows=[];reports.append(rows)
            self.run.metrics['encoder_health']={'state':'running','moves':rows}
            self.run.stream.write('first direction\n');rows.append({'direction':1})
            if len(reports)==1:raise self.error
            self.run.stream.write('other direction\n');rows.append({'direction':-1})
            self.run.metrics['encoder_health']['state']='ok'
            return 'fresh result'
        with patch.object(experiments,'recover',return_value={'id':'epoch-1','verified':True,
                'errors':{'motor_errors':1,'output_errors':0}}) as recovery:
            result=experiments.repeat(self.run,'encoders','encoder_health',measure)
        self.assertEqual(result,'fresh result');recovery.assert_called_once()
        attempts=self.run.metrics['acquisition_experiments']['encoders']
        self.assertEqual([a['state'] for a in attempts],['incomplete','recorded'])
        self.assertEqual([len(a['report']['moves']) for a in attempts],[1,2])
        self.assertEqual(attempts[0]['samples']['end'],attempts[1]['samples']['start'])
        self.assertEqual(attempts[0]['recovery_epoch'],'epoch-1')
        saved=json.loads((self.run.directory/'encoders-attempt-1.json').read_text())
        self.assertEqual(saved['report']['moves'],[{'direction':1}])

    def test_exactly_one_retry_and_no_recovery_for_untyped_or_failed_restore(self):
        for problem in (self.error,ValueError('clock reset'),OSError('connection lost')):
            with self.subTest(problem=type(problem)):
                self.run.metrics={}
                operation=Mock(side_effect=problem)
                with patch.object(experiments,'recover',return_value={'id':'e','verified':True,
                        'errors':{'motor_errors':1,'output_errors':0}}) as recovery:
                    with self.assertRaises(type(problem)):
                        experiments.repeat(self.run,'encoders','encoder_health',operation)
                self.assertEqual(operation.call_count,2 if problem is self.error else 1)
                self.assertEqual(recovery.call_count,1 if problem is self.error else 0)
        self.run.metrics={}
        with patch.object(experiments,'recover') as recovery:
            with self.assertRaisesRegex(ValueError,'restore'):
                experiments.repeat(self.run,'output_filter','as5600',Mock(side_effect=self.error),
                    before_retry=Mock(side_effect=ValueError('restore not verified')))
        recovery.assert_not_called()

    def test_changed_experiment_geometry_is_not_retried(self):
        def operation():
            self.run.cap=130
            raise self.error
        with patch.object(experiments,'recover') as recovery:
            with self.assertRaisesRegex(ValueError,'geometry'):
                experiments.repeat(self.run,'encoders','encoder_health',operation)
        recovery.assert_not_called()


if __name__=='__main__':unittest.main()
