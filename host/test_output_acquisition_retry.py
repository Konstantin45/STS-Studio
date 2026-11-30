"""A sensor interruption replaces one complete output direction, never its prefix."""
import csv
import struct
import tempfile
import unittest
from contextlib import contextmanager, nullcontext
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import calibration_models as models
import profile_transactions as profiles
from test_profile_schemas import legacy


class OutputAcquisitionRetryTests(unittest.TestCase):
    def setup_run(self, failures):
        port=object()
        self.payload=profiles.convert(legacy(),3)
        self.run=SimpleNamespace(center=2161,lo=2129,hi=2193,node=1,start_port=port,uid=bytes(12).hex(),
            session=SimpleNamespace(lock=nullcontext(),serial=port,selected=1,devices={1:{'output_correction':True}}),
            directory=Path(self.enterContext(tempfile.TemporaryDirectory())),check=Mock(),progress=Mock(),
            stream=object(),fixture='bare',metrics={},measurement_setup={'payload':self.payload},
            active={'payload_hex':self.payload.hex(),'generation':16,'loaded_output_sweep':True},
            guide=object(),args={'full_turn_output':True,'ready':True})
        self.actual=2161
        self.errors={'motor_errors':0,'output_errors':0}
        self.active=0
        self.raw=[]
        self.failed_prefix=[]
        self.failures=set(failures)
        self.run.arm=self.lease
        self.enterContext(patch('bare_sweep.BareSweep',side_effect=lambda *a:self.lease()))
        def read(port,node,addr,size):
            if (addr,size)==(9,4):
                return b'\0\0\xff\x0f'
            self.assertEqual((addr,size),(40,18))
            return bytes(16)+struct.pack('<H',self.actual)
        self.enterContext(patch.object(models.device,'read_registers',side_effect=read))
        self.recovery=self.enterContext(patch.object(models,'recover',side_effect=self.recover))

    @contextmanager
    def lease(self):
        self.active+=1
        guard=SimpleNamespace(errors=dict(self.errors))
        def move(goal,speed,label,*,settling_extension_s):
            self.assertLessEqual(self.run.hi-self.run.lo,256)
            self.assertLessEqual(abs(goal-self.actual),224)
            self.assertTrue(self.run.lo<=self.actual<=self.run.hi)
            self.assertTrue(self.run.lo<=goal<=self.run.hi)
            self.assertEqual((speed,settling_extension_s),(80,2))
            # The raw stream keeps even the last, interrupted segment.
            row=dict(tick=len(self.raw)+1,motor_tick=len(self.raw)+1,rotor=goal*1380,
                     output_tick=len(self.raw)+1,output_raw=goal)
            self.raw.append((label,dict(row)))
            if label in self.failures:
                self.actual=round((self.actual+goal)/2)
                before=dict(self.errors)
                self.errors['motor_errors']+=1
                raise models.AcquisitionInterrupted('one decoded sensor error',kind='counter_changed',
                    before=before,after=dict(self.errors),context={})
            self.actual=goal
            guard.errors=dict(self.errors)
            return [row]
        guard.move=move
        try:
            yield guard
        finally:
            self.active-=1

    def recover(self,run,error,label,*,expected_profile):
        self.assertEqual(self.active,0)
        self.assertEqual(expected_profile,self.payload)
        self.assertEqual(error.after,self.errors)
        self.failed_prefix=[r['tick'] for name,r in self.raw]
        return dict(id=1,verified=True,errors=dict(self.errors),released_counts=[self.actual,self.actual],
            released_tick=len(self.raw),released_stop={'window_ms':420})

    def records(self):
        with (self.run.directory/'output-map-records.csv').open() as file:
            return list(csv.DictReader(file))

    def test_late_fault_recaptures_each_whole_direction_with_no_partial_prefix_in_fit_csv(self):
        for index in range(1,5):
            with self.subTest(index=index):
                end=4091 if index%2 else 4
                self.setup_run({f'output-map-{index}-{end}'})
                train,holdout=models._collect_revolutions(self.run,motor_reference=True)
                self.recovery.assert_called_once()
                event,=self.run.metrics['output_directional_attempts']
                self.assertEqual((event['state'],event['max_attempts']),('recaptured',2))
                self.assertEqual(event['discarded_samples'],18)
                initial=[r['tick'] for name,r in self.raw if name.startswith(f'output-map-{index}-')
                         and name.removeprefix(f'output-map-{index}-').isdigit()]
                self.assertEqual(len(initial),19)
                self.assertTrue(set(initial).isdisjoint(r['tick'] for r in train+holdout))
                self.assertTrue(set(initial).isdisjoint(int(r['tick']) for r in self.records()))
                retry=[name for name,_ in self.raw if name.startswith(f'output-map-{index}-attempt-2-')]
                self.assertEqual(len(retry),19)
                start=4 if index%2 else 4091
                self.assertEqual(retry[0],f'output-map-{index}-attempt-2-{next(models._waypoints(start,end))[1]}')
                self.assertTrue(any('-retry-positioning-' in name for name,_ in self.raw))
                self.assertEqual(len(train),38)
                self.assertEqual(len(holdout),38)
                self.assertEqual(self.actual,self.run.center)
                self.assertEqual((self.run.lo,self.run.hi),(2129,2193))

    def test_second_late_fault_stops_before_output_fit_and_keeps_csv_empty(self):
        self.setup_run({'output-map-1-4091','output-map-1-attempt-2-4091'})
        with patch.object(profiles,'_identity',return_value=(bytes(12),{})),patch.object(
                profiles,'_status',return_value={'generation':16}),patch('measurement_profile.using',return_value=nullcontext()),patch.object(
                models,'output_map') as fit:
            with self.assertRaisesRegex(models.AcquisitionInterrupted,'attempt 2 of 2.*No partial pass'):
                models.output_candidate(self.run,self.payload)
        self.recovery.assert_called_once()
        fit.assert_not_called()
        self.assertEqual(self.records(),[])
        self.assertEqual(len(self.run.metrics['output_directional_attempts']),2)
        self.assertEqual((self.run.lo,self.run.hi),(2129,2193))

    def test_fault_during_reposition_or_recovery_stops_without_retrying_recovery(self):
        self.setup_run({'output-map-1-4091'})
        original=self.recovery.side_effect
        def recover(*args,**kwargs):
            epoch=original(*args,**kwargs)
            next_goal=next(models._waypoints(self.actual,4))[1]
            self.failures.add(f'output-map-1-retry-positioning-{next_goal}')
            return epoch
        self.recovery.side_effect=recover
        with self.assertRaises(models.AcquisitionInterrupted):
            models._collect_revolutions(self.run,motor_reference=True)
        self.recovery.assert_called_once()
        self.assertEqual(self.records(),[])
        self.assertFalse(any('-attempt-2-' in label for label,_ in self.raw))
        self.setup_run({'output-map-1-4091'})
        self.recovery.side_effect=ValueError('another error during released recovery')
        with self.assertRaisesRegex(ValueError,'another error during released recovery'):
            models._collect_revolutions(self.run,motor_reference=True)
        self.assertFalse(any('retry' in label or 'attempt-2' in label for label,_ in self.raw))
        self.assertEqual(self.records(),[])

    def test_initial_positioning_and_manual_fixture_never_retry(self):
        for label,fixture in (('output-map-0-1937','bare'),('output-map-1-4091','mounted')):
            with self.subTest(label=label):
                self.setup_run({label})
                self.run.fixture=fixture
                with self.assertRaises(models.AcquisitionInterrupted):
                    models._collect_revolutions(self.run,motor_reference=True)
                self.recovery.assert_not_called()
                self.assertEqual(self.records(),[])


if __name__=='__main__':
    unittest.main()
