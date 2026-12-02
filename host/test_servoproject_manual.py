from dataclasses import dataclass
import math
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

import servoproject_manual as manual
import servoproject_profile as profile
from servoproject_bootstrap import bootstrap_profile
from servoproject_runner import Stopped


@dataclass
class Receipt:
    cycle_tick:int
    motor_tick:int
    output_tick:int
    motor_count:int
    output_count:int
    motor_unwrapped:int
    output_raw:int
    physical_pwm:int
    pwm_tick:int
    sequence:int


class Servo:
    positionUpscaling=32
    def __init__(self,rt):self.rt=rt;self.refPos=0;self.request=(0.,0.,None)
    def getScaling(self):return 2*math.pi/4096
    def getOffset(self):return 0
    def getPosition(self,output=True):return self.rt.position+(0 if output else .04)
    def getControlError(self,output=True):return 0 if output else .001
    def setReference(self,pos,vel,effort):
        self.refPos=round(pos/self.getScaling()*32);self.request=(self.refPos/32*self.getScaling(),vel,None)
    def setOpenLoopControlSignal(self,pwm,raw):self.request=(None,0,pwm)


class Runtime:
    def __init__(self):
        p=profile.decode(bootstrap_profile(maximum_velocity=1000,chain_id='11'*16)[0])
        p['initial_gains']['outer_speed']=2
        self.current=dict(body=profile.encode(p),generation=28,body_crc32=123)
        self.tick=100000;self.number=0;self.motor=100;self.duty=0;self.edge=self.tick;self.position=1.
        self.period=.01;self.source=None;self.releases=0;self.commands=[];self.cancel_at=None;self.move_clamp=False
        self.save=Mock(side_effect=AssertionError('Manual measurement wrote the profile'))
    def arm(self,recipe,period=None):
        self.released();self.period=period or .01;self.source=SimpleNamespace(servo=Servo(self),
            bus=SimpleNamespace(lease_ticks=1500000,last_receipt=self._row()))
    def _row(self):
        return Receipt(self.tick,self.tick-20,self.tick-40,self.number+1,self.number+1,self.motor,
            round(self.position*4096/(2*math.pi))%4096,self.duty,self.edge,self.number+1)
    def cycle(self):
        self.number+=1;self.tick+=round(self.period*6000000)
        if self.number==self.cancel_at:raise Stopped('Cancelled')
        pos,vel,pwm=self.source.servo.request
        if pos is not None:self.position=pos
        if self.duty:self.motor+=self.duty
        if self.move_clamp and self.duty:self.position+=.02
        row=self._row();self.source.bus.last_receipt=row
        if pwm is not None:
            self.commands.append((pwm,self.source.bus.lease_ticks))
            if pwm!=self.duty:self.duty=pwm;self.edge=self.tick+10
        return row
    def observe(self,duration,record=None):
        rows=[self.cycle() for _ in range(math.ceil(duration/self.period)+1)]
        if record is not None:record.extend(rows)
        return rows
    def released(self):self.duty=0;self.source=None;self.releases+=1
    def _cleanup(self,stage,failure,*artifacts):
        self.released()
        for name,action in artifacts:action()
    def snapshot(self):return b'unchanged-slot',bytes(49)


def run_at(folder,key='fixed_output'):
    args=dict(test_stage=key,fixture='clamped_output' if key=='fixed_output' else 'lever',
        clamped=True,release_supported=True,load_mass_g=200,lever_distance_mm=111,amplitude_deg=3)
    return SimpleNamespace(runtime=Runtime(),args=args,config=dict(acquisition_period_s=.02,
        drive_acquisition_period_s=.01,settle_time_s=.05,cadence_tolerance=.1),metrics={},
        directory=Path(folder),view={},progress=Mock(),first=key,expected_slot=None,chain_id='11'*16,
        checkpoint=Mock(),stop=threading.Event(),uid='22'*12)


class ManualTests(unittest.TestCase):
    def test_fixture_metadata_and_acknowledgements(self):
        args=dict(test_stage='lever_load',fixture='lever',release_supported=True,load_mass_g=200,lever_distance_mm=111)
        f=manual.fixture(args);self.assertAlmostEqual(f['maximum_gravity_torque_nm'],.21770763)
        for update in (dict(release_supported=False),dict(load_mass_g=math.nan),dict(amplitude_deg=11),dict(lever_distance_mm=0)):
            with self.assertRaises(ValueError):manual.fixture(dict(args,**update))
        with self.assertRaises(ValueError):manual.fixture(dict(test_stage='fixed_output',fixture='clamped_output',release_supported=True))

    def test_fixed_pulses_bounded_low_start_signed_pairs_and_no_profile_write(self):
        with tempfile.TemporaryDirectory() as d,patch.object(manual,'ready') as ready:
            run=run_at(d);before=run.runtime.current['body'];manual.perform(run,'fixed_output')
            report=run.metrics['manual_measurement']
            self.assertEqual(len(report['trials']),18);self.assertEqual(len(report['pairs']),9)
            self.assertEqual([p['level'] for p in report['pairs']],[10]*3+[20]*3+[30]*3)
            self.assertTrue(all(t['complete'] and t['release_verified'] for t in report['trials']))
            self.assertTrue(all(lease==360000 for pwm,lease in run.runtime.commands))
            self.assertTrue(all(abs(pwm)<=30 for pwm,lease in run.runtime.commands))
            self.assertEqual(run.runtime.current['body'],before);run.runtime.save.assert_not_called()
            self.assertIsNone(run.runtime.source);self.assertEqual(run.runtime.duty,0)
            self.assertEqual([c.args[1] for c in ready.call_args_list],['prepare','review'])
            self.assertEqual(run.view['manual_result']['state'],'recorded')
            self.assertEqual(run.view['manual_result']['uid'],run.uid)
            self.assertEqual(run.view['manual_result']['profile_body_crc32'],123)
            self.assertEqual(run.view['manual_result']['fixture'],report['fixture'])
            self.assertTrue((Path(d)/'manual-measurement.json').exists())

    def test_clamp_motion_and_cancel_release_and_do_not_retry(self):
        for change,error in (('move_clamp',ValueError),('cancel_at',Stopped)):
            with self.subTest(change=change),tempfile.TemporaryDirectory() as d,patch.object(manual,'ready'):
                run=run_at(d);setattr(run.runtime,change,True if change=='move_clamp' else 24)
                with self.assertRaises(error):manual.perform(run,'fixed_output')
                self.assertEqual(len(run.metrics['manual_measurement']['trials']),1)
                self.assertFalse(run.metrics['manual_measurement']['complete'])
                self.assertEqual(run.runtime.duty,0);self.assertIsNone(run.runtime.source)
                run.runtime.save.assert_not_called()

    def test_lever_uses_output_feedback_actual_targets_and_keeps_motor_offset_diagnostic(self):
        with tempfile.TemporaryDirectory() as d,patch.object(manual,'ready'):
            run=run_at(d,'lever_load');manual.perform(run,'lever_load');r=run.metrics['manual_measurement']
            self.assertEqual(len(r['holds']),12)
            self.assertEqual(r['hold_seconds'],6.)
            for hold in r['holds']:
                self.assertTrue(hold['settling_rows'])
                self.assertLess(hold['settling_rows'][-1]['receipt']['cycle_tick'],hold['rows'][0]['receipt']['cycle_tick'])
                self.assertGreaterEqual(manual.delta(hold['rows'][-1]['receipt']['cycle_tick'],hold['rows'][0]['receipt']['cycle_tick']),36_000_000)
                self.assertEqual(hold['raw_output_span_counts'],0)
            self.assertTrue(all(h['output_error_rad']['maximum']==0 for h in r['holds']))
            self.assertTrue(all(abs(row['motor_position_rad']-row['output_position_rad']-.04)<1e-12 for row in r['receipts']))
            self.assertTrue(all(h['motor_control_error_rad']['median']==.001 for h in r['holds']))
            self.assertEqual(run.runtime.duty,0);run.runtime.save.assert_not_called()
            self.assertTrue(all(len(row)==5 for row in run.view['manual_result']['trial_report']['rows']))

    def test_worker_preserves_profile_and_stage_metadata_without_persist_passes(self):
        with tempfile.TemporaryDirectory() as d,patch.object(manual,'perform'):
            run=run_at(Path(d)/'run');before=run.runtime.current['body']
            manual.worker(run)
            self.assertEqual(run.view['state'],'recorded');self.assertTrue(run.view['release_verified'])
            self.assertEqual(run.runtime.current['body'],before);run.runtime.save.assert_not_called()
            run.checkpoint.assert_called_once_with(b'unchanged-slot')

    def test_wrapped_motor_play_and_output_guard_math(self):
        self.assertEqual(manual.signed_delta(-2147483640,2147483640,2**32),16)
        self.assertEqual(manual.signed_delta(0,4095,4096),1)


if __name__=='__main__':unittest.main()
