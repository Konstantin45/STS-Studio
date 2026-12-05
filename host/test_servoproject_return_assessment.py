import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

from servoproject_rotor import compare_returns
from servoproject_runner import Runtime


class ReturnAssessmentTests(unittest.TestCase):
    def test_two_motor_quanta_are_an_informational_boundary_not_a_gate(self):
        q=2*math.pi/4096/32
        baseline=[dict(motor_rms_rad=.001,output_gap_rad=.01,output_scatter_rad=.002)]*3
        bound=.001+2*q
        for motor,passed in ((bound,True),(math.nextafter(bound,math.inf),False)):
            with self.subTest(motor=motor):
                candidate=[dict(baseline[0],motor_rms_rad=motor)]*3
                report=compare_returns(baseline,candidate)
                self.assertEqual(report['passed'],passed)
                self.assertTrue(report['informational'])
                check=report['checks'][0]
                self.assertEqual(check['allowance_rad'],2*q)
                self.assertEqual(check['observed_median_change_rad'],motor-.001)
                self.assertEqual(check['median_passed'],passed)
                self.assertEqual(report['checks'][1]['allowance_quanta'],1)

    def test_missing_and_nonfinite_measurements_still_fail(self):
        baseline=[dict(motor_rms_rad=.001,output_gap_rad=.01,output_scatter_rad=.002)]*3
        with self.assertRaisesRegex(ValueError,'Three'):compare_returns(baseline[:2],baseline)
        for invalid in (float('nan'),float('inf'),-.001):
            with self.subTest(invalid=invalid),self.assertRaisesRegex(ValueError,'Finite'):
                compare_returns(baseline,[dict(baseline[0],motor_rms_rad=invalid)]*3)
        with self.assertRaises(KeyError):compare_returns(baseline,[{}]*3)

    def test_return_errors_use_transmitted_target_and_preserve_requested_target(self):
        class Servo:
            positionUpscaling=32
            refPos=None
            def getScaling(self):return 2*math.pi/4096
            def getOffset(self):return .13
            def getPosition(self,_):
                return .123456 if self.refPos is None else self.refPos/self.positionUpscaling*self.getScaling()+self.getOffset()
            def setReference(self,pos,vel,ff):
                self.refPos=round((pos-self.getOffset())/self.getScaling()*self.positionUpscaling)

        runtime=Runtime.__new__(Runtime);servo=Servo()
        runtime.source=SimpleNamespace(servo=servo);runtime.current={'body':bytes(4844)}
        runtime.config=dict(return_amplitude_rad=.1,return_error_rad=.02,cadence_tolerance=.1)
        runtime.period=.02;runtime.arm=Mock();runtime._cleanup=Mock()
        runtime.run=SimpleNamespace(directory=Path('unused-return-test'))
        runtime.cycle=Mock(return_value=SimpleNamespace(output_raw=123))
        held=[]
        def settled(command,rows,checks,*,target):
            command(servo);held.append(servo.refPos)
            error=servo.getPosition(False)-target
            checks.append(dict(median_error_rad=error,maximum_error_rad=abs(error)))
            return [SimpleNamespace(output_raw=123)]
        runtime.settled_window=settled
        with patch('servoproject_runner.profile.decode',return_value={'initial_gains':{'outer_speed':0}}),patch('servoproject_runner.cadence'):
            report=runtime.returns()
        self.assertEqual(report['motor_rms_rad'],0)
        self.assertEqual(len(report['settling']),12)
        for step,encoded in zip(report['settling'],held):
            self.assertNotEqual(step['target_rad'],step['commanded_target_rad'])
            self.assertEqual(encoded,round((step['target_rad']-servo.getOffset())/servo.getScaling()*32))
            self.assertEqual(step['commanded_target_rad'],encoded/32*servo.getScaling()+servo.getOffset())


if __name__=='__main__':unittest.main()
