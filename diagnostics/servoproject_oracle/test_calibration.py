"""Run: python -m unittest diagnostics.servoproject_oracle.test_calibration -v."""
import math
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace

import numpy as np

from calibration import _servoproject as studio
from diagnostics.servoproject_oracle import calibration as oracle


class UpstreamCalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.source=oracle.load()

    def test_actual_source_regression_primitive_matches_port_on_identical_record(self):
        index=np.arange(480);time=index*.004
        pwm=np.where(index<240,31.,57.)*np.where((index//24)%2,1.,-1.)
        position=[0.];velocity=0.
        for duty in pwm[:-1]:
            next_velocity=.88*velocity+.23*duty
            position.append(position[-1]+.002*(velocity+next_velocity));velocity=next_velocity
        position=np.asarray(position)+.0002*(index%7-3)
        def solve(source):
            speed=source.calcVelFromPos(position,time,2)[2:]
            return source.calcParamsAndPwmLists(pwm[2:],speed,2,
                lambda d:(np.array([[d[1]],[d[2]]]),d[0]),
                skipSampleIf=lambda d:np.sign(d[2])!=np.sign(d[1]))
        expected=solve(self.source);actual=solve(studio)
        self.assertEqual(expected[0],actual[0])
        np.testing.assert_array_equal(expected[1],actual[1])

    def test_oracle_preserves_known_upstream_median_difference(self):
        self.assertEqual(self.source.median([1,2,99]),1)
        self.assertEqual(studio.median([1,2,99]),2)
        self.assertEqual(self.source.calcMedian([1,2,99]),1)

    def test_original_exact_zoh_matrix_not_our_euler_and_a_zero_is_singular(self):
        system=self.source.SystemIdentificationObject.__new__(self.source.SystemIdentificationObject)
        system.servoModelParameters=(40.,80.,3.,.1,[[0.,1023.],[0.,1023.]])
        dt=.0005;A,B=system.getServoSystemMatrices(dt)
        ad=math.exp(-40*dt);ap=(1-ad)/40
        np.testing.assert_array_equal(A,[[1.,ap],[0.,ad]])
        np.testing.assert_array_equal(B,[[80*(dt-ap)/40],[80*(1-ad)/40]])
        self.assertNotEqual(A[0,1],dt)
        system.servoModelParameters=(0.,80.,3.,.1,[[0.,1023.],[0.,1023.]])
        with self.assertRaises(ZeroDivisionError):system.getServoSystemMatrices(dt)

    def test_actual_pole_generator_and_generated_cpp_are_reproducible(self):
        system=self.source.SystemIdentificationObject.__new__(self.source.SystemIdentificationObject)
        system.servoModelParameters=(40.,80.,3.,.1,[[0.,1023.],[0.,1023.]])
        artifact=oracle.generate(system,.0006,upstream=self.source)
        A=np.array(artifact['A']);B=np.array(artifact['B']);poly=np.array(artifact['observer_gain_polynomial'])
        np.testing.assert_allclose(A@np.array(artifact['A_inverse']),np.eye(3),atol=1e-13)
        np.testing.assert_array_equal(A[:2,2],B[:2,0])
        self.assertAlmostEqual(artifact['reduced_friction'],2.4)
        self.assertEqual(poly.shape,(3,7))
        self.assertIn('internalFeedForwardEnabled()',artifact['cpp'])
        self.assertIn('pwmHighFrqCompFun',artifact['cpp'])
        # The oracle calls the actual upstream placement implementation, not
        # Studio's steady_gain/Riccati path. Re-evaluate the same source class.
        expected=self.source.KalmanFilter(.0006,A[:2,:2],B[:2],np.array([[1.,0.]]))
        np.testing.assert_array_equal(poly,expected.polyK)

    def test_modified_sources_cannot_be_labeled_pinned(self):
        folder=Path(oracle.__file__).with_name('upstream')
        with tempfile.TemporaryDirectory() as temp:
            for name in oracle.SOURCES:
                Path(temp,name).write_text((folder/name).read_text(encoding='utf-8'),encoding='utf-8')
            with Path(temp,'Helper.py').open('a',encoding='utf-8') as f:f.write('\n# changed\n')
            with self.assertRaisesRegex(ValueError,'Unrecognized upstream source'):oracle.load(temp)

    def test_adapter_keeps_primary_additional_epochs_and_timing_outlier(self):
        primary=np.column_stack([np.arange(12)*.004,np.arange(12),np.full(12,50.),np.arange(12)*.004])
        primary[6,3]=primary[5,3]-.01
        additional=primary.copy();additional[:,1]+=20;additional[:,2]=-50
        captured={}
        def constructor(data,additionalData):
            captured.update(primary=data,additional=additionalData);return captured
        result=oracle.identify(primary,[additional],upstream=SimpleNamespace(SystemIdentificationObject=constructor))
        self.assertIs(result,captured)
        np.testing.assert_array_equal(result['primary'],primary)
        self.assertEqual(len(result['additional']),1)
        np.testing.assert_array_equal(result['additional'][0],additional)
        self.assertFalse(np.shares_memory(primary,result['primary']))


if __name__=='__main__':unittest.main()
