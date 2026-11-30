"""A newly accepted PWM interval constrains use, not the original model evidence."""
import copy
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import calibration_models
import profile_transactions as profiles
import rotor_acquisition
from calibration.controller import controller_gains, model_operating_pwm
from calibration.tests.test_controller import measured_motor
from test_calibration_models import legacy


class ModelOperatingPwmTests(unittest.TestCase):
    def test_controller_uses_latest_subset_without_relabeling_or_refitting_evidence(self):
        model=dict(measured_motor(),operating_pwm=[55,60])
        original=copy.deepcopy(model)
        sampled=[]
        linear=SimpleNamespace(getY=lambda duty:sampled.append(duty) or duty)
        with patch('calibration.controller.SystemIdentificationObject.getPwmLinearizer',return_value=linear):
            result=controller_gains(model,bytes((2,1,6,24,5,12,100,1)),
                                    motor_period_s=.0005,output_period_s=.001)
        self.assertEqual(result['state'],'proposed')
        self.assertEqual(result['qualified_pwm'],[20,60])
        self.assertEqual(result['operating_pwm'],[55,60])
        self.assertEqual(sampled,list(range(55,61)))
        self.assertEqual(model,original)
        # The historical independent fit still must qualify; narrowing use
        # cannot hide corrupt or bad validation from that same model.
        model['validation'][0]['model_rmse']=1000
        rejected=controller_gains(model,bytes((2,1,6,24,5,12,100,1)),
                                  motor_period_s=.0005,output_period_s=.001)
        self.assertIsNone(rejected['candidate_gains'])
        self.assertNotIn('baseline_worst_discrete_pole',rejected)

    def test_unresolved_or_extrapolated_interval_never_reaches_gain_calculation(self):
        for interval in ([10,60],[20,61],[60,60],[61,55],[55],[55,float('nan')],None):
            with self.subTest(interval=interval),self.assertRaises(ValueError):
                model_operating_pwm(dict(measured_motor(),operating_pwm=interval))
        self.assertEqual(model_operating_pwm(measured_motor()),[20,60])
        self.assertEqual(model_operating_pwm(dict(measured_motor(),operating_pwm=[59,60])),[59,60])

    def test_drive_transform_respects_subset_and_current_ceiling_with_original_validation(self):
        active=bytearray(profiles.convert(legacy(),2))
        active[5]=5  # Current profile allows 50, although the model measured 60.
        levels=list(range(20,61,4))
        fit=dict(continuous_a=12.,continuous_b=6.,emf=.0025,stable_on_levels=True,improves_every_level=True,
            curve=[levels,levels],qualified_pwm=[20,60],operating_pwm=[40,50],
            validation=[dict(level=l,samples=80,model_rmse=.1,sign_mean_rmse=2) for l in levels],
            examples=[dict(observed=[-50,50]*50,applied_pwm=[-50,50]*50)])
        before=copy.deepcopy(fit)
        linear=SimpleNamespace(getY=lambda duty:duty)
        with patch.object(calibration_models.SystemIdentificationObject,'getPwmLinearizer',return_value=linear):
            candidate=calibration_models._drive_profile(fit,active)
            self.assertEqual([candidate[422],candidate[417]],[40,50])
            self.assertEqual(fit,before)
            with self.assertRaisesRegex(ValueError,'PWM limit'):
                calibration_models._drive_profile(dict(fit,operating_pwm=[40,55]),active)
            # High-speed examples outside the current interval cannot extend
            # the transform's validated speed ceiling.
            excluded=dict(fit,examples=[dict(observed=[-500,500]*50,applied_pwm=[-60,60]*50)])
            with self.assertRaisesRegex(ValueError,'independent speed coverage'):
                calibration_models._drive_profile(excluded,active)

    def test_rotor_evidence_distinguishes_measured_and_current_intervals(self):
        model=dict(status='fitted',qualified_for_control=True,qualified_pwm=[45,60],operating_pwm=[55,60])
        run=SimpleNamespace(drive_model=model,id='current',metrics={},
            sample_periods=lambda:(.0005,.001),
            tune_candidate=lambda *a,**kw:dict(state='retained',baseline_worst_discrete_pole=.99,reason='stable'))
        capture=bytearray((4,1,9,1,7,12,0,129))
        record={}
        rotor_acquisition.measurement_gains(run,capture,record)
        self.assertEqual(record['model_pwm'],[45,60])
        self.assertEqual(record['model_operating_pwm'],[55,60])
        self.assertEqual(record['acquisition_gains'],[9,1,7])


if __name__=='__main__':
    unittest.main()
