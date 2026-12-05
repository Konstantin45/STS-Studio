"""Physical units, independent motor replay and profile qualification."""
import unittest
import json
import math
from pathlib import Path
import numpy as np

from calibration._servoproject import calcParamsAndPwmLists
from calibration.controller import controller_gains
from calibration.drive import _held_out_velocity, pulse_evidence


def measured_motor():
    return dict(continuous_a=30.,continuous_b=40.,emf=0.,stable_on_levels=True,
                qualified_pwm=[20,60],curve=[[0,1023],[0,1023]],validation_method="free_running_pwm",
                validation=[dict(level=p,samples=128,model_rmse=1.,sign_mean_rmse=2.,
                                 max_abs_speed_counts_s=85.) for p in range(20,61,4)])


def gains(model, *, payload=bytes([2,1,6,24,5,12,100,1]), periods=(.0005,.001), **kwargs):
    return controller_gains(model,payload,motor_period_s=periods[0],output_period_s=periods[1],**kwargs)


class ControllerTests(unittest.TestCase):
    def test_fast_natural_decay_can_nominate_a_bounded_positive_projection(self):
        # With the velocity-filter bandwidth cap, two equal desired poles may
        # require negative P even though the existing positive PI is stable.
        # This is the rotor-preparation failure in the 2026-11-30 bench run.
        model=dict(measured_motor(),continuous_a=133.8661398056836,continuous_b=242.0785405155)
        result=gains(model,payload=bytes([4,1,9,1,7,12,100,129]))
        self.assertEqual(result["state"],"proposed")
        self.assertEqual(result["candidate_gains"],dict(position_gain=11,velocity_kp=1,velocity_ki=10))
        self.assertIn("requires matched physical returns",result["reason"])
        self.assertLess(result["baseline_worst_discrete_pole"],1)
        self.assertGreater(result["baseline_worst_discrete_pole"],0)
        self.assertLess(result["worst_discrete_pole"],1)
        self.assertFalse(result["gain_design"]["positive_repeated_poles_feasible"])
        self.assertNotIn("selected_gains",result)
        # A valid projected controller does not qualify unstable installed gains.
        unstable=gains(dict(model,continuous_b=10000.),payload=bytes([4,1,64,64,120,12,100,129]))
        self.assertGreater(unstable["baseline_worst_discrete_pole"],1)
        self.assertNotIn("selected_gains",unstable)
        self.assertEqual(unstable["state"],"proposed")
        self.assertLess(unstable["worst_discrete_pole"],1)
        # An invalid independent model still cannot qualify any fallback.
        model["validation"][0]["model_rmse"]=100.
        rejected=gains(model)
        self.assertNotIn("baseline_worst_discrete_pole",rejected)

    def test_recorded_be404_boundary_preserves_model_and_only_nominates_a_trial(self):
        data=json.loads((Path(__file__).parent/'data/controller_be404_pole_boundary.json').read_text())
        model=data['model']
        before=json.dumps(model,sort_keys=True)
        payload=bytes.fromhex(data['payload_header_hex'])
        periods=(data['motor_period_s'],data['output_period_s'])
        result=gains(model,payload=payload,periods=periods)
        self.assertEqual(result['state'],'proposed')
        self.assertEqual(result['candidate_gains'],dict(position_gain=9,velocity_kp=1,velocity_ki=7))
        design=result['gain_design']
        # The fitted PWM curve varies slightly with the platform's LAPACK.
        # Diagnostic floats are approximate; the actual register proposal above
        # and the infeasible sign remain exact behavioral requirements.
        self.assertAlmostEqual(design['unconstrained_gains']['velocity_kp'],-.021399068064727744,delta=1e-6)
        self.assertFalse(design['positive_repeated_poles_feasible'])
        self.assertAlmostEqual(design['median_decay_per_s'],134.70979973062862,delta=1e-5)
        self.assertAlmostEqual(result['baseline_worst_discrete_pole'],.9982919306480318,delta=1e-8)
        self.assertAlmostEqual(result['worst_discrete_pole'],.9968460884169097,delta=1e-8)
        self.assertEqual(design['register_bounds'],dict(position_gain=[1,9],velocity_kp=[1,18],velocity_ki=[1,7]))
        self.assertIn('matched physical returns',result['reason'])
        self.assertEqual(json.dumps(model,sort_keys=True),before)
        # Moving through raw P=0 must not suppress the same positive integer
        # controller on one side of a small model-coefficient variation.
        other=gains(dict(model,continuous_a=model['continuous_a']-1.18),payload=payload,periods=periods)
        self.assertTrue(other['gain_design']['positive_repeated_poles_feasible'])
        self.assertEqual(other['candidate_gains'],result['candidate_gains'])

    def test_projection_must_pass_all_correction_corners_before_a_trial(self):
        model=dict(measured_motor(),continuous_a=134.7,continuous_b=422.4)
        result=gains(model,payload=bytes([4,1,6,12,5,12,100,129]),velocity_slope_bound=.5)
        # One velocity-feedback slope destabilizes the projected low P while
        # the installed controller remains stable over that same full envelope.
        self.assertGreater(result['gain_design']['projected_worst_discrete_pole'],1)
        self.assertEqual(result['state'],'retained')
        self.assertIsNone(result['candidate_gains'])
        self.assertEqual(result['selected_gains'],'installed')
        self.assertLess(result['worst_discrete_pole'],1)
        self.assertIn('projection is unstable',result['reason'])
        # The same infeasible integer proposal must retain the stable incumbent
        # on either side of raw P=0; its sign cannot decide whether ABBA proceeds.
        for decay in (133.52,133.54):
            with self.subTest(decay=decay):
                boundary=gains(dict(model,continuous_a=decay),
                    payload=bytes([4,1,6,12,5,12,100,129]),velocity_slope_bound=.5)
                self.assertEqual(boundary['state'],'retained')
                self.assertEqual(boundary['selected_gains'],'installed')
                self.assertLess(boundary['worst_discrete_pole'],1)
                self.assertGreater(boundary['gain_design']['projected_worst_discrete_pole'],1)

    def test_zero_velocity_p_boundary_and_unrepresentable_target(self):
        dt=.0005
        omega=-math.log(7/8)/(4*dt)
        model=dict(measured_motor(),continuous_a=2*omega,continuous_b=422.4)
        result=gains(model,payload=bytes([4,1,6,12,5,12,100,129]))
        self.assertLess(abs(result['gain_design']['unconstrained_gains']['velocity_kp']),1e-10)
        self.assertEqual(result['state'],'proposed')
        self.assertEqual(result['candidate_gains']['velocity_kp'],1)
        # A positive float can still underflow the discrete input coefficient.
        # That cannot nominate a representable PI or produce non-finite JSON.
        result=gains(dict(model,continuous_b=5e-324))
        self.assertEqual(result['state'],'retained')
        self.assertIsNone(result['candidate_gains'])
        self.assertIsNone(result['gain_design']['unconstrained_gains']['velocity_kp'])
        json.dumps(result,allow_nan=False)

    def test_invalid_plant_domain_and_cadence_cannot_use_the_projection(self):
        model=dict(measured_motor(),continuous_a=134.7,continuous_b=422.4)
        for changes,periods in ((dict(continuous_b=-1),(.0005,.001)),
                                (dict(continuous_a=float('nan')),(.0005,.001)),
                                (dict(operating_pwm=[10,60]),(.0005,.001)),
                                (dict(validation_method='legacy_reset'),(.0005,.001)),
                                ({},(.005,.001))):
            with self.subTest(changes=changes,periods=periods):
                result=gains(dict(model,**changes),periods=periods)
                self.assertEqual(result['state'],'retained')
                self.assertIsNone(result['candidate_gains'])
                self.assertNotIn('gain_design',result)

    def test_raw_sensor_cadence_quantization_and_emf_bound(self):
        m=measured_motor()
        result=gains(m)
        self.assertEqual(result["state"],"proposed",result)
        self.assertEqual(result["controller_period_s"],.0005)
        self.assertEqual(result["baseline_gains"],dict(position_gain=6,velocity_kp=24,velocity_ki=5))
        self.assertLess(result["worst_discrete_pole"],1)
        self.assertLessEqual(result["candidate_gains"]["velocity_ki"],7)
        self.assertEqual(gains(m,payload=bytes([1,1,6,24,5,12,100,0]))["controller_period_s"],.001)
        self.assertEqual(gains(m,periods=(.005,.001))["state"],"retained")
        self.assertEqual(gains(m,velocity_slope_bound=500.)["state"],"retained")
        self.assertEqual(gains(dict(m,emf=20.))["state"],"retained")

    def test_wrong_polarity_no_excitation_or_weak_independent_band(self):
        for changes in (dict(continuous_b=-1.),dict(stable_on_levels=False),
                        dict(validation_method="legacy_reset"),dict(qualified_pwm=[20,90])):
            with self.subTest(changes=changes):
                self.assertEqual(gains(dict(measured_motor(),**changes))["state"],"retained")
        m=measured_motor()
        for row in m["validation"][:4]: row["model_rmse"]=4.
        result=gains(m)
        self.assertEqual(result["state"],"retained")
        self.assertGreater(result["validation_bands"][0]["relative_rmse"],1.)
        self.assertIsNone(result["candidate_gains"])

    def test_heldout_trajectory_depends_only_on_pwm_and_time_through_reversals(self):
        t=np.arange(200)*.004
        pwm=np.where(np.arange(200)//15%2,35.,-35.)
        series=np.column_stack((t,np.zeros_like(t),pwm,t))
        linear=type("Linear",(),{"getY":lambda self,x:x})()
        pred,obs=_held_out_velocity(series,[40,35,2,0],linear)
        self.assertTrue(np.min(pred)<0<np.max(pred))
        series[:,1]=np.sin(38*t)*20
        pred2,obs2=_held_out_velocity(series,[40,35,2,0],linear)
        np.testing.assert_array_equal(pred2,pred)
        self.assertGreater(np.max(np.abs(obs2-obs)),1.)
        series[:,2]=1.
        pred,_=_held_out_velocity(series,[40,35,2,0],linear)
        np.testing.assert_array_equal(pred,np.zeros_like(pred))

    def test_no_regression_target_crosses_an_independently_recentered_block(self):
        p=np.tile(np.repeat([41.,-41.],20),8)
        v=np.zeros(len(p))
        for n in range(1,len(p)):
            v[n]=.8*v[n-1]+.45*p[n-1]
        def regression(pwm,vel):
            return calcParamsAndPwmLists(pwm,vel,2,lambda d:(np.array([[d[1]],[d[2]]]),d[0]))
        levels,expected=regression(p,v)
        self.assertEqual(levels,[41])
        gap=np.full(7,np.nan)
        levels,result=regression(np.r_[p,gap,p],np.r_[v,gap,v])
        self.assertEqual(levels,[41])
        self.assertTrue(np.all(np.isfinite(result)))
        np.testing.assert_allclose(result,expected)

    def test_pulse_timing_uses_only_bracketed_transitions_inside_each_block(self):
        def samples(seq):
            return [dict(pwm_seq=(i+5)%(2**32),pwm_tick=(2**32-20+t)%(2**32),applied_pwm=p)
                    for i,t,p in seq]
        two=samples([(0,0,40),(1,10,-40),(2,20,40),(3,32,-40)])
        gap=samples([(10,50,40),(11,60,-40),(13,75,40),(14,120,-40),(15,131,40)])
        stats=pulse_evidence([{40:[two,gap]}],clock_hz=1000)
        self.assertEqual([x["ms"] for x in stats[0]["plateaus"]],[10.,12.])
        self.assertEqual(stats[1]["plateaus"],[dict(pwm=-40,ms=11.)])
