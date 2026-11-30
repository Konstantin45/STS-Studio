"""Physical units, independent motor replay and profile qualification."""
import unittest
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
    def test_fast_natural_decay_can_retain_proven_stable_installed_gains(self):
        # With the velocity-filter bandwidth cap, two equal desired poles may
        # require negative P even though the existing positive PI is stable.
        # This is the rotor-preparation failure in the 2026-11-30 bench run.
        model=dict(measured_motor(),continuous_a=133.8661398056836,continuous_b=242.0785405155)
        result=gains(model,payload=bytes([4,1,9,1,7,12,100,129]))
        self.assertEqual(result["state"],"retained")
        self.assertIsNone(result["candidate_gains"])
        self.assertIn("Installed gains remain stable",result["reason"])
        self.assertLess(result["baseline_worst_discrete_pole"],1)
        self.assertGreater(result["baseline_worst_discrete_pole"],0)
        self.assertEqual(result["worst_discrete_pole"],result["baseline_worst_discrete_pole"])
        self.assertEqual(result["selected_gains"],"installed")
        # Retention must never imply that every original controller is safe.
        unstable=gains(dict(model,continuous_b=10000.),payload=bytes([4,1,64,64,120,12,100,129]))
        self.assertGreater(unstable["baseline_worst_discrete_pole"],1)
        self.assertIn("do not qualify",unstable["reason"])
        self.assertNotIn("worst_discrete_pole",unstable)
        # An invalid independent model still cannot qualify any fallback.
        model["validation"][0]["model_rmse"]=100.
        rejected=gains(model)
        self.assertNotIn("baseline_worst_discrete_pole",rejected)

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
