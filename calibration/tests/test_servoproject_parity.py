"""Golden values come from ServoProject 7a80c914. See calibration/ATTRIBUTION.md."""
import math
import unittest

import numpy as np

from calibration._servoproject import calcParamsAndPwmLists, calcVelFromPos, discToContA, discToContB, fftFilter
from calibration.tests.test_controller import gains, measured_motor


class ServoProjectParityTests(unittest.TestCase):
    def test_identification_on_one_unbroken_bidirectional_record(self):
        # Feed the same one-file experiment to the upstream and ported numerical routines.
        index = np.arange(480)
        time = index * .004
        pwm = np.where(index < 240, 31., 57.) * np.where((index // 24) % 2, 1., -1.)
        position = [0.]
        velocity = 0.
        for duty in pwm[:-1]:
            next_velocity = .88 * velocity + .23 * duty
            position.append(position[-1] + .002 * (velocity + next_velocity))
            velocity = next_velocity
        position = np.asarray(position) + .0002 * (index % 7 - 3)
        speed = calcVelFromPos(position, time, 2)[2:]
        levels, params = calcParamsAndPwmLists(
            pwm[2:], speed, 2, lambda d: (np.array([[d[1]], [d[2]]]), d[0]),
            skipSampleIf=lambda d: np.sign(d[2]) != np.sign(d[1]),
        )
        self.assertEqual(levels, [31, 57])
        discrete = [pair.flatten() for pair in params]
        np.testing.assert_allclose(discrete, [[.7740366337679855, .4330077768258388],
                                              [.7747729212183154, .43189602201354693]], rtol=1e-11)
        continuous = [(discToContA(a, .008), discToContB(a, b, .008)) for a, b in discrete]
        np.testing.assert_allclose(continuous, [[32.01700950785834, 61.35337041038152],
                                                [31.898162180337454, 61.16799733741001]], rtol=1e-11)

    def test_periodic_reconstruction_between_bins_and_across_wrap(self):
        phase = np.array([0, 1.25, 2.5, 4.25, 7.5, 8])
        values = fftFilter(np.arange(8), [1, 5, -2, 4, 8, 0, 2, -1], .25, upSampleTt=phase)
        np.testing.assert_allclose(values, [2.625, 1.3920290263715405, 1.559476531960085,
                                             5.961661002951043, 1.4518359923640471, 2.625], atol=1e-12, rtol=0)

    def test_unit_inertia_velocity_pi_at_the_same_discrete_pole(self):
        model = dict(measured_motor(), continuous_b=60.)
        report = gains(model, payload=bytes([2, 1, 6, 8, 19, 12, 100, 1]))
        self.assertEqual(report["state"], "proposed", report)
        dt = report["controller_period_s"]
        a = math.exp(-model["continuous_a"] * dt)
        b = model["continuous_b"] * (1 - a) / model["continuous_a"]
        pole = math.exp(-36. * dt)
        # DCServo.cpp calculateVelContolParams, with inertiaMarg=1 and pole < a.
        numerator = a - 2 * pole + 1
        l1 = numerator / b
        l2 = (numerator ** 2 + (a - 1) * (a - 1 - 2 * numerator)) / (4 * b)
        self.assertEqual(report["candidate_gains"]["velocity_kp"], round(8 * (l1 - l2)))
        self.assertEqual(report["candidate_gains"]["velocity_ki"], round(l2 / dt))

        # Before register rounding, the two update orders produce equal commands.
        previous_error = upstream_integral = gd32_integral = 0.
        for error in (0., 1.5, -2., -2., 3., 0.):
            upstream_integral += l2 * previous_error
            gd32_integral += l2 * error
            self.assertAlmostEqual(l1 * error + upstream_integral,
                                   (l1 - l2) * error + gd32_integral, places=12)
            previous_error = error
