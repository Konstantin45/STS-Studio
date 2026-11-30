"""Inverse dynamics uses one time kernel, including on the frozen 30101 holdout."""
from collections import defaultdict
import json
from pathlib import Path
import unittest

import numpy as np

from calibration.precision import _bands, _dynamics, _fit_plant


def exponential(dt, sign=1, *, irregular=False, offset=0.):
    t = np.arange(0, .12+dt/2, dt)
    if irregular:
        t = t[np.arange(len(t)) % 7 != 3]
    a, b, u, initial_velocity = 100., 160., sign*55., sign*-40.
    steady = b*u/a
    position = steady*t + (initial_velocity-steady)*(-np.expm1(-a*t))/a + offset
    return {55: [(t, position, np.array([0.]), np.array([u]))]}


def fixture(name):
    data = json.loads((Path(__file__).with_name('data') / name).read_text())
    parts = {int(level): [(np.array(r['motor_ticks'])/6e6, np.array(r['rotor_relative'])/1380,
                          np.array(r['pwm_ticks'])/6e6, np.array(r['pwm'])) for r in rows]
             for level, rows in data['segments'].items()}
    return data, parts


class DynamicsOperatorTests(unittest.TestCase):
    def test_exponential_inverse_converges_for_both_drive_signs(self):
        for sign in (-1, 1):
            errors = []
            for dt in (.004, .0005, .00025):
                rows = _dynamics(exponential(dt, sign))
                error = (rows[:, 2]+100*rows[:, 3])/160-sign*55
                errors.append(float(max(abs(error))))
            self.assertLess(errors[0], .37)
            self.assertLess(errors[1], .006)
            self.assertLess(errors[2], errors[1]/3.9)
            # The former box velocity has >3 PWM bias at the first window,
            # regardless of recording density: it is an operator error.
            t, x, *_ = exponential(.00025, sign)[55][0]
            mid, right = 48, 96
            d1, d2 = t[mid]-t[0], t[right]-t[mid]
            left_v, right_v = (x[mid]-x[0])/d1, (x[right]-x[mid])/d2
            old_acc = 2*(right_v-left_v)/(d1+d2)
            old_v = (d2*left_v+d1*right_v)/(d1+d2)
            self.assertGreater(abs((old_acc+100*old_v)/160-sign*55), 3.)

    def test_actual_irregular_times_and_position_origin_are_respected(self):
        first = _dynamics(exponential(.0005, irregular=True), timed=True)
        shifted = _dynamics(exponential(.0005, irregular=True, offset=10000), timed=True)
        np.testing.assert_allclose(first, shifted, atol=1e-5)
        self.assertLess(max(abs((first[:, 2]+100*first[:, 3])/160-55)), .015)

    def test_pwm_switch_is_not_averaged_into_a_claimed_same_input_window(self):
        parts = exponential(.0005)
        t, x, _, _ = parts[55][0]
        parts[55][0] = (t, x, np.array([0., .04]), np.array([55., -55.]))
        rows = _dynamics(parts, timed=True)
        self.assertFalse(any(.028 < row[5] < .052 for row in rows))

    def test_frozen_30101_keeps_training_parameters_and_independent_failure(self):
        source, train = fixture('precision_30101_training.json')
        heldout, test = fixture('precision_30101_validation.json')
        self.assertEqual(source['partition'], 'training_only')
        self.assertEqual(heldout['partition'], 'independent_validation_only')
        self.assertEqual(len(source['source_fingerprints']), 22)
        self.assertEqual(len(heldout['source_fingerprints']), 22)
        self.assertFalse(set(source['source_fingerprints']) & set(heldout['source_fingerprints']))
        aq, bq = _fit_plant(train)
        self.assertEqual((aq, bq), (1603, 2583))
        training, validation = _dynamics(train), _dynamics(test)
        training = training[abs(training[:, 3]) <= 93]
        validation = validation[abs(validation[:, 3]) <= 93]
        static = float(training[:, 3]@training[:, 1] / (training[:, 3]@training[:, 3]))
        self.assertAlmostEqual(static, .7630662048866697, places=10)
        scores = defaultdict(list)
        for level, duty, acceleration, speed in validation:
            candidate = np.clip(np.trunc((acceleration+aq/16*speed)/(bq/16)), -60, 60)
            baseline = np.clip(np.rint(static*speed), -60, 60)
            scores[int(level), int(np.sign(duty))].append((duty-candidate, duty-baseline))
        checks = _bands(scores, sorted(train))
        expected = [(558, 24.12003190797884, 22.294218021510318),
                    (149, 10.375580669064883, 11.035273499491392),
                    (505, 23.456766446319264, 22.5468687553182),
                    (124, 9.074632033849843, 13.687836392279458),
                    (295, 25.008536549015805, 24.531415893421475),
                    (76, 5.990249726634075, 14.706451310391897)]
        for check, (count, candidate, baseline) in zip(checks, expected):
            self.assertEqual(check['windows'], count)
            self.assertAlmostEqual(check['candidate_rmse'], candidate, places=9)
            self.assertAlmostEqual(check['baseline_rmse'], baseline, places=9)
            self.assertEqual(check['candidate_rmse'] < check['baseline_rmse'], check['direction'] > 0)


if __name__ == '__main__':
    unittest.main()
