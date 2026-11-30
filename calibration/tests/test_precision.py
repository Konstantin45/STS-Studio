import math
import unittest

from calibration.precision import _bands, _observer, _segments, _skipped_motor_updates, identify_backlash, identify_drive_features
from calibration.kalman import device_step


def motors(repeat, dt=0.004):
    result = {}
    for level in (24, 28, 32, 36):
        rows = []
        x = 17.0
        v = 0.0
        u = 0
        seq = 10
        edge = 0
        origin = (4_290_000_000 + repeat * 20_000_000 + level * 11_000_000) & 0xFFFFFFFF
        a = 24.0
        b = 60.0
        gain = -math.expm1(-a * dt) / a
        for i in range(round(1.2 / dt)):
            tick = (origin + round(i * dt * 6e6)) & 0xFFFFFFFF
            if i:
                x += gain * v + (dt - gain) / a * b * u
                v += (b * u - a * v) * gain
            command = level * (1 if (i // round((0.08 - 0.004 * repeat) / dt)) % 2 else -1)
            if u != command:
                u = command
                edge = tick
                seq += 1
            rotor = round(x * 1380)
            rows.append(
                dict(
                    tick=tick,
                    motor_tick=tick,
                    rotor=rotor,
                    motor_raw=rotor % 16384,
                    pwm_seq=seq,
                    pwm_tick=edge,
                    applied_pwm=u,
                )
            )
        result[level] = rows
    return result


def loaded(repeat, *, diagnostics=True):
    rows = []
    for load_id, torque in enumerate((0.1, 0.3)):
        for sign in (1, -1):
            for side, leg in enumerate(("ascending", "descending")):
                codes = list(range(0, 4096, 8))
                if side:
                    codes.reverse()
                for k, code in enumerate(codes):
                    tick = (
                        1000 + 6000 * k + repeat * 100_000_000 + side * 10_000_000 + (sign + 1) * 20_000_000
                    )
                    # The output shifts one half of a two-count gap plus elastic load deflection.
                    rotor = round((4000 * load_id + code - sign * (1 + 2 * torque)) * 1380)
                    row = dict(
                        source_run=str(load_id),
                        nominal_torque_nm=sign * torque,
                        repeat=repeat,
                        load_sign=sign,
                        leg=leg,
                        segment=0,
                        output_tick=tick,
                        motor_tick=tick,
                        tick=tick,
                        output_raw=code,
                        rotor=rotor,
                        applied_pwm=-sign * 35,
                    )
                    if diagnostics:
                        row.update(
                            observer_tick=tick,
                            disturbance_pwm=sign * 25,
                            observer_applied_pwm=-sign * 35,
                            observer_in_domain=1,
                            observer_saturated=0,
                        )
                    rows.append(row)
    return rows


class PrecisionTests(unittest.TestCase):
    model = dict(qualified_for_control=True, validation_method="free_running_pwm", qualified_pwm=[24, 36])

    def test_linear_plant_and_directional_holdout_are_independent(self):
        fit = identify_drive_features(self.model, motors(0, 0.0005), motors(1, 0.0005))
        obs = fit["observer"]
        prm = obs["validation"]["fit_parameters"]
        self.assertEqual(obs["validation"]["capture"]["sparse_intervals"], 0)
        self.assertAlmostEqual(prm["decay_q4"] / 16, 24.0, delta=0.1)
        self.assertAlmostEqual(prm["input_gain_q4"] / 16, 60.0, delta=0.2)
        for feature in fit.values():
            self.assertEqual(len(feature["validation"]["bands"]), 6)
            self.assertEqual(feature["state"], "proposed", feature)

    def test_sparse_replay_reports_only_observed_edges(self):
        fit = identify_drive_features(self.model, motors(0), motors(1))
        evidence = fit["observer"]["validation"]
        self.assertEqual(len(evidence["bands"]), 6)
        self.assertLess(sum(b["windows"] for b in evidence["bands"]), 4 * 300)
        self.assertIn("Sparse", evidence["replay"])
        self.assertEqual(evidence["training_choices"][0]["inflation"], 1.0)
        self.assertEqual(evidence["selected_design"]["stability"]["tested_intervals"], 8501)

    def test_native_and_decimated_replay_can_disagree_for_the_same_holdout(self):
        train, full = motors(0, 0.0005), motors(1, 0.0005)
        for group in (train, full):
            for rows in group.values():
                for i, row in enumerate(rows):
                    row["motor_sample_count"] = (0xFFFFFF00 + i) & 0xffffffff
        train = {k: rows[::8] for k, rows in train.items()}
        observed = {k: rows[1::8] for k, rows in full.items()}
        archival = identify_drive_features(self.model, train, observed, carry_velocity_fraction=True)
        self.assertEqual(archival["observer"]["state"], "retained")
        fit = identify_drive_features(self.model, train, observed, carry_velocity_fraction=True,
                                      verified_motor_counters=True)
        predictor = fit["observer"]
        self.assertEqual(predictor["state"], "trial_only")
        measured = predictor["validation"]
        self.assertEqual(measured["capture"]["minimum_motor_counter_advance"], 8)
        self.assertEqual(measured["native_prediction"], "unverified")
        self.assertLess(sum(z["candidate_rmse"] < z["baseline_rmse"] for z in measured["bands"]), 6)
        # Freeze a stable example of the sparse/native disagreement. Training
        # noise estimation may select another gain; this counterexample tests
        # missing observations, independently of that optimization choice.
        p = dict(predictor["parameters"], kx_q15=9118, kv_q8=23553, kd_q1=16140)
        sparse, _ = _segments(observed)
        sparse_checks = _bands(_observer(sparse, p["decay_q4"]/16, p["input_gain_q4"]/16, p,
                                        p["pwm_min"], p["pwm_max"], p["speed_limit_counts_s"], .0005, True), sorted(sparse))
        self.assertFalse(all(z["candidate_rmse"] < z["baseline_rmse"] for z in sparse_checks))
        # This same frozen candidate wins all bands at the actual 2-kHz observations.
        raw, _ = _segments(full)
        native = _bands(_observer(raw, p["decay_q4"]/16, p["input_gain_q4"]/16, p, p["pwm_min"],
                                  p["pwm_max"], p["speed_limit_counts_s"], 0.0005, True), sorted(raw))
        self.assertTrue(all(z["candidate_rmse"] < z["baseline_rmse"] for z in native))
        # One true adjacent acquisition, a missing counter or an invalid PWM
        # edge precludes claiming that every holdout band lacks native data.
        level = next(iter(observed))
        observed[level].insert(1, full[level][2])
        self.assertEqual(_skipped_motor_updates(observed), 1)
        observed[level].pop(1)
        observed[level][2] = dict(observed[level][2], pwm_seq=9999)
        self.assertIsNone(_skipped_motor_updates(observed))
        observed[level][2].pop("motor_sample_count")
        self.assertIsNone(_skipped_motor_updates(observed))

    def test_integer_update_matches_signed_arm_samples_and_reseeds(self):
        # Snapshots from the compiled schema-4 GD32 at successive motor acquisition edges.
        plant = (320, 400, 1, 100, 300)
        gains = (3932, 2458, 512)
        cases = [
            ((369, 303, 598), 10, (10, 10), 46, 949, False, (472, 352, 1140)),
            ((122, 250, -2336), -10, (-10, -10), -50, -1139, False, (-1, 167, -3629)),
            ((-689, -436, -3175), 0, (-10, 0), 71, 854, False, (-553, -377, 0)),
            ((-828, 359, 16492), 10, (10, 10), 4638, 75318, False, (75318, 74208, 0)),
            ((75318, 74208, 0), 10, (10, 10), 4038, 74986, True, (83637, 73840, 0)),
        ]
        for previous, u, bounds, velocity, measured, saturated, expected in cases:
            state, _ = device_step(
                previous,
                3000,
                u,
                velocity,
                measured,
                plant,
                gains,
                saturated=saturated,
                interval_bounds=bounds,
            )
            self.assertEqual(state, expected)

    def test_copy_or_unqualified_model_cannot_qualify(self):
        x = motors(0)
        for model, validation in (
            (self.model, {k: [dict(r) for r in v] for k, v in x.items()}),
            (dict(self.model, qualified_for_control=False), motors(1)),
        ):
            got = identify_drive_features(model, x, validation)
            self.assertTrue(all(f["state"] == "retained" and f["parameters"] is None for f in got.values()))

    def test_bad_edge_and_wrong_drive_sign_are_retained(self):
        for case in ("change", "sign"):
            x = motors(0)
            y = motors(1)
            if case == "change":
                x[24][3]["pwm_tick"] += 3
            else:
                for rows in x.values():
                    for r in rows:
                        r["applied_pwm"] *= -1
            got = identify_drive_features(self.model, x, y)
            self.assertTrue(all(f["parameters"] is None for f in got.values()))

    def test_two_loads_separate_clearance_and_stiffness(self):
        got = identify_backlash(loaded(0), loaded(1))
        self.assertEqual(got["state"], "proposed", got)
        self.assertAlmostEqual(got["parameters"]["slack_q8"] / 256, 2.0, delta=0.01)
        self.assertAlmostEqual(got["validation"]["compliance_counts_per_nm"], 2.0, delta=0.005)
        self.assertEqual(got["validation"]["holdout_force"]["incorrect"], 0)

    def test_old_load_sweeps_resolve_geometry_but_cannot_detect_force(self):
        got = identify_backlash(loaded(0, diagnostics=False), loaded(1, diagnostics=False))
        self.assertEqual(got["state"], "retained")
        self.assertIsNone(got["parameters"])
        self.assertIn("observer load", got["reason"])
        self.assertIn("gap_counts", got["validation"])

    def test_bare_and_single_load_reversed_stale_and_overlapping_samples(self):
        for case in ("bare", "single", "stale", "wrong sign", "copied"):
            left, right = loaded(0), loaded(1)
            if case == "bare":
                left, right = [], []
            if case == "single":
                left = [r for r in left if abs(r["nominal_torque_nm"]) < 0.2]
            if case == "stale":
                for r in right:
                    r["observer_tick"] -= 130000
            if case == "wrong sign":
                for r in right:
                    r["disturbance_pwm"] *= -1
                    r["observer_applied_pwm"] *= -1
            if case == "copied":
                right = [dict(r, repeat=1) for r in left]
            got = identify_backlash(left, right)
            self.assertIsNone(got["parameters"], (case, got))
            self.assertTrue(got["reason"])


if __name__ == "__main__":
    unittest.main()
