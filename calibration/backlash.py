"""Separate the repeatable clearance from the elastic shift under calibrated loads."""

from collections import defaultdict

import numpy as np

from .analysis import _paired


def _load_contrasts(records, expected_repeat):
    segments = defaultdict(list)
    magnitudes = {}
    sample_keys = set()
    for row in records:
        run = str(row["source_run"])
        load = float(row["nominal_torque_nm"])
        sign = int(row["load_sign"])
        leg = row["leg"]
        if (
            not run
            or not np.isfinite(load)
            or sign not in (-1, 1)
            or load * sign <= 0
            or leg not in ("ascending", "descending")
            or int(row["repeat"]) != expected_repeat
        ):
            raise ValueError(
                "The archive lacks a signed calibrated load or an independent sweep in both directions."
            )
        if magnitudes.setdefault(run, abs(load)) != abs(load):
            raise ValueError("Each source must use one calibrated load magnitude throughout its sweeps.")
        if row.get("motor_raw") not in (None, "") and int(row["rotor"]) % 16384 != int(row["motor_raw"]):
            raise ValueError("A motor position disagrees with its single-turn sample.")
        sample_keys.add((run, int(row["motor_tick"]), int(row["output_tick"]), int(row["rotor"])))
        segments[run, sign, leg, int(row["segment"])].append(row)
    if len(set(magnitudes.values())) < 2:
        raise ValueError(
            "Two calibrated load magnitudes, each applied in both directions, are needed to separate clearance from elastic deflection."
        )

    residuals = defaultdict(lambda: defaultdict(list))
    anchors = {}
    for (run, sign, leg, segment), rows in segments.items():
        _, output_deg, motor_deg, _ = _paired(rows)
        output = np.rint(output_deg * 4096 / 360).astype(int)
        difference = output - motor_deg * 4096 / 360
        # Both sign sweeps within this archive share the same MT position origin.
        # The arbitrary origin may differ across captures or include one raw output wrap.
        anchor = anchors.setdefault(run, difference[0])
        residual = (difference - anchor + 2048) % 4096 - 2048
        if np.ptp(residual) > 128:
            raise ValueError(
                "Motor and output positions lost their common transmission frame during a sweep."
            )
        by_code = residuals[run, sign, leg]
        for code, value in zip(output % 4096, residual):
            by_code[int(code)].append(value)

    contrasts = {}
    for run, load in magnitudes.items():
        for leg in ("ascending", "descending"):
            plus, minus = (residuals[run, s, leg] for s in (1, -1))
            sectors = [[] for _ in range(16)]
            for code in plus.keys() & minus.keys():
                sectors[code // 256].append(float(np.median(plus[code]) - np.median(minus[code])))
            if min(map(len, sectors)) < 32:
                raise ValueError(
                    "The two load signs need at least 32 common output codes in every sector and travel direction."
                )
            contrasts[run, load, leg] = np.array([np.median(values) for values in sectors])
    return contrasts, sample_keys


def _force_evidence(records):
    fields = (
        "observer_tick",
        "disturbance_pwm",
        "observer_applied_pwm",
        "observer_in_domain",
        "observer_saturated",
    )
    groups = defaultdict(lambda: defaultdict(list))
    seen = set()
    for row in records:
        if any(row.get(k) in (None, "") for k in fields):
            continue
        when = int(row["observer_tick"])
        key = (str(row["source_run"]), int(row["repeat"]), when)
        age = (int(row["output_tick"]) - when) & 0xFFFFFFFF
        if (
            key in seen
            or age > 120_000
            or int(row["observer_in_domain"]) != 1
            or int(row["observer_saturated"]) != 0
        ):
            continue
        d = float(row["disturbance_pwm"])
        u = int(row["observer_applied_pwm"])
        if not np.isfinite(d) or abs(u) > 1000:
            raise ValueError("Invalid synchronized disturbance or applied effort.")
        seen.add(key)
        sign = int(row["load_sign"])
        slot = (str(row["source_run"]), str(row["leg"]), sign)
        groups[slot][int(row["output_raw"]) // 256].append((d * sign, u * sign))
    return groups


def _sign_check(groups, threshold, expected):
    if set(groups) != expected:
        return None
    sectors = 0
    decided = 0
    incorrect = 0
    for slots in groups.values():
        supported = 0
        for values in slots.values():
            if len(values) < 3:
                continue
            d, u = np.array(values).T
            good = (d >= threshold) & (u <= -threshold)
            wrong = (d <= -threshold) & (u >= threshold)
            incorrect += int(np.count_nonzero(wrong))
            decided += int(np.count_nonzero(good | wrong))
            supported += np.count_nonzero(good) * 2 >= len(values)
        if supported < 12:
            return None
        sectors += int(supported)
    return dict(threshold_pwm=threshold, qualified_sectors=sectors, decisions=decided, incorrect=incorrect)


def identify_backlash(training, validation):
    """Use same-code deflections at opposite forces; displacement and force direction are independent."""
    report = dict(
        state="retained", parameters=None, validation={}, units="output encoder counts; external load in N m"
    )
    try:
        training = list(training)
        validation = list(validation)
        trained, fit_samples = _load_contrasts(training, 0)
        tested, test_samples = _load_contrasts(validation, 1)
        if fit_samples & test_samples or trained.keys() != tested.keys():
            raise ValueError(
                "Training and holdout need separate samples at identical calibrated loads and directions."
            )
        keys = sorted(trained)
        # Each angle sector, travel direction and load gets one vote. The change
        # of load sign traverses the full gap plus twice the one-sided elastic displacement.
        moment = np.array([2 * load for _, load, _ in keys])
        y = np.array([np.median(trained[k]) for k in keys])
        design = np.column_stack((np.ones(len(keys)), moment))
        clearance, compliance = np.linalg.lstsq(design, y, rcond=None)[0]
        if clearance <= 0 or compliance < 0:
            raise ValueError(
                "A positive clearance and nonnegative compliance were not resolved in the common force frame."
            )
        # Quantize here to the target represented by the GD32, before scoring.
        gap_q8 = round(float(clearance) * 256)
        if not 1 <= gap_q8 <= 2048:
            raise ValueError("The inferred clearance is outside the supported sub-count range.")
        baseline_compliance = float(np.dot(moment, y) / np.dot(moment, moment))
        validation_rows = []
        for key, force in zip(keys, moment):
            actual = tested[key]
            rmse = lambda residual: float(np.sqrt(np.mean(residual**2)))
            base = rmse(actual - force * baseline_compliance)
            proposed = rmse(actual - (gap_q8 / 256 + force * compliance))
            validation_rows.append(
                dict(
                    load_nm=force / 2,
                    direction=key[-1],
                    source_run=key[0],
                    clearance_model_rmse=proposed,
                    elastic_only_rmse=base,
                )
            )
        report["validation"] = dict(
            calibrated_loads_nm=sorted(set(moment / 2)),
            gap_counts=float(clearance),
            compliance_counts_per_nm=float(compliance),
            sectors_per_direction=16,
            comparisons=validation_rows,
        )
        if any(r["clearance_model_rmse"] >= r["elastic_only_rmse"] for r in validation_rows):
            raise ValueError(
                "Clearance compensation did not improve held-out deflection at every tested load and direction."
            )
        # Inertial motor effort and friction can reverse without external loading.
        # Check the device's actual side detector, in its own measured range, against
        # each direction of known external torque on different sweeps.
        force = _force_evidence(training)
        held = _force_evidence(validation)
        expected = {(run, leg, sign) for run, _, leg in keys for sign in (-1, 1)}
        trained_gate = None
        # The largest supported deadband avoids extrapolating the measured
        # direction signal down into the unmeasured near-zero load range.
        for threshold in range(60, 0, -1):
            candidate = _sign_check(force, threshold, expected)
            if candidate and not candidate["incorrect"]:
                trained_gate = candidate
                break
        if not trained_gate:
            raise ValueError(
                "Gap and compliance were identified. Fresh timed observer load estimates must also distinguish the known external force in each direction."
            )
        held_gate = _sign_check(held, trained_gate["threshold_pwm"], expected)
        report["validation"].update(training_force=trained_gate, holdout_force=held_gate)
        if not held_gate or held_gate["incorrect"]:
            raise ValueError(
                "The inferred load-side sign did not match the known force on independent sweeps."
            )
        report.update(
            state="proposed",
            parameters=dict(
                slack_q8=gap_q8, force_threshold_pwm=trained_gate["threshold_pwm"], takeup_rate_counts_s=1
            ),
            reason="Verify matched loaded reversals at the slowest available take-up rate.",
        )
    except (KeyError, TypeError, ValueError, ArithmeticError) as exc:
        report["reason"] = str(exc)
    return report
