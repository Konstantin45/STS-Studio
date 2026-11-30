"""Independent PWM/MT6701 identification for the optional precision controller."""

from collections import defaultdict
import math

import numpy as np

from .backlash import identify_backlash
from .drive import _blocks
from .kalman import process_noise, quantize_gain, stable_intervals, steady_gain


def _segments(recordings, *, capture_ids=None):
    """Keep original motor timestamps and all observed PWM edges. Split at missing evidence."""
    result = defaultdict(list)
    identities = set()
    for level, recorded in recordings.items():
        for capture,source in enumerate(_blocks(recorded)):
            if len(source) < 3:
                continue

            def col(name):
                return np.array([int(r[name]) for r in source], dtype=np.int64)

            mask = 2**32 - 1
            ticks, mt, seq, pt, u, raw = map(
                col, ("tick", "motor_tick", "pwm_seq", "pwm_tick", "applied_pwm", "rotor")
            )
            identities.update(zip(mt.tolist(), seq.tolist(), raw.tolist()))
            elapsed = np.r_[0, np.cumsum(np.diff(ticks) & mask)]
            t = elapsed - ((ticks - mt) & mask)
            edges = elapsed - ((ticks - pt) & mask)
            x = np.r_[0, np.cumsum((np.diff(raw) + 2**31) % 2**32 - 2**31)] / 1380.0
            if np.any(np.diff(elapsed) > 2**31) or np.any(elapsed - t > 60_000):
                raise ValueError("The device clock or motor acquisition timestamp is inconsistent.")
            if "motor_raw" in source[0] and np.any(raw % 16384 != col("motor_raw")):
                raise ValueError("The MT6701 single-turn and multiturn samples disagree.")
            changes = np.diff(seq) & mask
            if np.any((changes == 0) & ((np.diff(edges) != 0) | (np.diff(u) != 0))):
                raise ValueError("Applied duty changed without a timestamped PWM edge.")
            if np.any((np.diff(t) == 0) & (np.diff(raw) != 0)):
                raise ValueError("MT position changed at the same acquisition timestamp.")
            cut = (np.diff(t) > 90_000) | (np.diff(t) < 0) | (changes > 1)
            for indices in np.split(np.arange(len(t)), np.flatnonzero(cut) + 1):
                change = indices[np.r_[True, np.diff(seq[indices]) != 0]]
                samples = indices[np.r_[True, np.diff(t[indices]) > 0]]
                samples = samples[t[samples] >= edges[change[0]]]
                if len(samples) < 12:
                    continue
                if np.any(np.diff(edges[change]) <= 0):
                    raise ValueError("Applied PWM edge times are not strictly ordered.")
                result[int(level)].append((t[samples] / 6e6, x[samples], edges[change] / 6e6, u[change]))
                if capture_ids is not None:
                    capture_ids[int(level)].append(capture)
    return result, identities


def _dynamics(segments, *, timed=False,capture_ids=None):
    """Apply the same triangular time kernel to acceleration and velocity.

    The difference of two position secants is the triangularly weighted
    acceleration. Integration by parts gives the matching velocity from the
    two position integrals. Combining that acceleration with a box-averaged
    velocity biases ``acc + a*velocity`` even on an exact exponential plant.
    Integrals use trapezoids between genuine observations at their device times;
    they do not claim missing native samples were measured.
    """
    rows = []
    block = 0
    for level, parts in sorted(segments.items()):
        for index,(t, x, edges, pwm) in enumerate(parts):
            block += 1
            relative = x - x[0]
            integral = np.r_[0., np.cumsum(np.diff(t) * (relative[1:] + relative[:-1]) / 2)]
            for mid in range(1, len(t) - 1):
                left = np.searchsorted(t, t[mid] - 0.012, side="right") - 1
                right = np.searchsorted(t, t[mid] + 0.012)
                if left < 0 or right >= len(t):
                    continue
                first, last = np.searchsorted(edges, [t[left], t[right]], side="right") - 1
                if first < 0 or first != last or abs(pwm[first]) != level:
                    continue
                d1 = t[mid] - t[left]
                d2 = t[right] - t[mid]
                v1 = (x[mid] - x[left]) / d1
                v2 = (x[right] - x[mid]) / d2
                velocity = 2 * ((integral[right] - integral[mid]) / d2
                                - (integral[mid] - integral[left]) / d1) / (d1 + d2)
                row = (level, pwm[first], (v2 - v1) * 2 / (d1 + d2), velocity)
                capture=capture_ids[level][index] if capture_ids is not None else block
                rows.append(row + (capture, t[mid]) if timed else row)
    if not rows:
        raise ValueError("No resolved same-duty acceleration windows were recorded.")
    return np.array(rows)


def _check_directions(rows, levels):
    for level in levels:
        for sign in (-1, 1):
            selected = rows[:, 1] == sign * level
            if selected.sum() < 12:
                raise ValueError(
                    f"Too few resolved accelerating and braking samples at signed PWM {sign*level}."
                )


def _fit_plant(parts):
    # Train on position rather than differentiating two nearly equal velocities.
    # Project out initial position, unknown initial velocity and a constant load
    # for EACH block. All PWM edges remain observations in their real time frame.
    blocks = []
    for level, segments in parts.items():
        for t, x, edges, duty in segments:
            window = (
                (t >= edges[np.flatnonzero(abs(duty) == level)[0]])
                if np.any(abs(duty) == level)
                else np.zeros(len(t), bool)
            )
            indices = np.flatnonzero(window)
            if len(indices) < 24:
                continue
            t, x = t[indices], x[indices]
            first = np.searchsorted(edges, t[0], side="right") - 1
            keep = (edges > t[0]) & (edges < t[-1])
            u = np.r_[duty[first], duty[keep]]
            if set(u) != {-level, level}:
                continue
            starts = np.r_[t[0], edges[keep]]
            elapsed = np.maximum(t[:, None] - starts[None, :], 0.0)
            blocks.append((t - t[0], x - x[0], elapsed, np.diff(np.r_[0, u]), level))
    if not blocks or set(k[-1] for k in blocks) != set(parts):
        raise ValueError("A qualified PWM level lacks a continuous physical record with both input signs.")

    def loss(aq):
        a = aq / 16
        projected = []
        for t, x, elapsed, steps, level in blocks:
            bv = -np.expm1(-a * t) / a
            nuisance = np.stack((np.ones(len(t)), bv, t), axis=1)
            q, _ = np.linalg.qr(nuisance, mode="reduced")
            forced = ((elapsed + np.expm1(-a * elapsed) / a) / a) @ steps
            projected.append(
                ((forced - q @ (q.T @ forced)) / math.sqrt(len(t)), (x - q @ (q.T @ x)) / math.sqrt(len(t)))
            )
        u = np.concatenate([i[0] for i in projected])
        y = np.concatenate([i[1] for i in projected])
        uu = u @ u
        if uu <= 1e-16:
            return math.inf, 0
        bq = round(float((u @ y) / uu * 16))
        residual = y - u * (bq / 16)
        return float(residual @ residual), bq

    # Search on the device's quantized damping grid. Refine around the best
    # coarse bracket; the independent recording never chooses parameters.
    coarse = sorted(set(int(i) for i in np.rint(np.geomspace(1, 8192, 21))))
    scores = {x: loss(x) for x in coarse}
    winner = min(coarse, key=lambda p: scores[p][0])
    j = coarse.index(winner)
    lo, hi = coarse[max(j - 1, 0)], coarse[min(j + 1, len(coarse) - 1)]
    while hi - lo > 8:
        xs = sorted(set(int(i) for i in np.rint(np.linspace(lo, hi, 7))))
        for x in xs:
            if x not in scores:
                scores[x] = loss(x)
        j = min(range(len(xs)), key=lambda k: scores[xs[k]][0])
        lo, hi = xs[max(0, j - 1)], xs[min(len(xs) - 1, j + 1)]
    for x in range(lo, hi + 1):
        if x not in scores:
            scores[x] = loss(x)
    aq = min(scores, key=lambda p: scores[p][0])
    mse, bq = scores[aq]
    if not math.isfinite(mse):
        raise ValueError("The PWM response does not identify independent damping and input gain.")
    if not 1 <= aq <= 8192 or not 1 <= bq <= 65535:
        raise ValueError("Measured damping or physical PWM gain is outside the device coefficient range.")
    return int(aq), int(bq)


def _observer(parts, a, b, gains, low, high, vmax, motor_dt, carry_velocity_fraction=False):
    """Use the GD32 integer update. Only genuine observations apply an innovation."""
    from .kalman import device_step, trunc_div

    scores = defaultdict(list)
    gain = (gains["kx_q15"], gains["kv_q8"], gains["kd_q1"])
    plant = (round(a * 16), round(b * 16), low, high, vmax)
    native_period = round(motor_dt * 6e6)
    for level, segments in parts.items():
        for ts, pos, es, duty in segments:
            t = np.rint(ts * 6e6).astype(int).tolist()
            edges = np.rint(es * 6e6).astype(int).tolist()
            pwm = duty.tolist()
            mt = np.rint((pos - pos[0]) * 1380).astype(int).tolist()
            state = (0, 0, 0)
            velocity16 = 0
            remainder = 0
            edge = 0
            for i in range(1, len(t)):
                start, end = t[i - 1], t[i]
                dt = end - start
                previous_v = velocity16
                delta = mt[i] - mt[i - 1]
                instant = trunc_div(delta * 69565, dt)
                # The sparse archive lacks individual native velocity updates.
                # Combine the stock 1/8 smoothing using the captured mean speed.
                native = dt <= 1.5 * native_period
                if native:
                    residual = instant - velocity16 + remainder
                    step = trunc_div(residual, 8)
                    velocity16 += step
                    remainder = residual - 8 * step if carry_velocity_fraction else 0
                else:
                    remainder = 0  # Missing MT updates prevent reconstructing their exact fractional carry.
                    velocity16 += math.trunc(
                        (instant - velocity16) * (-math.expm1(math.log(7 / 8) * dt / native_period))
                    )
                while edge + 1 < len(edges) and edges[edge + 1] <= start:
                    edge += 1
                measured = trunc_div(mt[i] * 65536, 1380)
                score = abs(previous_v) <= vmax * 16
                # Integrate across recorded PWM switches. Keep intervening native
                # predictor ticks for sparse archives, while skipping their absent innovations.
                n = 1 if native else max(1, round(dt / native_period))
                before = start
                for j in range(1, n + 1):
                    after = start + round(j * dt / n)
                    cursor = before
                    covered = 0
                    lo = hi = pwm[edge]
                    while edge + 1 < len(edges) and edges[edge + 1] <= after:
                        when = edges[edge + 1]
                        covered += (when - cursor) * pwm[edge]
                        cursor = when
                        edge += 1
                        lo = min(lo, pwm[edge])
                        hi = max(hi, pwm[edge])
                    u = trunc_div(covered + (after - cursor) * pwm[edge], after - before)
                    score = score and (low <= lo <= hi <= high or -high <= lo <= hi <= -low)
                    state, predicted = device_step(
                        state,
                        after - before,
                        u,
                        velocity16 if j == n else previous_v,
                        measured if j == n else None,
                        plant,
                        gain,
                        interval_bounds=(lo, hi),
                    )
                    before = after
                if score and end - t[0] >= 210_000:
                    baseline = delta / 1380 - previous_v / 16 * dt / 6e6
                    scores[level, 1 if u > 0 else -1].append(((measured - predicted) / 65536, baseline))
    return scores


def _skipped_motor_updates(recordings):
    """Return the smallest observed MT counter advance across the entire independent pass."""
    smallest = None
    for blocks in recordings.values():
        for rows in _blocks(blocks):
            for left, right in zip(rows, rows[1:]):
                try:
                    count = (int(right["motor_sample_count"]) - int(left["motor_sample_count"])) & 0xffffffff
                    ticks = (int(right["motor_tick"]) - int(left["motor_tick"])) & 0xffffffff
                    pwm_steps = (int(right["pwm_seq"]) - int(left["pwm_seq"])) & 0xffffffff
                except (KeyError, TypeError, ValueError):
                    return None
                if not ticks and not count:
                    continue
                # Same bounds as the firmware's accepted motor acquisition. A reset,
                # missing duty edge, or unexplained counter cannot justify a preview.
                if pwm_steps > 1 or not 0 < count < 2**31 or not 500*count <= ticks <= 9000*count:
                    return None
                smallest = count if smallest is None else min(smallest, count)
    return smallest


def supports_sparse_observer_trial(evidence, parameters):
    """An unresolved host recording can nominate one bounded free-shaft trial."""
    c = evidence.get("capture", {})
    rows = evidence.get("bands", [])
    design = evidence.get("selected_design", {})
    fit = evidence.get("fit_parameters", {})
    gains = design.get("quantized_gains", {})
    stability = design.get("stability", {})
    radii = (stability.get("active_radius"), stability.get("kinematic_radius"))
    if (not parameters or not fit or not gains or parameters != dict(fit, **gains)
            or stability.get("ticks") != [500, 9000] or stability.get("tested_intervals") != 8501
            or not all(type(x) in (int, float) and 0 <= x < 1 for x in radii)
            or type(c.get("intervals")) is not int or c["intervals"] <= 0
            or c.get("sparse_intervals") != c["intervals"]
            or type(c.get("minimum_motor_counter_advance")) is not int
            or c["minimum_motor_counter_advance"] < 2 or len(rows) != 6):
        return False
    groups = set()
    for row in rows:
        if not isinstance(row, dict):
            return False
        values = (row.get("candidate_rmse"), row.get("baseline_rmse"))
        limits = (row.get("low"), row.get("high"))
        if (not all(type(n) in (int, float) and math.isfinite(n) and n >= 0 for n in values)
                or values[0] >= 1 or not all(type(n) is int for n in limits)
                or row.get("direction") not in (-1, 1)
                or type(row.get("windows")) is not int or row["windows"] < 12):
            return False
        groups.add((*limits, row["direction"]))
    bands = {(lo, hi) for lo, hi, _ in groups}
    return len(bands) == 3 and groups == {(lo, hi, side) for lo, hi in bands for side in (-1, 1)}


def _bands(scores, levels):
    rows = []
    for group in np.array_split(levels, 3):
        for sign in (-1, 1):
            if any(len(scores.get((int(l), sign), [])) < 12 for l in group):
                raise ValueError(
                    "Every PWM level needs at least 12 scored samples in each direction of the separate pass."
                )
            # A long block cannot outweigh another PWM level within its band.
            means = [np.mean(np.square(scores[int(l), sign]), axis=0) for l in group]
            candidate, baseline = np.sqrt(np.mean(means, axis=0))
            if not np.isfinite([candidate, baseline]).all():
                raise ValueError("Non-finite velocity or duty prediction.")
            rows.append(
                dict(
                    low=int(group[0]),
                    high=int(group[-1]),
                    direction=sign,
                    windows=sum(len(scores[int(l), sign]) for l in group),
                    candidate_rmse=float(candidate),
                    baseline_rmse=float(baseline),
                )
            )
    return rows


def _retained(reason):
    return dict(state="retained", reason=reason, parameters=None, validation={})


def _measured_speed_limit(segments):
    # Consecutive physical secants protect the upper coverage bound against one
    # spurious MT reading. Three intervals must sustain that sign and speed.
    limits = {1: [], -1: []}
    for level, parts in segments.items():
        for t, x, edges, u in parts:
            speeds = np.diff(x) / np.diff(t)
            if len(speeds) < 3:
                continue
            signs = u[np.searchsorted(edges, t[:-1], side="right") - 1]
            for sign in (-1, 1):
                triples = np.lib.stride_tricks.sliding_window_view(speeds * sign, 3)
                applied = np.lib.stride_tricks.sliding_window_view(signs, 3)
                valid = np.all(applied == sign * level, axis=1) & np.all(triples > 0, axis=1)
                if np.count_nonzero(valid) >= 3:
                    limits[sign].append(float(np.percentile(np.min(triples[valid], axis=1), 95)))
    if not all(limits.values()):
        raise ValueError("Three consecutive genuine motor intervals must confirm both speed signs.")
    return min(4095, int(min(max(limits[sign]) for sign in (-1, 1))))


def _design_observer(parts, a, b, noise, base, levels, motor_dt, evidence, carry_velocity_fraction=False):
    # Imperfect acceleration and irregular acquisition also affect the position
    # residual in motion. Keep this training-derived design allowance separate
    # from the stationary sensor variance. Never assign it to sensor noise.
    errors = []
    for segments in parts.values():
        for t, x, edges, u in segments:
            dt = np.diff(t)
            v = np.diff(x) / dt
            errors.extend(np.diff(v) * dt[1:])
    r0 = noise["position_variance"]
    upper = max(r0, float(np.mean(np.square(errors))))
    evidence.update(motion_prediction_variance=upper, training_choices=[])
    best = None
    for r in np.unique(np.geomspace(r0, upper, 9)):
        row = dict(design_position_variance=float(r), inflation=float(r / r0))
        evidence["training_choices"].append(row)
        try:
            raw = steady_gain(a, dict(noise, position_variance=r))
            row["gain"] = raw.tolist()
            gains = quantize_gain(raw)
            row["quantized_gains"] = gains
            stab = stable_intervals(a, gains)
            row["stability"] = stab
            checks = _bands(
                _observer(parts, a, b, gains, levels[0], levels[-1], base["speed_limit_counts_s"], motor_dt, carry_velocity_fraction),
                levels,
            )
            worst = max(z["candidate_rmse"] / max(1e-12, z["baseline_rmse"]) for z in checks)
            row.update(worst_training_error_ratio=worst)
            if best is None or worst < best[0]:
                best = (worst, gains, row)
        except (ValueError, ArithmeticError, np.linalg.LinAlgError) as exc:
            row["reason"] = str(exc)
    if best is None:
        raise ValueError(
            "No representable stationary Kalman gain was stable across the full device interval range with adequate training coverage."
        )
    evidence["selected_design"] = best[2]
    return best[1]


def identify_drive_features(model, training, validation, *, motor_period_s=0.0005, carry_velocity_fraction=False,
                            verified_motor_counters=False):
    """Calculate quantized candidates without changing the servo. Both still require physical comparison."""
    try:
        if (
            not model
            or not model.get("qualified_for_control")
            or model.get("validation_method") != "free_running_pwm"
        ):
            raise ValueError("A motor model qualified on an independent PWM recording is required.")
        if not 0.00035 <= motor_period_s <= 0.00075:
            raise ValueError("The motor sampling period was not verified for this controller.")
        levels = sorted(map(int, training))
        if (
            len(levels) < 4
            or levels != sorted(map(int, validation))
            or [levels[0], levels[-1]] != list(model["qualified_pwm"])
            or not 0 < levels[0] < levels[-1] <= 250
        ):
            raise ValueError("Both passes must cover the same qualified PWM range.")
        train, first = _segments(training)
        captures=defaultdict(list)
        test, second = _segments(validation,capture_ids=captures)
        if first & second:
            raise ValueError("The claimed independent passes reuse actual motor/PWM acquisitions.")
        timed = _dynamics(train, timed=True)
        train_rows = timed[:, :4]
        test_rows = _dynamics(test,timed=True,capture_ids=captures)
        _check_directions(train_rows, levels)
        aq, bq = _fit_plant(train)
        a, b = aq / 16, bq / 16
        vmax = _measured_speed_limit(train)
        if vmax < 1:
            raise ValueError("Insufficient bidirectional measured speed range.")
        base = dict(
            decay_q4=aq, input_gain_q4=bq, speed_limit_counts_s=vmax, pwm_min=levels[0], pwm_max=levels[-1]
        )
        train_rows = train_rows[np.abs(train_rows[:, 3]) <= vmax]
        test_rows = test_rows[np.abs(test_rows[:, 3]) <= vmax]
        observer = _retained(
            "The observer did not improve held-out position prediction in every PWM band and direction."
        )
        evidence = observer["validation"]
        intervals = np.concatenate([np.diff(t) for parts in test.values() for t, *_ in parts])
        missed = int(np.count_nonzero(intervals > 1.5 * motor_period_s))
        evidence.update(
            metric="causal next MT position, output counts",
            replay=(
                "Sparse independent MT observations; no invented intermediate encoder samples."
                if missed
                else "Native-period independent MT observations."
            ),
            capture=dict(
                motor_period_ms=motor_period_s * 1000,
                intervals=len(intervals),
                sparse_intervals=missed,
                median_interval_ms=float(np.median(intervals) * 1000),
            ),
            disturbance_units="equivalent PWM; includes friction and model error",
            dynamics_operator="matched_triangular_position_integrals_v1",
            fit_parameters=base,
        )
        try:
            resid = timed[:, 2] + a * timed[:, 3] - b * timed[:, 1]
            noise = process_noise(train, np.c_[timed[:, 4:6], resid])
            evidence["noise"] = noise
            gains = _design_observer(train, a, b, noise, base, levels, motor_period_s, evidence, carry_velocity_fraction)
            checks = _bands(_observer(test, a, b, gains, levels[0], levels[-1], vmax, motor_period_s, carry_velocity_fraction), levels)
            evidence["bands"] = checks
            fully_sparse = missed == len(intervals)
            min_step = _skipped_motor_updates(validation) if fully_sparse and verified_motor_counters else None
            evidence["capture"]["minimum_motor_counter_advance"] = min_step
            evidence["native_prediction"] = "unverified" if missed else "measured"
            if all(r["candidate_rmse"] < r["baseline_rmse"] for r in checks):
                observer.update(
                    state="proposed",
                    reason="Independent recorded-position prediction passed; verify closed-loop response.",
                    parameters=dict(base, **gains),
                )
            elif supports_sparse_observer_trial(evidence, dict(base, **gains)):
                # No contiguous native observations exist. A sparse loss cannot
                # determine the native winner. A full output count is the firmware's
                # innovation reseed boundary; a band this poor is excluded even here.
                observer.update(
                    state="trial_only",
                    reason=(f"The host read the motor every {np.median(intervals)*1000:.2f} ms "
                            f"(motor period {motor_period_s*1000:.2f} ms). The recording cannot settle "
                            "native prediction accuracy. Test the candidate on matched free-shaft returns."),
                    parameters=dict(base, **gains),
                )
        except (ValueError, ArithmeticError, np.linalg.LinAlgError) as exc:
            observer["reason"] = str(exc)
        # Check inverse dynamics against a static speed-only fit trained on pass 1.
        # The drive waveform contains genuine acceleration, but no planner reference.
        v = train_rows[:, 3]
        static = float(np.dot(v, train_rows[:, 1]) / np.dot(v, v))
        cap = min(60, levels[-1])
        scores = defaultdict(list)
        clusters=defaultdict(list)
        continuous=defaultdict(list)
        both_truncated=defaultdict(list)
        for level, u, acc, velocity,capture,_ in test_rows:
            raw=(acc+a*velocity)/b
            pred = float(np.clip(np.trunc((acc + a * velocity) / b), -cap, cap))
            baseline = float(np.clip(np.rint(static * velocity), -cap, cap))
            key=int(level),int(np.sign(u))
            error=(u-pred,u-baseline)
            scores[key].append(error)
            clusters[(*key,int(capture))].append(error)
            continuous[key].append((u-float(np.clip(raw,-cap,cap)),u-float(np.clip(static*velocity,-cap,cap))))
            both_truncated[key].append((u-pred,u-float(np.clip(np.trunc(static*velocity),-cap,cap))))
        checks = _bands(scores, levels)
        forward = _retained(
            "The inverse-dynamics duty estimate did not improve every held-out band and direction."
        )
        forward["validation"] = dict(
            metric="physical applied PWM from measured acceleration and velocity",
            bands=checks,
            existing_static_gain=static,
            feedforward_cap=cap,
            fit_parameters=base,
            model_qualified=True,model_validation=model["validation_method"],
            dynamics_operator="matched_triangular_position_integrals_v1",
            duty_quantization=dict(candidate="truncate_toward_zero",baseline="nearest_integer",
                note="Duty conversion uses firmware truncation; measured secants do not reconstruct the native planner.",
                continuous_bands=_bands(continuous,levels),both_truncated_bands=_bands(both_truncated,levels)),
        )
        from .feedforward import capture_uncertainty,supports_feedforward_trial
        forward["validation"]["capture_uncertainty"]=capture_uncertainty(clusters,levels,checks,validation,
            verified_motor_counters=verified_motor_counters,training_recordings=training)
        if all(r["candidate_rmse"] < r["baseline_rmse"] for r in checks):
            forward.update(
                state="proposed",
                reason="Inverse-dynamics PWM passed; compare the actual planner on matched movements.",
                parameters=dict(base, feedforward_limit_pwm=cap),
            )
        elif supports_feedforward_trial(forward["validation"],dict(base,feedforward_limit_pwm=cap)):
            forward.update(state="trial_only",parameters=dict(base,feedforward_limit_pwm=cap),
                reason="Whole-capture repeat variability leaves the non-improving bands inconclusive. "
                       "Compare the frozen candidate on matched free-shaft movements before accepting it.")
        return dict(observer=observer, trajectory_feedforward=forward)
    except (KeyError, TypeError, IndexError, ValueError, ArithmeticError, np.linalg.LinAlgError) as exc:
        return {key: _retained(str(exc)) for key in ("observer", "trajectory_feedforward")}
