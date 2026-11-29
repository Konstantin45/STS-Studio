"""Replay raw acquisition records and compare candidate corrections on independent passes."""
from collections import defaultdict
import math

import numpy as np

from ._servoproject import CoggingTorqueCalibrationGenerator, OutputEncoderCalibrationGenerator


def repeatability(returns, target_deg=0.05):
    """Score matched settled returns using worst observed pair and stated error bounds."""
    pairs = defaultdict(dict)
    sources, goals = set(), set()
    if not math.isfinite(target_deg) or target_deg <= 0:
        raise ValueError("A positive target in degrees is required")
    for row in returns:
        side = row["approach"]
        pair = pairs[row["pair"]]
        angle, uncertainty = float(row["angle_deg"]), row.get("uncertainty_deg")
        goal = float(row["goal_deg"])
        if not math.isfinite(angle) or not math.isfinite(goal):
            raise ValueError("An angle or goal is not finite")
        if side not in ("below", "above") or side in pair:
            raise ValueError("Each pair requires one return from each direction")
        if uncertainty is not None:
            uncertainty = float(uncertainty)
            if not math.isfinite(uncertainty) or uncertainty < 0:
                raise ValueError("Invalid reference uncertainty")
        pair[side] = angle, uncertainty
        goals.add(goal)
        sources.add(row["source"])
    if len(pairs) < 2 or len(goals) != 1 or len(sources) != 1 or any(len(p) != 2 for p in pairs.values()):
        raise ValueError("Repeated complete pairs must use the same goal and reference")
    source = sources.pop()
    if source not in ("external", "feedback"):
        raise ValueError("Unknown measurement source")
    result = []
    for name, pair in pairs.items():
        low, lo_bound = pair["below"]
        high, hi_bound = pair["above"]
        difference = (low - high + 180) % 360 - 180
        bound = None if lo_bound is None or hi_bound is None else lo_bound + hi_bound
        result.append(dict(pair=name, signed_deg=difference, uncertainty_deg=bound))
    status = "external_reference_required"
    if source == "external":
        status = "inconclusive"
        if any(p["uncertainty_deg"] is not None and abs(p["signed_deg"]) - p["uncertainty_deg"] > target_deg for p in result):
            status = "exceeded_on_tested_pairs"
        elif all(p["uncertainty_deg"] is not None and abs(p["signed_deg"]) + p["uncertainty_deg"] <= target_deg for p in result):
            status = "met_on_tested_pairs"
    return dict(status=status, target_deg=target_deg, source=source, pairs=result,
                worst_gap_deg=max(abs(p["signed_deg"]) for p in result))


def _unwrap(counts, modulus):
    delta = (np.diff(counts) + modulus // 2) % modulus - modulus // 2
    if np.any(np.abs(delta) == modulus // 2):
        raise ValueError("Ambiguous half-turn or half-range transition")
    return np.r_[counts[0], counts[0] + np.cumsum(delta)]


def _paired(rows, *, clock_hz=6_000_000, ratio=345, motor_cpr=16384, output_cpr=4096):
    rows = list(rows)
    if len(rows) < 3 or not all(math.isfinite(x) and x > 0 for x in (clock_hz, motor_cpr, output_cpr)) or not math.isfinite(ratio) or not ratio:
        raise ValueError("Missing samples or invalid sensor geometry")
    def col(name, alias=None):
        return np.array([int(row[name] if name in row else row[alias]) for row in rows], dtype=np.int64)
    word = 2**32
    tick = col("tick", "tick_6MHz")
    if np.any((tick < 0) | (tick >= word)):
        raise ValueError("Device timestamp out of range")
    elapsed = _unwrap(tick, word) - tick[0]
    if np.any(np.diff(elapsed) < 0):
        raise ValueError("Device clock restarted or reversed")
    def sensor_ticks(name):
        ticks = col(name+"_tick")
        age = (tick-ticks) % word
        if np.any((ticks < 0) | (ticks >= word) | (age > clock_hz * 0.010)):
            raise ValueError("Invalid or stale " + name + " timestamp")
        time = elapsed-age
        if np.any(np.diff(time) < 0):
            raise ValueError("Non-monotonic " + name + " acquisition")
        if name+"_errors" in rows[0] and np.any(np.diff(col(name+"_errors")) != 0):
            raise ValueError(name + " acquisition error during recording")
        return time
    mt, ot = sensor_ticks("motor"), sensor_ticks("output")
    rotor = _unwrap(col("rotor", "motor_unwrapped"), word)
    raw = col("output_raw")
    if np.any((raw < 0) | (raw >= output_cpr)):
        raise ValueError("Output sample outside sensor range")
    output = _unwrap(raw, output_cpr)
    if np.any((np.diff(mt) == 0) & (np.diff(rotor) != 0)) or np.any((np.diff(ot) == 0) & (np.diff(output) != 0)):
        raise ValueError("Angle changed at the same acquisition timestamp")
    unique = np.r_[True, np.diff(mt) > 0]
    mt, rotor = mt[unique], rotor[unique]
    if len(mt) < 2:
        raise ValueError("Motor sensor did not advance")
    j = np.searchsorted(mt, ot, side="left").clip(1, len(mt)-1)
    valid = np.r_[True, np.diff(ot) > 0] & (ot >= mt[0]) & (ot <= mt[-1])
    valid &= (mt[j] - mt[j-1]) <= 0.010 * clock_hz
    if np.count_nonzero(valid) < 3:
        raise ValueError("Too few fresh paired samples")
    motor = np.interp(ot[valid], mt, rotor) * (360.0 / (ratio * motor_cpr))
    out = output[valid] * (360.0 / output_cpr)
    labels = np.array([row.get("leg", "") for row in rows])[valid]
    return (ot[valid]-ot[valid][0])/clock_hz, out, motor, labels


def shaft_report(rows, **geometry):
    t, out, motor, _ = _paired(rows, **geometry)
    diff = out-out[0] - (motor-motor[0])
    return dict(samples=len(t), duration_s=float(t[-1]), output_travel_deg=float(np.ptp(out)),
                motor_referred_travel_deg=float(np.ptp(motor)), relative_peak_to_peak_deg=float(np.ptp(diff)),
                time_s=t.tolist(), output_deg=out.tolist(), motor_displacement_deg=(motor-motor[0]).tolist(),
                relative_displacement_deg=diff.tolist())


def _cycle(knots, phase):
    return np.interp(phase % 1 * len(knots), np.arange(len(knots)+1), np.r_[knots, knots[0]])


def output_map(train_rows, validation_rows, *, active_knots=None, device_table=False, **geometry):
    """Quantize a candidate in native output counts, then test against the active map."""
    if train_rows is validation_rows:
        raise ValueError("Supply independent fit and validation captures")
    def samples(rows):
        rows = [r for r in rows if r.get("leg") in ("ascending", "descending")]
        t, out, motor, labels = _paired(rows, **geometry)
        for side in ("ascending", "descending"):
            select = labels == side
            if not np.any(select) or np.ptp(out[select]) < 359:
                raise ValueError("Both directions require a complete output revolution")
            if device_table:
                direction = 1 if side == "ascending" else -1
                output_travel = direction * (out[select][-1] - out[select][0])
                motor_travel = direction * (motor[select][-1] - motor[select][0])
                if output_travel < 359 or abs(motor_travel-output_travel) > 5:
                    raise ValueError("Both encoders must confirm the commanded revolution and gear ratio")
        return t, out, motor, labels
    t, out, motor, training_labels = samples(train_rows)
    cpr = geometry.get("output_cpr", 4096)
    scale = cpr / 360.0
    training_error = (out-out[0]-(motor-motor[0]))*scale
    if device_table:
        if cpr != 4096:
            raise ValueError("The device table requires a 4096-count output encoder")
        # The magnetic sensor has one code per count and explicit travel labels.
        # Weight each code once and both directions equally so dwell and gear
        # preload cannot masquerade as a phase-dependent angle correction.
        raw = np.rint(out*scale).astype(int) % 4096
        bins = ((raw+16)//32) % 128
        sides = []
        for side in ("ascending", "descending"):
            medians = []
            for i in range(128):
                select = (training_labels == side) & (bins == i)
                codes, errors = raw[select], training_error[select]
                unique = np.unique(codes)
                offsets = (unique - i*32 + 16) % 4096 - 16
                if len(unique) < 8 or min(offsets) > -4 or max(offsets) < 4:
                    raise ValueError("Both directions must traverse each output knot on the training pass")
                medians.append(np.median([np.median(errors[codes == code]) for code in unique]))
            sides.append(medians)
        midpoints = np.mean(sides,axis=0)
        candidate = np.rint(4 * (midpoints - np.mean(midpoints)))
        if min(candidate) < -128 or max(candidate) > 127:
            raise ValueError("Output correction exceeds the device quarter-count table")
        proposed = candidate / 4
        measured_knots = len(proposed)
    else:
        training = np.column_stack((t, out*scale, training_error))
        model = OutputEncoderCalibrationGenerator(training, True, cpr)
        curve = np.asarray(model.meanList[:-1]) * cpr / 4096
        proposed = np.rint(curve)
        measured_knots = int(model.measuredBinCount)
    active = np.zeros(1) if active_knots is None else np.asarray(active_knots, dtype=float)
    if active.ndim != 1 or not len(active) or not np.all(np.isfinite(active)):
        raise ValueError("Invalid active output map")
    _, out, motor, labels = samples(validation_rows)
    phase = (out % 360.0) / 360.0
    residual = (out-out[0]-(motor-motor[0]))*scale
    bins = np.floor(phase * 128).astype(int)
    if device_table:
        raw = np.rint(out*scale).astype(int) % 4096
        for side in ("ascending","descending"):
            for i in range(128):
                if len(np.unique(raw[(bins == i) & (labels == side)])) < 8:
                    raise ValueError("Held-out motion must cover all output sectors in both directions")
    def centered_sector_errors(knots, side):
        if device_table and len(knots) == 128:
            # Match the signed division in the GD32 Q4 position loop exactly.
            q2 = np.rint(knots*4).astype(int)
            left = q2[raw//32]
            right = q2[(raw//32+1)%128]
            correction = (left*4 + np.trunc((right-left)*(raw%32)/8))/16
        else:
            correction = _cycle(knots, phase)
        errors = residual-correction
        medians = []
        for i in range(128):
            selection = (bins == i) & (labels == side)
            part = errors[selection]
            if len(part) < 3:
                raise ValueError("Missing independent directional bin coverage")
            if device_table:
                codes = raw[selection]
                part = [np.median(part[codes == code]) for code in np.unique(codes)]
            medians.append(np.median(part))
        medians = np.asarray(medians)
        return (medians - medians.mean()) / scale
    scores = {}
    sectors = dict(phase_deg=((np.arange(128) + .5) * 360 / 128).tolist())
    for side in ("ascending", "descending"):
        before = centered_sector_errors(active, side)
        after = centered_sector_errors(proposed, side)
        # Count strict reductions in absolute error. Roundoff at a tie is immaterial.
        improved = np.abs(before) - np.abs(after) > 1e-12
        scores[side] = dict(active_deg=float(np.sqrt(np.mean(before**2))),
                            candidate_deg=float(np.sqrt(np.mean(after**2))),
                            active_peak_deg=float(np.max(np.abs(before))),
                            candidate_peak_deg=float(np.max(np.abs(after))),
                            improved_sectors=int(np.count_nonzero(improved)), total_sectors=len(before))
        sectors[side] = dict(active_deg=before.tolist(), candidate_deg=after.tolist())
    return dict(knots_counts=(proposed if device_table else proposed.astype(int)).tolist(), measured_knots=measured_knots,
                scores=scores, sector_residuals=sectors,
                improves_both=all(s["candidate_deg"] < s["active_deg"] for s in scores.values()))


def rotor_pass(legs, speed, pwm_ceiling):
    """Extract steady samples from a board-1 DS2 sweep in the qualified 0x0c coordinate frame."""
    rows = []
    for leg in legs:
        target = int(leg[-1]["native"])
        for a, b in zip(leg, leg[1:]):
            elapsed = (int(b["motor_tick"])-int(a["motor_tick"])) & 0xffffffff
            to_target = target-int(a["native"])
            if not 0 < elapsed <= 60_000 or abs(to_target) <= 3:
                continue
            rotor_delta = (int(b["rotor"])-int(a["rotor"])+2**31) % 2**32-2**31
            velocity = rotor_delta*6_000_000/(elapsed*4*345)
            if to_target*velocity <= 0 or not .4*speed <= abs(velocity) <= 1.7*speed:
                continue
            duty = int(b["applied_pwm"])
            if max(abs(int(a["applied_pwm"])), abs(duty)) >= pwm_ceiling:
                continue
            # DS2 records CH2CV minus CH0CV after the native command polarity conversion.
            rows.append(dict(motor_raw=int(b["motor_raw"]), direction=1 if velocity > 0 else -1, effort=duty))
    return rows


def rotor_map(train_passes, validation_pass, *, active_knots=None, motor_cpr=16384):
    """Compare total applied directional effort in fresh, steady-state phase bins."""
    if not math.isfinite(motor_cpr) or motor_cpr < 16:
        raise ValueError("Invalid motor resolution")
    def prepare(rows):
        values = np.asarray([[r["motor_raw"], r["applied_pwm"] if "applied_pwm" in r else r["effort"],
                              r["direction"]] for r in rows], dtype=float)
        if values.ndim != 2 or values.shape[1] != 3 or not np.all(np.isfinite(values)):
            raise ValueError("Invalid rotor map data")
        phase, _, direction = values.T
        if np.any((phase < 0) | (phase >= motor_cpr)) or np.any(~np.isin(direction, [-1, 1])):
            raise ValueError("Invalid motor phase or direction")
        bins = np.rint(phase * 16 / motor_cpr).astype(int) % 16
        cover = {s:np.bincount(bins[direction == s], minlength=16) for s in (-1,1)}
        if any(not counts.any() for counts in cover.values()):
            raise ValueError("No coverage in one motor direction")
        # Equal weight per observed phase separates direction-dependent friction from cogging.
        differences = [np.median(values[(bins==i)&(direction==1),1])-np.median(values[(bins==i)&(direction==-1),1])
                       for i in range(16) if min(cover[1][i], cover[-1][i]) >= 3]
        signed_friction = float(np.median(differences)/2) if differences else None
        return values, min(int(v.min()) for v in cover.values()), signed_friction
    train_passes = list(train_passes)
    if not train_passes or any(p is validation_pass for p in train_passes):
        raise ValueError("Use an independent motor validation pass")
    training, train_min, train_friction = prepare([r for series in train_passes for r in series])
    if train_min < 3:
        raise ValueError("Both directions need training coverage of every motor phase bin")
    phase, effort, _ = training.T
    model = CoggingTorqueCalibrationGenerator(np.column_stack((phase*0, phase*0, effort, phase*2048/motor_cpr)), posRes=128)
    knots = np.rint(np.column_stack((model.cogging[::4], model.reducedFriction[::4])))
    if not np.all(np.isfinite(knots)) or np.max(np.abs(knots)) > 127:
        raise ValueError("Candidate exceeds the signed rotor-map representation")
    held_out, validation_min, held_friction = prepare(validation_pass)
    phase, effort, direction = held_out.T
    def err(k):
        pred = _cycle(k[:,0], phase/motor_cpr) + direction * _cycle(k[:,1], phase/motor_cpr)
        return {s:float(np.sqrt(np.mean((effort[direction == s]-pred[direction == s])**2))) for s in (-1,1)}
    active = np.zeros((1,2)) if active_knots is None else np.asarray(active_knots, dtype=float)
    if active.ndim != 2 or active.shape[1] != 2 or not len(active) or not np.all(np.isfinite(active)):
        raise ValueError("Invalid active rotor map")
    old, new = err(active), err(knots)
    return dict(knots=knots.astype(int).tolist(), active_pwm_rmse=old, candidate_pwm_rmse=new,
                effort_convention="positive_motor_direction",
                signed_friction_pwm=dict(training=train_friction, validation=held_friction),
                direction_consistent=held_friction is not None and min(train_friction, held_friction)>=0,
                min_validation_samples_per_directional_bin=validation_min,
                improves_both=all(new[s] < old[s] for s in (-1,1)),
                all_validation_bins_repeated=validation_min>=3)
