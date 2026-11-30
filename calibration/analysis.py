"""Replay raw acquisition records and compare candidate corrections on independent passes."""
from collections import defaultdict
import math

import numpy as np

from ._servoproject import OutputEncoderCalibrationGenerator, fftFilter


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


def _independent_passes(training, validation, kind):
    """Compare physical acquisitions, including copies parsed from separate CSV files."""
    def acquisition(row):
        if kind == "output":
            return tuple(int(row[k]) for k in ("motor_tick", "output_tick")) + (
                int(row.get("rotor", row.get("motor_unwrapped"))), int(row["output_raw"]))
        if row.get("motor_tick") not in (None, ""):
            return (int(row["motor_tick"]), int(row["motor_raw"]),
                    None if row.get("rotor") in (None, "") else int(row["rotor"]))
        return None

    def values(rows):
        return sorted((float(r["motor_raw"]), float(r.get("applied_pwm", r.get("effort"))),
                       int(r["direction"])) for r in rows)

    holdout_ids = {id(r) for r in validation}
    holdout_keys = {acquisition(r) for r in validation}
    holdout_missing = None in holdout_keys
    complete = not holdout_missing
    holdout_keys.discard(None)
    for rows in training:
        keys = {acquisition(r) for r in rows}
        missing = None in keys
        complete = complete and not missing
        keys.discard(None)
        if holdout_ids.intersection(map(id, rows)) or keys & holdout_keys:
            raise ValueError(f"Independent {kind} validation reuses physical acquisitions from training.")
        # Angle/effort alone cannot identify a physical event. Refuse a duplicate
        # entire untimed recording, while describing the limit for distinct CSVs.
        if kind == "rotor" and (missing or holdout_missing) and values(rows) == values(validation):
            raise ValueError("Duplicate rotor fit and validation data lack acquisition timestamps; "
                             "independent captures require motor_tick and rotor provenance.")
    return dict(method="device_acquisitions" if complete else "available_acquisitions_and_duplicate_recordings",
                all_samples_timestamped=complete,
                limitation=None if complete else "Untimed angle/effort CSV rows cannot prove physical independence.")


def output_map(train_rows, validation_rows, *, active_knots=None, device_table=False, **geometry):
    """Quantize a candidate in native output counts, then test against the active map."""
    if train_rows is validation_rows:
        raise ValueError("Supply independent fit and validation captures")
    train_rows, validation_rows = list(train_rows), list(validation_rows)
    independence = _independent_passes([train_rows], validation_rows, "output")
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
                independence=independence,
                scores=scores, sector_residuals=sectors,
                improves_both=all(s["candidate_deg"] < s["active_deg"] for s in scores.values()))


ROTOR_PWM_TIMING = "DS2 PWM at motor acquisition"
_TICK_MASK = 0xffffffff


def motor_phase_matches(row):
    """Board 1 seeds the unwrapped position with the first unsigned MT6701 sample."""
    return int(row["rotor"]) % 16384 == int(row["motor_raw"])


def phase_pwm(previous, row):
    """Return the proven PWM at motor_tick and how it was identified on the 32-bit clock."""
    def word(value):
        n = int(value)
        if not 0 <= n <= _TICK_MASK:
            raise ValueError("Invalid DS2 clock or PWM sequence")
        return n

    if row.get("tick") in (None, ""):
        return None, "missing_clock"
    now, motor = word(row["tick"]), word(row["motor_tick"])
    age = (now - motor) & _TICK_MASK
    if age > 60_000:
        return None, "stale_phase"
    value = int(row["applied_pwm"])
    if any(row.get(k) in (None, "") for k in ("pwm_tick", "pwm_seq")):
        # Older packet-only recordings cannot establish which effort belongs to the angle.
        return None, "missing_edges"
    edge, sequence = word(row["pwm_tick"]), word(row["pwm_seq"])
    edge_age = (now - edge) & _TICK_MASK
    have_previous = previous is not None and all(previous.get(k) not in (None, "") for k in ("tick","pwm_tick","pwm_seq"))
    if have_previous:
        interval = (now - word(previous["tick"])) & _TICK_MASK
        changes = (sequence - word(previous["pwm_seq"])) & _TICK_MASK
        last = int(previous["applied_pwm"])
        if (interval >= 2**31 or changes >= 2**31
                or (changes == 0 and (edge != word(previous["pwm_tick"]) or last != value))
                or (changes > 0 and edge_age > interval) or (changes == 1 and last == value)):
            return None, "inconsistent_edges"
        if changes == 0 and age < interval:
            return value, "current"
    if edge_age >= 2**31:
        return None, "unproven_interval"
    if edge_age == age:
        # Distinct acquisitions can share a 6 MHz tick; their order is unknown.
        return None, "coincident_edge"
    if edge_age > age:
        return value, "current"
    if have_previous and changes == 1 and edge_age < interval and age <= interval:
        return last, "previous"
    return None, "unproven_interval"


def rotor_pass(legs, speed, pwm_ceiling, timing_counts=None, reference=None):
    """Extract steady samples from a board-1 DS2 sweep in the qualified 0x0c coordinate frame."""
    if reference is not None:
        if len(reference)!=len(legs):
            raise ValueError("Every rotor leg needs its own recorded planner trajectory.")
        return [row for leg,ref in zip(legs,reference) for row in
                rotor_travel_pass(leg,ref["origin"],ref["goal"],pwm_ceiling,ref["windows"],timing_counts)]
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
            if max(abs(int(a["applied_pwm"])), abs(int(b["applied_pwm"]))) >= pwm_ceiling:
                continue
            duty, timing = (phase_pwm(a,b) if motor_phase_matches(a) and motor_phase_matches(b)
                            else (None,"inconsistent_motor_phase"))
            if timing_counts is not None:
                timing_counts[timing]=timing_counts.get(timing,0)+1
            if duty is None:
                continue
            # DS2 records CH2CV minus CH0CV after the native command polarity conversion.
            rows.append(dict(motor_raw=int(b["motor_raw"]), motor_tick=int(b["motor_tick"]), rotor=int(b["rotor"]),
                             direction=1 if velocity > 0 else -1, effort=duty))
    return rows


def rotor_reference_windows(observations, origin, goal, speed):
    """Intervals during which the native planner advanced at >=40% of requested speed."""
    intervals = []
    direction = int(np.sign(goal - origin))
    if not observations or not direction:
        return intervals
    first_tick = observations[0][0]
    previous = None
    history = []
    for before, position, after in observations:
        lo, hi = (before-first_tick) & _TICK_MASK, (after-first_tick) & _TICK_MASK
        if (hi < lo or hi-lo > 60_000 or hi >= 2**31 or
                (previous is not None and (lo < previous[1] or hi-previous[1] > 900_000
                                           or direction*(position-previous[0]) < 0))):
            history = []
        previous = (position,hi)
        if (hi < lo or hi-lo > 60_000 or hi >= 2**31 or direction*(position-origin) <= 3
                or direction*(goal-position) <= 3):
            history = []
            continue
        if history and position==history[-1][2]:
            continue
        if history and (hi-history[-1][0] > 6_000_000*2.5/speed or
                        direction*(position-history[-1][2])>2):
            history = []
        # Three native counts bound the effect of position quantization. The
        # slowest possible mean uses the full read brackets and one count less.
        history.append((lo,hi,position))
        while len(history)>1 and direction*(position-history[1][2])>=3:
            history.pop(0)
        start_lo,start_hi,old = history[0]
        distance = direction*(position-old)
        slowest=(distance-1)*6_000_000
        duration=hi-start_lo
        if distance<3 or not .4*speed*duration<=slowest<=1.2*speed*duration:
            continue
        if intervals and start_hi<=intervals[-1][1]:
            intervals[-1][1]=max(intervals[-1][1],lo)
        else:
            intervals.append([start_hi,lo])
    return [[(first_tick+a)&_TICK_MASK,(first_tick+b)&_TICK_MASK] for a,b in intervals]


ROTOR_SPEED_SELECTION = "motor_velocity_target_q4_steady_turns_v2"
ROTOR_PLANNER_SELECTION = "native_planner_r67_steady_turns_v3"
ROTOR_BOUNDED_TURNS = "bounded_motor_crossings_v1"
ROTOR_PLANNER_SCHEDULE_LEGACY = "r67_only_25ms"
ROTOR_PLANNER_SCHEDULE = "r67_only_25ms_bounded_runs_v2"
ROTOR_PLANNER_BUILD = "ead7cff6a4358df6a3994c6085600332"  # 0.3.3 loads MOVE speed into the native planner.
PLANNER_VELOCITY_BUILDS = {
    "8329aef5be0d28f6b5aa5114cabdb4d3",  # 0.4.1, signed native reference velocity.
    "09e0809db937c2ba7eab79c17e28ab49",  # 0.4.2 also uses fractional native position.
    "33d124aca680155b1b8522965d856895",  # 0.4.3 serializes lease transitions and restoration.
    "a51454e528693b57426664ac25b44935",  # 0.4.4 bounds acquisition recovery and preview work.
    "69996f4fdd7df871f4e5715fcad907c6",  # 0.4.5 adds a timed published-planner snapshot.
    "6d06e282b8116a2a241d9c503cd715df",  # 0.4.6 directs Coulomb friction by the native trajectory.
    "754888ba44c59bceb83b3798b3d84a90",  # 0.4.7 freezes stationary bias inside the mapped AS code bin.
}
LOW_RATE_PLANNER_BUILDS = {
    "cab22bceb3c260b8e5d4934c8c343fee",  # 0.3.5 honors low rates during a guarded MOVE.
    "609d73f00d537925420393dfbfb55a18",  # 0.4.0 retains the same guarded planner.
    *PLANNER_VELOCITY_BUILDS,
}
ROTOR_PLANNER_BUILDS = {ROTOR_PLANNER_BUILD, "9b1ee643a52a22ffa1be4281d36d67a4", *LOW_RATE_PLANNER_BUILDS}


def _bounded_planner_reads(observations, direction, *, contiguous=False):
    """Omit broad reads only inside a short, independently bounded planner step."""
    if contiguous:
        i=0
        while i<len(observations):
            before,value,after=observations[i]
            if ((after-before)&_TICK_MASK)<=60_000:
                yield observations[i]
                i+=1
                continue
            end=i+1
            while end<len(observations) and ((observations[end][2]-observations[end][0])&_TICK_MASK)>60_000:
                end+=1
            omit=False
            if i>0 and end<len(observations):
                bracket=observations[i-1:end+1]
                first=bracket[0][0]
                offsets=[(tick-first)&_TICK_MASK for row in bracket for tick in (row[0],row[2])]
                positions=[direction*(row[1]-bracket[0][1]) for row in bracket]
                # Do not repair the broad reads or interpolate motor samples.
                # Both narrow neighbors must contain the entire ordered run,
                # within the same 150 ms / two-count bound used for one read.
                omit=(direction in (-1,1) and offsets==sorted(offsets) and offsets[-1]<=900_000
                      and offsets[1]<=60_000 and offsets[-1]-offsets[-2]<=60_000
                      and positions==sorted(positions) and 0<=positions[-1]<=2)
            if not omit:
                yield from observations[i:end]
            i=end
        return
    # Archived schedules keep their original selection, including isolated-only
    # omission, so replay still reproduces the recorded command windows exactly.
    for i,obs in enumerate(observations):
        before,value,after=obs
        if 0<i<len(observations)-1 and ((after-before)&_TICK_MASK)>60_000:
            a,left,b=observations[i-1]
            c,right,e=observations[i+1]
            # On one device epoch, both trustworthy reads together must span <=150 ms.
            # The raw intervening value must agree with their direction and step size.
            offsets=[(t-a)&_TICK_MASK for t in (b,before,after,c,e)]
            if (offsets==sorted(offsets) and offsets[-1]<=900_000 and offsets[0]<=60_000
                    and offsets[-1]-offsets[-2]<=60_000
                    and 0<=direction*(value-left)<=direction*(right-left)<=2):
                continue
        yield obs


def rotor_selected_windows(reference, leg, selection):
    origin,goal,speed=(reference[key] for key in ("origin","goal","speed"))
    if selection==ROTOR_PLANNER_SELECTION:
        observations=reference["planner_observations"]
        schedule=reference.get("planner_schedule")
        if schedule in (ROTOR_PLANNER_SCHEDULE_LEGACY,ROTOR_PLANNER_SCHEDULE):
            observations=list(_bounded_planner_reads(observations,int(np.sign(goal-origin)),
                              contiguous=schedule==ROTOR_PLANNER_SCHEDULE))
        command=rotor_reference_windows(observations,origin,goal,speed)
    elif selection==ROTOR_SPEED_SELECTION:
        command=rotor_command_windows(reference["observations"],int(np.sign(goal-origin)),speed)
    else:
        raise ValueError("Unrecognized rotor speed reference.")
    turn_method=reference.get("turn_period_method")
    if turn_method not in (None,ROTOR_BOUNDED_TURNS):
        raise ValueError("Unrecognized rotor turn-period evidence.")
    windows,turns=rotor_steady_windows(leg,origin,goal,speed,command,
                                     bounded_crossings=turn_method==ROTOR_BOUNDED_TURNS)
    return command,windows,turns


def rotor_command_windows(observations, direction, speed):
    """Bound a plateau using consecutive bracketed reads of the inner loop's velocity target."""
    if direction not in (-1,1) or not 1<=speed<=80 or not observations:
        return []
    base=observations[0][0]
    # One phase bin at the requested speed. A long reply or missed poll breaks the evidence.
    gap_limit=min(900_000,round(6_000_000*1024/(1380*speed)))
    segments=[]
    previous=None
    for before,target,after in observations:
        lo,hi=(before-base)&_TICK_MASK,(after-base)&_TICK_MASK
        if not (0<=lo<=hi<2**31 and hi-lo<=min(300_000,gap_limit) and target==direction*speed*16):
            previous=None
            continue
        if previous is None or not previous[1]<=lo or hi-previous[0]>gap_limit:
            segments.append([hi,lo])
        else:
            segments[-1][1]=lo
        previous=lo,hi
    return [[(base+a)&_TICK_MASK,(base+b)&_TICK_MASK] for a,b in segments if b>a]


def rotor_steady_windows(leg, origin, goal, speed, command, *, bounded_crossings=False):
    """Compare adjacent revolution means without censoring repeatable intra-turn speed ripple."""
    windows=[]
    turns=[]
    direction=int(np.sign(goal-origin))
    if len(leg)<3 or not direction or speed<=0 or not command:
        return windows,turns
    t=np.array([int(row["motor_tick"]) for row in leg],dtype=np.int64)
    t=(t-t[0])&_TICK_MASK
    base=int(leg[0]["motor_tick"])
    raw=np.array([int(row["rotor"]) for row in leg],dtype=np.int64)
    x=np.r_[0,np.cumsum(direction*((np.diff(raw)+2**31)%2**32-2**31))]
    native=np.array([int(row["native"]) for row in leg])
    central=(direction*(native-origin)>3)&(direction*(goal-native)>3)
    resolved=np.r_[True,(np.diff(t)>0)&(np.diff(t)<=300_000)]
    if bounded_crossings:
        # A skipped local phase bin is unusable for PWM fitting, but need not
        # erase a full-turn period whose crossing times are still bounded.
        resolved &= np.array([motor_phase_matches(row) for row in leg])
    else:
        resolved &= np.r_[True,np.abs(np.diff(x))<=1024]
    for start,end in command:
        inside=((t+base-start)&_TICK_MASK)<=((end-start)&_TICK_MASK)
        selected=np.flatnonzero(inside&central&resolved)
        for indices in np.split(selected,np.flatnonzero(np.diff(selected)>1)+1):
            if len(indices)<3:
                continue
            pos=x[indices]
            clock=t[indices]
            peak=np.maximum.accumulate(pos)
            # A full-bin backwards excursion invalidates this signed travel interval.
            if np.max(peak-pos)>1024:
                continue
            levels=np.arange(pos[0],peak[-1]+1,16384)
            if len(levels)<2:
                continue
            crossings=np.searchsorted(peak,levels)
            edges=[float(clock[0])]
            bounds=[(int(clock[0]),int(clock[0]))]
            for i,level in zip(crossings[1:],levels[1:]):
                edges.append(clock[i-1]+(level-pos[i-1])*(clock[i]-clock[i-1])/(pos[i]-pos[i-1]))
                bounds.append((int(clock[i] if pos[i]==level else clock[i-1]),int(clock[i])))
            rates=(6_000_000*16384/1380)/np.diff(edges)
            if bounded_crossings:
                lower,upper=np.array(bounds).T
                longest=upper[1:]-lower[:-1]
                shortest=lower[1:]-upper[:-1]
                slow=(6_000_000*16384/1380)/longest
                fast=np.full(len(shortest),np.inf)
                np.divide(6_000_000*16384/1380,shortest,out=fast,where=shortest>0)
                good=(slow>=.8*speed)&(fast<=1.2*speed)
                difference=np.maximum(fast[:-1]-slow[1:],fast[1:]-slow[:-1])
            else:
                good=(rates>=.8*speed)&(rates<=1.2*speed)
                difference=np.abs(np.diff(rates))
            pairs=good[:-1]&good[1:]&(difference<=.2*speed)
            kept=np.r_[False,pairs]|np.r_[pairs,False]
            for i,rate in enumerate(rates):
                span=[(base+math.ceil(edges[i]))&_TICK_MASK,(base+math.floor(edges[i+1]))&_TICK_MASK]
                turn=dict(ticks=span,mean_counts_s=float(rate),accepted=bool(kept[i]))
                if bounded_crossings:
                    span=[(base+bounds[i][1])&_TICK_MASK,(base+bounds[i+1][0])&_TICK_MASK]
                    turn.update(ticks=span,rate_bounds_counts_s=[float(slow[i]),float(fast[i]) if math.isfinite(fast[i]) else None],
                        crossing_tick_bounds=[[(base+t)&_TICK_MASK for t in bounds[n]] for n in (i,i+1)])
                turns.append(turn)
                if kept[i]:
                    windows.append(span)
    return windows,turns


def rotor_travel_pass(leg, origin, goal, pwm_ceiling, windows=None, timing_counts=None):
    """Central signed movement under timestamped PWM. Windows can further require planner evidence."""
    direction=int(np.sign(goal-origin))
    rows=[]
    for a,b in zip(leg,leg[1:]):
        mt=int(b["motor_tick"])
        elapsed=(mt-int(a["motor_tick"]))&_TICK_MASK
        if not 0<elapsed<=60_000 or not all(direction*(int(row["native"])-origin)>3 and
            direction*(goal-int(row["native"]))>3 for row in (a,b)):
            continue
        if windows is not None and not any(((mt-start)&_TICK_MASK)<=((end-start)&_TICK_MASK)<2**31 for start,end in windows):
            continue
        delta=(int(b["rotor"])-int(a["rotor"])+2**31) % 2**32-2**31
        # The map uses sixteen phase bins. A sample pair that skips an entire
        # bin cannot resolve local direction across that bin.
        if not 0<direction*delta<=16384//16 or max(abs(int(r["applied_pwm"])) for r in (a,b))>=pwm_ceiling:
            continue
        duty,timing=(phase_pwm(a,b) if motor_phase_matches(a) and motor_phase_matches(b)
                     else (None,"inconsistent_motor_phase"))
        if timing_counts is not None:
            timing_counts[timing]=timing_counts.get(timing,0)+1
        if duty is not None and abs(duty)<pwm_ceiling:
            rows.append(dict(motor_raw=int(b["motor_raw"]), motor_tick=int(b["motor_tick"]), rotor=int(b["rotor"]),
                             direction=direction,effort=duty))
    return rows


ROTOR_MIN_SAMPLES = 3


def _rotor_bins(phase, direction, motor_cpr):
    if (not math.isfinite(motor_cpr) or motor_cpr < 16 or not np.all(np.isfinite(phase))
            or np.any((phase < 0) | (phase >= motor_cpr)) or not np.all(np.isin(direction, [-1, 1]))):
        raise ValueError("Invalid motor phase, resolution or direction")
    bins = np.rint(phase * 16 / motor_cpr).astype(int) % 16
    return bins, {s:np.bincount(bins[direction == s], minlength=16) for s in (-1, 1)}


def rotor_phase_counts(rows):
    """Count the same 16 signed phase bins used by coverage and fitting."""
    _,counts=_rotor_bins(np.array([r["motor_raw"] for r in rows]),
                         np.array([r["direction"] for r in rows]),16384)
    return [counts[sign].tolist() for sign in (-1,1)]


def rotor_coverage(passes, speeds, *, motor_cpr=16384):
    """Number of accepted steady-speed measurements per phase and direction in each split."""
    if len(passes) != len(speeds) or len(passes) < 2:
        raise ValueError("Rotor coverage requires independently recorded speed conditions")
    phase_deg = [22.5*i for i in range(16)]
    def named(counts):
        return {"increasing": counts[1].tolist(), "decreasing": counts[0].tolist()}
    def deficits(counts):
        return [name + " at " + ", ".join(f"{phase_deg[i]:g}°" for i,n in enumerate(values) if n < ROTOR_MIN_SAMPLES)
                for name,values in named(counts).items() if min(values) < ROTOR_MIN_SAMPLES]
    histograms = []
    for rows in passes:
        _, c = _rotor_bins(np.array([r["motor_raw"] for r in rows], dtype=float),
                           np.array([r["direction"] for r in rows]), motor_cpr)
        histograms.append(np.stack([c[-1],c[1]]))
    pooled = np.sum(histograms, axis=0)
    folds = []
    for index,(holdout,speed) in enumerate(zip(histograms,speeds),1):
        training = pooled - holdout
        gaps = []
        for kind,counts in (("Training",training), ("Holdout",holdout)):
            short = deficits(counts)
            if short:
                gaps.append(kind + " below minimum for " + " and ".join(short))
        folds.append(dict(fold=index,speed=speed,training=named(training),holdout=named(holdout),
                          passed=not gaps,reason=". ".join(gaps)))
    failed = [str(f["fold"]) for f in folds if not f["passed"]]
    reason = ("Folds " + ", ".join(failed) + f" have fewer than {ROTOR_MIN_SAMPLES} samples per phase and direction."
              if failed else "Every training and holdout bin reached the minimum sample count.")
    pooled_gaps = deficits(pooled)
    if pooled_gaps:
        reason += " Across all recordings, coverage is insufficient for " + " and ".join(pooled_gaps) + "."
    return dict(phase_deg=phase_deg,minimum_per_bin=ROTOR_MIN_SAMPLES,pooled=named(pooled),
                folds=folds,passed=not failed,reason=reason)


def rotor_map(train_passes, validation_pass, *, active_knots=None, motor_cpr=16384):
    """Compare total applied directional effort in fresh, steady-state phase bins."""
    if not math.isfinite(motor_cpr) or motor_cpr < 16:
        raise ValueError("Invalid motor resolution")
    def prepare(rows):
        values = np.asarray([[r["motor_raw"], r["applied_pwm"] if "applied_pwm" in r else r["effort"],
                              r["direction"]] for r in rows], dtype=float)
        if values.ndim != 2 or values.shape[1] != 3 or not np.all(np.isfinite(values)):
            raise ValueError("Invalid rotor map data")
        phase, effort, direction = values.T
        bins, cover = _rotor_bins(phase, direction, motor_cpr)
        if any(not counts.any() for counts in cover.values()):
            raise ValueError("No coverage in one motor direction")
        # Each measured direction gets one vote at a phase even when its sampling density differs.
        medians = {s: np.array([np.median(effort[(bins == i) & (direction == s)])
                                if cover[s][i] >= ROTOR_MIN_SAMPLES else np.nan
                                for i in range(16)]) for s in (-1, 1)}
        cogging = (medians[1] + medians[-1]) / 2
        friction = (medians[1] - medians[-1]) / 2
        observed = friction[np.isfinite(friction)]
        signed_friction = float(np.median(observed)) if observed.size else None
        return values, min(int(v.min()) for v in cover.values()), signed_friction, cogging, friction
    train_passes = list(train_passes)
    if not train_passes or any(p is validation_pass for p in train_passes):
        raise ValueError("Use an independent motor validation pass")
    train_passes = [list(p) for p in train_passes]
    validation_pass = list(validation_pass)
    independence = _independent_passes(train_passes, validation_pass, "rotor")
    _, train_min, train_friction, cogging, friction = prepare([r for series in train_passes for r in series])
    if train_min < ROTOR_MIN_SAMPLES:
        raise ValueError("Both directions need training coverage of every motor phase bin")
    # Keep ServoProject's periodic reconstruction, harmonic cutoff and 80% friction compensation.
    centers = np.arange(16)
    wire_phase = np.arange(128) / 8
    cutoff = max(np.fft.fftfreq(len(centers)))
    knots = np.rint(np.column_stack((fftFilter(centers, cogging, cutoff, upSampleTt=wire_phase),
                                     0.8 * fftFilter(centers, friction, cutoff, upSampleTt=wire_phase))))
    if not np.all(np.isfinite(knots)) or np.max(np.abs(knots)) > 127:
        raise ValueError("Candidate exceeds the signed rotor-map representation")
    held_out, validation_min, held_friction, _, _ = prepare(validation_pass)
    phase, effort, direction = held_out.T
    def err(k):
        pred = _cycle(k[:,0], phase/motor_cpr) + direction * _cycle(k[:,1], phase/motor_cpr)
        return {s:float(np.sqrt(np.mean((effort[direction == s]-pred[direction == s])**2))) for s in (-1,1)}
    active = np.zeros((1,2)) if active_knots is None else np.asarray(active_knots, dtype=float)
    if active.ndim != 2 or active.shape[1] != 2 or not len(active) or not np.all(np.isfinite(active)):
        raise ValueError("Invalid active rotor map")
    old, new = err(active), err(knots)
    return dict(knots=knots.astype(int).tolist(), active_pwm_rmse=old, candidate_pwm_rmse=new,
                independence=independence,
                effort_convention="positive_motor_direction", estimator="directional_phase_medians_v1",
                signed_friction_pwm=dict(training=train_friction, validation=held_friction),
                direction_consistent=held_friction is not None and min(train_friction, held_friction)>=0,
                min_validation_samples_per_directional_bin=validation_min,
                improves_both=all(new[s] < old[s] for s in (-1,1)),
                all_validation_bins_repeated=validation_min>=ROTOR_MIN_SAMPLES)
