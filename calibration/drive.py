"""Motor identification and optical encoder replay on independent device recordings."""
import math

import numpy as np

from .analysis import _unwrap
from ._servoproject import OpticalEncoderDataVectorGenerator, SystemIdentificationObject


def _blocks(rows):
    """Accept historic single-block recordings and new independently armed blocks."""
    return [rows] if rows and isinstance(rows[0], dict) else rows


def pulse_evidence(repeats, clock_hz=6_000_000):
    """Measure complete same-duty plateaus bounded by observed device edges in one block."""
    report = []
    for repeat, recorded in enumerate(repeats, 1):
        for level, data in recorded.items():
            for block, rows in enumerate(_blocks(data), 1):
                edges = []
                for sample in rows:
                    edge = tuple(int(sample[k]) for k in ("pwm_seq","pwm_tick","applied_pwm"))
                    if not edges or edges[-1][0] != edge[0]:
                        edges.append(edge)
                durations = []
                start = None
                for before, after in zip(edges, edges[1:]):
                    if (after[0]-before[0]) % 2**32 != 1:
                        start = None
                        continue
                    if before[2] != after[2]:
                        if start is not None:
                            durations.append(dict(pwm=before[2],ms=((after[1]-start)%2**32)*1000/clock_hz))
                        start = after[1]
                report.append(dict(repeat=repeat,level=int(level),block=block,samples=len(rows),
                                   plateaus=durations))
    return report


def _excitation_segments(rows, *, clock_hz, ratio, motor_cpr, output_cpr):
    """Resample each observed interval independently and account for every source row."""
    def field(name):
        return np.asarray([int(r[name]) for r in rows], dtype=np.int64)
    if len(rows) < 65:
        raise ValueError("Too few samples for motor identification")
    word = 2**32
    now = _unwrap(field("tick"), word)
    mt = now - (now-field("motor_tick")) % word
    edge = now - (now-field("pwm_tick")) % word
    pwm, seq = field("applied_pwm"), field("pwm_seq")
    rotor = _unwrap(field("rotor"), word)
    if np.any(np.diff(now) < 0) or np.any(now-mt > clock_hz*.010) or np.any(now-edge >= word//2):
        raise ValueError("Invalid device times in motor identification")
    change = np.diff(seq) % word
    if np.any((change == 0) & ((np.diff(pwm) != 0) | (np.diff(edge) != 0))):
        raise ValueError("PWM changed without a new edge sequence")
    if np.any((np.diff(mt) == 0) & (np.diff(rotor) != 0)):
        raise ValueError("The motor angle changed at the same acquisition timestamp")
    breaks = np.flatnonzero((change > 1) | (np.diff(mt) > clock_hz*.015) | (np.diff(mt) < 0)) + 1
    segments, evidence = [], []
    for n, part in enumerate(np.split(np.arange(len(rows)), breaks), 1):
        info = dict(segment=n, first_row=int(part[0]), source_rows=len(part),
                    start_s=float((now[part[0]]-now[0])/clock_hz),
                    duration_s=float((now[part[-1]]-now[part[0]])/clock_hz))
        evidence.append(info)
        samples = part[np.r_[True, np.diff(mt[part]) > 0]]
        edges = part[np.r_[True, np.diff(seq[part]) != 0]]
        if np.any(np.diff(edge[edges]) < 0):
            raise ValueError("Reversed PWM edge time")
        grid = np.arange(now[part[0]], mt[samples[-1]], clock_hz*.004)
        info["grid_samples"] = len(grid)
        if len(grid) < 65:
            info["excluded"] = "Fewer than 65 contiguous samples at 4 ms."
            continue
        effort = pwm[edges][np.searchsorted(edge[edges], grid, side="right")-1]
        if min(effort) >= 0 or max(effort) <= 0:
            info["excluded"] = "Both PWM directions were not observed."
            continue
        t = (grid-grid[0])/clock_hz
        pos = np.interp(grid, mt[samples], rotor[samples]) * output_cpr/(ratio*motor_cpr)
        # An ARM/release between recordings alone does not measure initial speed.
        # Only claim rest when the same contiguous interval actually begins with
        # a sustained zero duty and a stationary MT6701 to within one code.
        first_drive = edges[np.flatnonzero(pwm[edges])[0]]
        leading_idle = samples[(mt[samples] >= now[part[0]]) & (mt[samples] < edge[first_drive])]
        verified_rest = (pwm[edges[0]] == 0 and len(leading_idle) >= 4 and
                         mt[leading_idle[-1]]-mt[leading_idle[0]] >= .012*clock_hz and
                         np.ptp(rotor[leading_idle]) <= 1)
        info["verified_initial_rest"] = bool(verified_rest)
        segments.append((np.column_stack((t, pos-pos[0], effort, t)), info))
    return segments, dict(source_rows=len(rows), duration_s=float((now[-1]-now[0])/clock_hz),segments=evidence)


def _held_out_velocity(rows, params, linear):
    """Simulate every reversal using only timed PWM. Both speeds use the same central difference."""
    a, b, friction, emf = map(float, params[:4])
    if not all(math.isfinite(x) for x in (a,b,friction,emf)) or min(b,friction)<0:
        raise ValueError("Invalid drive polarity or friction in the identified motor")
    effort = {key:float(linear.getY(key)) for key in set(rows[:,2])}
    position = np.zeros(len(rows))
    # A zero seed is valid at measured rest. Unknown seeds have a separate
    # contraction/washout gate before this trajectory contributes to scoring.
    velocity = 0.
    for i, dt in enumerate(np.diff(rows[:,0])):
        u = effort[rows[i,2]]
        decay = a + emf*abs(u)
        if decay <= 0 or not math.isfinite(decay):
            raise ValueError("Nonpositive motor damping in held-out simulation")
        displacement = 0.
        if velocity != 0.:
            equilibrium = b*(u-math.copysign(friction,velocity))/decay
            if equilibrium*velocity < 0:
                zero_time = math.log1p(-velocity/equilibrium)/decay
                if zero_time <= dt:
                    displacement = equilibrium*zero_time + velocity/decay
                    velocity = 0.
                    dt -= zero_time
        if velocity == 0.:
            force = math.copysign(max(0.,abs(u)-friction),u)
        else:
            force = u-math.copysign(friction,velocity)
        equilibrium = b*force/decay
        step = -math.expm1(-decay*dt)
        displacement += equilibrium*dt + (velocity-equilibrium)*step/decay
        velocity += (equilibrium-velocity)*step
        position[i+1] = position[i]+displacement
    dt = rows[2:,0]-rows[:-2,0]
    def speeds(x):
        return ((x[2:]-x[:-2])/dt)[2:-2]
    return speeds(position), speeds(rows[:,1])


def _validation_window(rows, info, params, linear):
    simulated, measured = _held_out_velocity(rows, params, linear)
    active = rows[3:-3]
    if info["verified_initial_rest"]:
        score = active[:,2] != 0
        info["initialization"] = "measured_rest"
    else:
        # The first-order plant contracts velocity differences by exp(-∫a dt).
        # Opposing Coulomb friction can only decrease that difference. Seven
        # time constants leave under 0.1% of an unknown initial difference.
        gains = {u: params[0]+params[3]*abs(linear.getY(u)) for u in set(rows[:,2])}
        contraction = np.r_[0., np.cumsum([gains[u] for u in rows[:-1,2]] * np.diff(rows[:,0]))]
        # The central difference uses the preceding position, which also needs
        # to be beyond the washout. No measured velocity seeds the prediction.
        score = (contraction[2:-4] >= 7.) & (active[:,2] != 0)
        info["initialization"] = "pwm_only_washout"
    info["scored_samples"] = int(np.count_nonzero(score))
    info["first_scored_s"] = float(active[score][0,0]) if np.any(score) else None
    return active[score], simulated[score], measured[score]


def validation_bands(report):
    bands = []
    for group in np.array_split(sorted(report,key=lambda r:r["level"]),3):
        model_error = sum(r["samples"]*r["model_rmse"]**2 for r in group)
        baseline_error = sum(r["samples"]*r["sign_mean_rmse"]**2 for r in group)
        ratio = math.sqrt(model_error/baseline_error) if baseline_error>0 else None
        bands.append(dict(pwm=[group[0]["level"],group[-1]["level"]],relative_rmse=ratio,
                          improves_baseline=ratio is not None and ratio<1))
    return bands


def motor_model(train, validation, *, clock_hz=6_000_000, ratio=345, motor_cpr=16384, output_cpr=4096):
    """Accept dictionaries of unsigned PWM level to device-timed runs in both directions."""
    coverage = []
    try:
        return _fit_motor_model(train,validation,coverage,clock_hz,ratio,motor_cpr,output_cpr)
    except ValueError as exc:
        exc.segment_coverage = coverage
        raise


def _fit_motor_model(train,validation,coverage,clock_hz,ratio,motor_cpr,output_cpr):
    if train is validation or set(train) != set(validation) or len(train) < 4:
        raise ValueError("Supply two independent passes at matching PWM levels")
    if not all(np.isfinite(x) and x > 0 for x in (clock_hz, motor_cpr, output_cpr)) or not np.isfinite(ratio) or ratio == 0:
        raise ValueError("Invalid encoder geometry")
    levels = sorted(train, reverse=True)
    if any(train[level] is validation[level] for level in levels):
        raise ValueError("Supply separate fit and comparison recordings")
    if any(not _blocks(train[k]) or not _blocks(validation[k]) for k in levels):
        raise ValueError("A motor recording block is empty")
    if any(a is b for k in levels for a in _blocks(train[k]) for b in _blocks(validation[k])):
        raise ValueError("Supply separate fit and comparison recording blocks")
    def split(recordings, label):
        blocks_by_level = {}
        for level in levels:
            parts = []
            for index, source in enumerate(_blocks(recordings[level]),1):
                try:
                    segments, evidence = _excitation_segments(source, clock_hz=clock_hz,ratio=ratio,
                                                             motor_cpr=motor_cpr,output_cpr=output_cpr)
                except ValueError as exc:
                    coverage.append(dict(pass_name=label,level=int(level),block=index,
                                         source_rows=len(source),excluded=str(exc)))
                    raise
                coverage.append(dict(pass_name=label,level=int(level),block=index,**evidence))
                parts.append(segments)
            blocks_by_level[level] = parts
        return blocks_by_level
    training = split(train,"training")
    testing = split(validation,"validation")
    for entry in coverage:
        if not any("excluded" not in s for s in entry["segments"]):
            raise ValueError(f"Insufficient contiguous bidirectional excitation at PWM {entry['level']}, "
                             f"{entry['pass_name']} block {entry['block']}")
    learned = {level:[rows for segments in training[level] for rows,_ in segments] for level in levels}
    all_blocks = [block for level in levels for block in learned[level]]
    model = SystemIdentificationObject(all_blocks[0], additionalData=all_blocks[1:],
                                       recordingGroups=[learned[k] for k in levels])
    params = model.servoModelParameters
    a, b, friction, emf = map(float, params[:4])
    linear = model.getPwmLinearizer(params[4])
    report = []
    traces = []
    for level in levels:
        speed = np.concatenate([np.gradient(block[:,1], .004) for block in learned[level]])
        signs = np.concatenate([block[:,2] for block in learned[level]])
        positive, negative = np.mean(speed[signs>0]), np.mean(speed[signs<0])
        max_speed = float(np.max(np.abs(speed)))
        model_errors, baseline_errors = [], []
        for index, segments in enumerate(testing[level], 1):
            signs_scored = set()
            samples_scored = 0
            for rows, info in segments:
                active, simulated, measured = _validation_window(rows,info,params,linear)
                if not len(measured):
                    continue
                signs_scored.update(np.sign(active[:,2]))
                samples_scored += len(measured)
                baseline = np.where(active[:,2] > 0, positive, negative)
                max_speed = max(max_speed,float(np.max(np.abs(measured))))
                model_errors.extend(simulated-measured)
                baseline_errors.extend(baseline-measured)
                if level in (levels[0],levels[len(levels)//2],levels[-1]):
                    traces.append(dict(level=int(level),block=index,segment=info["segment"],
                                       time_s=(info["start_s"]+active[:,0]).tolist(),
                                       applied_pwm=active[:,2].tolist(), observed=measured.tolist(),
                                       predicted=simulated.tolist()))
            if samples_scored < 32 or signs_scored != {-1,1}:
                raise ValueError(f"PWM {level}, validation block {index}: insufficient bidirectional velocity "
                                 "after initial-state qualification")
        rmse = lambda error: float(np.sqrt(np.mean(np.square(error))))
        report.append(dict(level=int(level), samples=len(model_errors), model_rmse=rmse(model_errors),
                           sign_mean_rmse=rmse(baseline_errors), max_abs_speed_counts_s=max_speed))
    curve = np.asarray(params[4], dtype=float)
    if not np.all(np.isfinite([a,b,friction,emf])) or not np.all(np.isfinite(curve)) or any(
            not np.isfinite(r["model_rmse"]+r["sign_mean_rmse"]) for r in report):
        raise ValueError("Non-finite identified model")
    local = [dict(level=int(level),decay_per_s=float(decay),input_gain=float(gain))
             for level,decay,gain in zip(model.pwmList,model.aList,model.bList)]
    return dict(continuous_a=a, continuous_b=b, friction=friction, emf=emf, curve=curve.tolist(),
                validation_method="free_running_pwm",
                qualified_pwm=[int(min(levels)),int(max(levels))], validation=report, examples=traces,
                segment_coverage=coverage,local_response=local,validation_bands=validation_bands(report),
                stable_on_levels=all(item["decay_per_s"]>0 for item in local) and
                                 all(a+emf*abs(linear.getY(k))>0 for k in levels),
                improves_every_level=all(r["model_rmse"] < r["sign_mean_rmse"] for r in report))


def optical_map(training, validation, *, constant_speed_start, active_vectors=None, seed=0):
    """Fit real simultaneous A/B and validate signal-space reconstruction on another run."""
    if training is validation:
        raise ValueError("Supply independent optical recordings")
    def readings(rows):
        data = np.asarray(rows, dtype=float)
        if (data.ndim != 2 or data.shape[1] != 3 or len(data) < 3 or
                not np.all(np.isfinite(data)) or np.any(np.diff(data[:,0]) <= 0) or np.any(np.ptp(data[:,1:],axis=0) <= 0)):
            raise ValueError("Expected device seconds and two varying optical channels")
        return data
    train, test = readings(training).copy(), readings(validation)
    if constant_speed_start < 2 or (len(train)-constant_speed_start)//4000 - constant_speed_start//4000 < 3:
        raise ValueError("Encoder generator requires a moving prelude and sufficient 4000-sample trend windows")
    generator = OpticalEncoderDataVectorGenerator(train, constVelIndex=constant_speed_start, seed=seed)
    knots = np.rint([generator.aVec, generator.bVec])
    if knots.shape != (2,2048) or not np.all(np.isfinite(knots)) or np.any((knots < 0)|(knots > 65535)):
        raise ValueError("Optical result exceeds the supported vector format")
    def evaluate(vectors):
        vectors = np.asarray(vectors, dtype=float)
        if vectors.shape != (2,2048) or not np.all(np.isfinite(vectors)):
            raise ValueError("Optical profile needs two 2048-entry vectors")
        phases, errors = [], []
        for _, a, b in test:
            phase, _ = generator.calculatePosition(a,b,vectors)
            phases.append(int(phase))
            errors.append(np.sum((np.array([a,b])-vectors[:,phase])**2))
        covered = len(np.unique(np.asarray(phases)//128))
        if covered < 16:
            raise ValueError("Optical validation requires all sixteen phase sectors")
        return float(np.sqrt(np.mean(errors)/2))
    new = evaluate(knots)
    old = None if active_vectors is None else evaluate(active_vectors)
    return dict(a=knots[0].astype(int).tolist(), b=knots[1].astype(int).tolist(),
                candidate_adc_rmse=new, active_adc_rmse=old, improves_active=None if old is None else new < old)
