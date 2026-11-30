"""Motor identification and optical encoder replay on independent device recordings."""
import math

import numpy as np

from .analysis import _unwrap
from ._servoproject import OpticalEncoderDataVectorGenerator, SystemIdentificationObject


def _blocks(rows):
    """Accept historic single-block recordings and new independently armed blocks."""
    return [rows] if rows and isinstance(rows[0], dict) else rows


def timing_evidence(repeats, clock_hz=6_000_000):
    """Summarize within-block transport and acquisition times on their respective clocks."""
    intervals, motor_ages, output_ages, reads = [], [], [], []
    missing_edges = 0
    for recorded in repeats:
        for data in recorded.values():
            for block in _blocks(data):
                previous = None
                for row in block:
                    tick = int(row["tick"])
                    if previous is not None:
                        intervals.append(((tick-int(previous["tick"])) % 2**32)*1000/clock_hz)
                        change = (int(row["pwm_seq"])-int(previous["pwm_seq"])) % 2**32
                        missing_edges += change > 1
                    motor_ages.append(((tick-int(row["motor_tick"])) % 2**32)*1000/clock_hz)
                    output_ages.append(((tick-int(row["output_tick"])) % 2**32)*1000/clock_hz)
                    if row.get("host_read_start_ns") not in (None,"") and row.get("host_read_end_ns") not in (None,""):
                        reads.append((int(row["host_read_end_ns"])-int(row["host_read_start_ns"]))/1e6)
                    previous = row
    def summarize(times):
        return dict(zip(("median","p95","max"),map(float,np.percentile(times,[50,95,100])))) if times else None
    return dict(frames=len(motor_ages),interval_ms=summarize(intervals),motor_age_ms=summarize(motor_ages),
                output_age_ms=summarize(output_ages),host_read_ms=summarize(reads),
                intervals_over_15_ms=sum(t>15 for t in intervals),edge_sequence_gaps=missing_edges)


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
    # Older DS2 firmware could answer while publishing the single-turn and
    # unwrapped motor angles. The PWM edge in that frame is independently valid.
    valid_angle = rotor % motor_cpr == field("motor_raw") if "motor_raw" in rows[0] else np.ones(len(rows),dtype=bool)
    if np.any(np.diff(now) < 0) or np.any(now-mt > clock_hz*.010) or np.any(now-edge >= word//2):
        raise ValueError("Invalid device times in motor identification")
    change = np.diff(seq) % word
    if np.any((change == 0) & ((np.diff(pwm) != 0) | (np.diff(edge) != 0))):
        raise ValueError("PWM changed without a new edge sequence")
    if np.any((np.diff(mt[valid_angle]) == 0) & (np.diff(rotor[valid_angle]) != 0)):
        raise ValueError("The motor angle changed at the same acquisition timestamp")
    breaks = np.flatnonzero((change > 1) | (np.diff(mt) > clock_hz*.015) | (np.diff(mt) < 0)) + 1
    segments, evidence = [], []
    for n, part in enumerate(np.split(np.arange(len(rows)), breaks), 1):
        info = dict(segment=n, first_row=int(part[0]), source_rows=len(part),
                    start_s=float((now[part[0]]-now[0])/clock_hz),
                    duration_s=float((now[part[-1]]-now[part[0]])/clock_hz))
        evidence.append(info)
        valid = part[valid_angle[part]]
        info["inconsistent_motor_samples"] = len(part)-len(valid)
        if len(valid)<2:
            info["excluded"]="Too few consistent motor readings."
            continue
        samples = valid[np.r_[True, np.diff(mt[valid]) > 0]]
        edges = part[np.r_[True, np.diff(seq[part]) != 0]]
        if np.any(np.diff(edge[edges]) < 0):
            raise ValueError("Reversed PWM edge time")
        if np.any(np.diff(mt[samples])>clock_hz*.015):
            info["excluded"]="A gap between consistent motor readings exceeds 15 ms."
            continue
        grid = np.arange(max(now[part[0]], mt[samples[0]]), mt[samples[-1]], clock_hz*.004)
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
        # The 4 ms grid timestamps the measured positions. The ZOH drive can switch
        # anywhere inside those intervals; retain its actual device edge for simulation.
        switches = edges[1:][np.diff(pwm[edges]) != 0]
        info["pwm_edges"] = [(float((edge[i]-grid[0])/clock_hz), int(pwm[i])) for i in switches
                             if grid[0] < edge[i] < grid[-1]]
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


def _pwm_timeline(rows, edges):
    times = rows[:,0]
    if edges is None:
        return times, rows[:,2], slice(None)
    # Include all physical transitions, including two between adjacent position samples.
    events = [(t,u) for t,u in edges if times[0]<t<times[-1]]
    change_times = np.array([t for t,_ in events])
    timeline = np.union1d(times, change_times)
    values = np.array([rows[0,2], *(u for _,u in events)])
    duty = values[np.searchsorted(change_times, timeline, side="right")]
    return timeline, duty, np.searchsorted(timeline,times)


def _held_out_velocity(rows, params, linear, edges=None, initial_velocity=0., *,
                       verified_initial_rest=False, driven_only=False):
    """Integrate the measured PWM edges. Differentiate both positions on the acquisition grid."""
    a, b, friction, emf = map(float, params[:4])
    if not all(math.isfinite(x) for x in (a,b,friction,emf)) or min(b,friction)<0:
        raise ValueError("Invalid drive polarity or friction in the identified motor")
    timeline, duty, samples = _pwm_timeline(rows,edges)
    effort = {key:float(linear.getY(key)) for key in set(duty)}
    position = np.zeros(len(timeline))
    # A zero seed is valid at measured rest. Unknown seeds have a separate
    # contraction/washout gate before this trajectory contributes to scoring.
    velocity = initial_velocity
    # A recorded stationary prelude sets the initial condition. With zero
    # applied drive, zero velocity is an equilibrium without a coast model.
    # Once a physical PWM edge drives the motor, all intervals need valid
    # damping, including zero duty after release.
    at_start_rest = verified_initial_rest and velocity == 0.
    for i, dt in enumerate(np.diff(timeline)):
        u = effort[duty[i]]
        if at_start_rest and duty[i] == 0 and u == 0:
            position[i+1] = position[i]
            continue
        if driven_only and duty[i]==0:
            raise ValueError("Power-off motion is outside the fitted driven damping range.")
        at_start_rest = False
        decay = a + emf*abs(u)
        if decay <= 0 or not math.isfinite(decay):
            raise ValueError(f"Invalid motor damping {decay:g}/s at applied PWM {duty[i]:g} during simulation.")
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
    return speeds(position[samples]), speeds(rows[:,1])


def _validation_window(rows, info, params, linear, initial_params=None, *, driven_only=False):
    simulated, measured = _held_out_velocity(rows, params, linear, info.get("pwm_edges"),
                                             verified_initial_rest=info["verified_initial_rest"],driven_only=driven_only)
    active = rows[3:-3]
    if info["verified_initial_rest"]:
        score = active[:,2] != 0
        info["initialization"] = "measured_rest"
    else:
        # The first-order plant contracts velocity differences by exp(-∫a dt).
        # Opposing Coulomb friction can only decrease that difference. Seven
        # time constants leave under 0.1% of an unknown initial difference.
        # A faster fitted response must not shorten the original unknown-state washout.
        initial = params if initial_params is None else initial_params
        timeline,duty,samples = _pwm_timeline(rows,info.get("pwm_edges"))
        gains = {u: min(p[0]+p[3]*abs(linear.getY(u)) for p in (params,initial)) for u in set(duty)}
        contraction = np.r_[0., np.cumsum([gains[u] for u in duty[:-1]] * np.diff(timeline))][samples]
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


def _fit_transient_scale(training, params, linear, *, driven_only=False):
    """Fit one time scale on the full training reversals, preserving steady-state velocity."""
    # The upstream local regression estimates damping only on constant PWM with
    # velocity already pointing along the drive. Test the transient response that
    # our unassisted held-out predictor actually has to simulate at each reversal.
    blocks = []
    for parts in training.values():
        for segments in parts:
            for rows, info in segments:
                # A centered, measured starting velocity is available to the TRAINING
                # fit. Use it once per continuous recording, never at an interior
                # reversal. Validation still starts from rest or waits out the seed.
                rest=bool(info.get("verified_initial_rest"))
                if rest:
                    blocks.append((rows, info["pwm_edges"], 0., True))
                else:
                    velocity = (rows[2,1]-rows[0,1])/(rows[2,0]-rows[0,0])
                    blocks.append((rows[1:], info["pwm_edges"], velocity, False))
    a,b,friction,emf = params[:4]
    rates = [a+emf*abs(linear.getY(level)) for level in training]
    duration = max(rows[-1,0]-rows[0,0] for rows,_,_,_ in blocks)
    dt = blocks[0][0][1,0]-blocks[0][0][0,0]
    if min(rates)<=0 or not all(math.isfinite(v) for v in rates):
        raise ValueError("Nonpositive motor damping in training")
    lower = 1/(duration*min(rates))
    upper = 1/(dt*max(rates))
    def mse(scale):
        squared = 0.
        count = 0
        p = (a*scale,b*scale,friction,emf*scale)
        for rows,edges,velocity,rest in blocks:
            predicted, measured = _held_out_velocity(rows,p,linear,edges,velocity,
                                                      verified_initial_rest=rest,driven_only=driven_only)
            error = (predicted-measured)[rows[3:-3,2]!=0]
            squared += np.dot(error,error)
            count += len(error)
        if not count:
            raise ValueError("No driven training velocities for transient identification.")
        return squared/count
    initial_error = mse(1.)
    scale, error = 1., initial_error
    if lower<upper:
        # Resolve time constants between one acquisition interval and the recording
        # length. Keep the original if the optimum is outside the observable interval.
        candidates = np.geomspace(lower,upper,21)
        scores = [mse(value) for value in candidates]
        best = int(np.argmin(scores))
        if 0<best<len(scores)-1 and scores[best]<initial_error:
            scale,error = float(candidates[best]),float(scores[best])
            # Refine inside the measured bracket. Keep the interpolation only
            # when its actual training error improves the sampled minimum.
            left,center,right=scores[best-1:best+2]
            curvature=left-2*center+right
            if curvature>0:
                fraction=(left-right)/(2*curvature)
                refined=scale*(candidates[best+1]/scale)**fraction
                loss=mse(refined)
                if loss<error:
                    scale,error=float(refined),float(loss)
    return (a*scale,b*scale,friction,emf*scale,params[4]), dict(
        time_scale=scale, training_rmse_before=math.sqrt(initial_error), training_rmse_after=math.sqrt(error))


def _passive_damping(params, linear, levels, rates, *, training_peak=0.):
    """Select a passive, increasing drive response using only the training recording."""
    a,b,friction,emf,curve=params
    if not math.isfinite(a) or not math.isfinite(emf):
        raise ValueError("The training damping estimate is not finite.")
    # The ordinary affine fit extrapolated negative viscous drag at zero drive.
    # For positive measured rates and duties the nonnegative least-squares
    # optimum then lies at a=0. Refit its slope on the entire training set.
    x=np.asarray([abs(linear.getY(level)) for level in levels],dtype=float)
    y=np.asarray(rates,dtype=float)
    if len(x)<2 or x.shape!=y.shape or not np.isfinite(x).all() or not np.isfinite(y).all() or min(x)<=0 or min(y)<=0:
        raise ValueError("A passive damping fit requires positive measured decay across the driven range.")
    slope=float(np.dot(x,y)/np.dot(x,x)) if a<0 else emf
    if training_peak>0 and slope>0 and slope*training_peak>=b:
        # In this duty band the fitted EMF term predicts that adding PWM can
        # reduce acceleration at speeds actually seen in training. The nested
        # constant-damping model has a positive incremental drive gain. Fit its
        # sole decay coefficient to all measured rates, before opening holdout.
        decay=float(np.mean(y))
        fit=dict(method="constant damping on driven training levels",training_levels=len(x),
                 training_peak_counts_s=training_peak,discarded_emf=slope,
                 positive_slope_speed_limit_counts_s=b/slope,moving_coast_qualified=False)
        return (decay,b,friction,0.,curve),fit
    if a>=0:
        return params,None
    fit=dict(method="nonnegative least squares on training decay rates",unconstrained_intercept_per_s=float(a),
             unconstrained_emf=float(emf),passive_intercept_per_s=0.,passive_emf=slope,
             training_levels=len(x),moving_coast_qualified=False)
    return (0.,b,friction,slope,curve),fit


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
    if any(not _blocks(train[k]) or not _blocks(validation[k]) for k in levels):
        raise ValueError("A motor recording block is empty")
    def acquisitions(recording):
        for data in recording.values():
            for block in _blocks(data):
                for row in block:
                    if int(row["applied_pwm"]):
                        yield (int(row["motor_tick"]),int(row["rotor"]),int(row["pwm_seq"]),int(row["pwm_tick"]))
    if not set(acquisitions(train)).isdisjoint(acquisitions(validation)):
        raise ValueError("Independent motor validation reuses driven encoder and PWM acquisitions from training.")
    def split(recordings, label):
        blocks_by_level = {}
        for level in levels:
            parts = []
            for index, source in enumerate(_blocks(recordings[level]),1):
                try:
                    # A label cannot qualify an unmeasured duty. Zero is an
                    # explicit released prelude/tail, not another driven level.
                    observed = {abs(int(row["applied_pwm"])) for row in source} - {0}
                    if level <= 0 or observed != {level}:
                        raise ValueError(f"PWM {level}, {label} block {index}: recorded applied PWM "
                                         f"{sorted(observed)} does not match its claimed level.")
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
    # Process each independent training block in a repeatable order, including
    # across a 32-bit tick wrap. Never integrate across two separate blocks.
    learned = {}
    for level in levels:
        pairs=sorted(zip(_blocks(train[level]),training[level]),key=lambda item:int(item[0][0]["motor_tick"]))
        learned[level]=[rows for _,segments in pairs for rows,_ in segments]
    all_blocks = [block for level in levels for block in learned[level]]
    model = SystemIdentificationObject(all_blocks[0], additionalData=all_blocks[1:],
                                       recordingGroups=[learned[k] for k in levels])
    initial_params = model.servoModelParameters
    linear = model.getPwmLinearizer(initial_params[4])
    training_peak=max(float(np.max(np.abs(np.gradient(rows[:,1],rows[:,0])))) for rows in all_blocks)
    initial_params, damping_fit = _passive_damping(initial_params,linear,model.pwmList,model.aList,
                                                  training_peak=training_peak)
    driven_only = damping_fit is not None and damping_fit.get("moving_coast_qualified") is False
    params, transient_fit = _fit_transient_scale(training,initial_params,linear,driven_only=driven_only)
    if damping_fit is not None:
        transient_fit["damping_fit"]=damping_fit
    a, b, friction, emf = map(float, params[:4])
    report = []
    traces = []
    for level in levels:
        speed = np.concatenate([np.gradient(block[:,1], .004) for block in learned[level]])
        signs = np.concatenate([block[:,2] for block in learned[level]])
        positive, negative = np.mean(speed[signs>0]), np.mean(speed[signs<0])
        training_peak = float(np.max(np.abs(speed)))
        validation_peak = 0.
        model_errors, baseline_errors = [], []
        for index, segments in enumerate(testing[level], 1):
            signs_scored = set()
            samples_scored = 0
            for rows, info in segments:
                active, simulated, measured = _validation_window(rows,info,params,linear,initial_params,
                                                                driven_only=driven_only)
                if not len(measured):
                    continue
                validation_peak=max(validation_peak,float(np.max(np.abs(measured))))
                signs_scored.update(np.sign(active[:,2]))
                samples_scored += len(measured)
                baseline = np.where(active[:,2] > 0, positive, negative)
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
                           sign_mean_rmse=rmse(baseline_errors),training_peak_counts_s=training_peak,
                           validation_peak_counts_s=validation_peak,
                           max_abs_speed_counts_s=max(training_peak,validation_peak)))
    curve = np.asarray(params[4], dtype=float)
    if not np.all(np.isfinite([a,b,friction,emf])) or not np.all(np.isfinite(curve)) or any(
            not np.isfinite(r["model_rmse"]+r["sign_mean_rmse"]) for r in report):
        raise ValueError("Non-finite identified model")
    local = [dict(level=int(level),decay_per_s=float(decay),input_gain=float(gain))
             for level,decay,gain in zip(model.pwmList,model.aList,model.bList)]
    return dict(continuous_a=a, continuous_b=b, friction=friction, emf=emf, curve=curve.tolist(),
                fit_method="level_balanced_friction_v1",validation_method="free_running_pwm", transient_fit=transient_fit,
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
