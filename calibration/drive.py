"""Motor identification and optical encoder replay on independent device recordings."""
import numpy as np

from .analysis import _unwrap
from ._servoproject import OpticalEncoderDataVectorGenerator, SystemIdentificationObject


def _excitation(rows, *, clock_hz, ratio, motor_cpr, output_cpr):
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
    if np.any((change == 0) & (np.diff(pwm) != 0)):
        raise ValueError("PWM changed without a new edge sequence")
    breaks = np.flatnonzero((change > 1) | (np.diff(mt) > clock_hz*.015) | (np.diff(mt) < 0)) + 1
    part = max(np.split(np.arange(len(rows)), breaks), key=len)
    samples = part[np.r_[True, np.diff(mt[part]) > 0]]
    edges = part[np.r_[True, np.diff(seq[part]) != 0]]
    grid = np.arange(now[part[0]], mt[samples[-1]], clock_hz*.004)
    if len(grid) < 65 or np.any(np.diff(edge[edges]) < 0):
        raise ValueError("Insufficient contiguous excitation or reversed PWM time")
    effort = pwm[edges][np.searchsorted(edge[edges], grid, side="right")-1]
    if min(effort) >= 0 or max(effort) <= 0 or np.unique(effort).size < 2:
        raise ValueError("Excitation requires both PWM directions")
    t = (grid-grid[0])/clock_hz
    pos = np.interp(grid, mt[samples], rotor[samples]) * output_cpr/(ratio*motor_cpr)
    return np.column_stack((t, pos-pos[0], effort, t))


def motor_model(train, validation, *, clock_hz=6_000_000, ratio=345, motor_cpr=16384, output_cpr=4096):
    """Accept dictionaries of unsigned PWM level to device-timed runs in both directions."""
    if train is validation or set(train) != set(validation) or len(train) < 4:
        raise ValueError("Supply two independent passes at matching PWM levels")
    if not all(np.isfinite(x) and x > 0 for x in (clock_hz, motor_cpr, output_cpr)) or not np.isfinite(ratio) or ratio == 0:
        raise ValueError("Invalid encoder geometry")
    def series(rows):
        return _excitation(rows, clock_hz=clock_hz, ratio=ratio, motor_cpr=motor_cpr, output_cpr=output_cpr)
    levels = sorted(train, reverse=True)
    if any(train[level] is validation[level] for level in levels):
        raise ValueError("Supply separate fit and comparison recordings")
    learned = {level:series(train[level]) for level in levels}
    model = SystemIdentificationObject(learned[levels[0]], additionalData=[learned[k] for k in levels[1:]])
    params = model.servoModelParameters
    a, b, friction, emf = map(float, params[:4])
    linear = model.getPwmLinearizer(params[4])
    report = []
    traces = []
    for level in levels:
        rows = series(validation[level])
        simulated, measured, _, _ = model.calcSimResults(rows, params)
        speed = np.gradient(learned[level][:,1], .004)
        signs = learned[level][:,2]
        baseline = np.where(rows[3:-3,2] > 0, np.mean(speed[signs>0]), np.mean(speed[signs<0]))
        rmse = lambda error: float(np.sqrt(np.mean(np.square(error))))
        report.append(dict(level=int(level), samples=len(measured), model_rmse=rmse(simulated-measured),
                           sign_mean_rmse=rmse(baseline-measured)))
        if level in (levels[0],levels[len(levels)//2],levels[-1]):
            traces.append(dict(level=int(level),time_s=rows[3:-3,0].tolist(),observed=np.asarray(measured).tolist(),
                               predicted=np.asarray(simulated).tolist()))
    curve = np.asarray(params[4], dtype=float)
    if not np.all(np.isfinite([a,b,friction,emf])) or not np.all(np.isfinite(curve)) or any(
            not np.isfinite(r["model_rmse"]+r["sign_mean_rmse"]) for r in report):
        raise ValueError("Non-finite identified model")
    return dict(continuous_a=a, continuous_b=b, friction=friction, emf=emf, curve=curve.tolist(),
                qualified_pwm=[int(min(levels)),int(max(levels))], validation=report, examples=traces,
                stable_on_levels=all(a+emf*abs(linear.getY(k))>0 for k in levels),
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
