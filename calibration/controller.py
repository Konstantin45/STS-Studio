"""Calculate GD32 cascade gains from the identified motor in output counts/s and PWM."""
import math

import numpy as np

from ._servoproject import SystemIdentificationObject
from .drive import validation_bands


GAIN_NAMES = ("position_gain", "velocity_kp", "velocity_ki")


def model_operating_pwm(model):
    """Use a current operating subset without rewriting the measured model domain."""
    qualified=model["qualified_pwm"]
    operating=model.get("operating_pwm",qualified)
    if (not isinstance(qualified,(list,tuple)) or not isinstance(operating,(list,tuple))
            or len(qualified)!=2 or len(operating)!=2
            or any(type(value) is not int for value in (*qualified,*operating))
            or not 0<qualified[0]<=operating[0]<operating[1]<=qualified[1]<=1000):
        raise ValueError("The current PWM interval is not a nonempty subset of the measured motor domain.")
    return list(operating)


def _worst_pole(a, b, dt, alpha, gains, command_slope=1., velocity_slope=0.):
    """ZOH motor, sampled velocity filter and PI with integral updated before PWM."""
    kp, p, i = gains
    plant_v = math.exp(-a * dt)
    travel = -math.expm1(-a * dt) / a
    plant_b = b * travel
    position_b = b * (dt - travel) / a
    # State at the measurement edge: position, velocity, previous filter and integral.
    filtered = np.array([0, alpha, 1 - alpha, 0])
    error = np.array([-kp, 0, 0, 0]) - filtered
    integrator = np.array([0, 0, 0, 1]) + i * dt * error
    drive = command_slope*((p / 8) * error + integrator) + velocity_slope*filtered
    position = np.array([1, travel, 0, 0]) + position_b * drive
    velocity = np.array([0, plant_v, 0, 0]) + plant_b * drive
    poles = np.linalg.eigvals(np.array([position, velocity, filtered, integrator]))
    return float(np.max(np.abs(poles)))


def controller_gains(model, payload, *, motor_period_s, output_period_s, slope_factors=(1., 1.),
                     velocity_slope_bound=0.):
    """Return a reversible candidate only for a qualified operating interval."""
    original = tuple(payload[2:5])
    using_motor_position = payload[0] >= 2 and bool(payload[7] & 1)
    dt = motor_period_s if using_motor_position else output_period_s
    report = dict(state="retained", reason="", baseline_gains=dict(zip(GAIN_NAMES, original)),
                  candidate_gains=None, controller_period_s=dt, qualified_pwm=model["qualified_pwm"])

    def retain(reason):
        report["reason"] = reason
        return report

    try:
        operating=model_operating_pwm(model)
    except ValueError as exc:
        return retain(str(exc))
    report["operating_pwm"]=operating
    if payload[1] != 1:
        return retain("Gain tuning requires Dual feedback to be selected.")
    if not (motor_period_s is not None and .00035 <= motor_period_s <= .00075 and
            output_period_s is not None and .0007 <= output_period_s <= .0014):
        return retain("Device counters did not confirm the control sampling periods.")
    if not model.get("stable_on_levels") or not math.isfinite(model["continuous_b"]) or model["continuous_b"] <= 0:
        return retain("The identified plant has an unstable pole or incorrect drive polarity.")
    if model.get("validation_method") != "free_running_pwm":
        return retain("Independent PWM-only velocity predictions are required for tuning.")
    rows = sorted(model["validation"], key=lambda r:r["level"])
    if len(rows) < 4 or [rows[0]["level"], rows[-1]["level"]] != list(model["qualified_pwm"]):
        return retain("Independent motor validation does not cover the identified PWM range.")
    if any(r["samples"] < 32 or not all(math.isfinite(r[k]) and r[k] >= 0
           for k in ("model_rmse","sign_mean_rmse")) for r in rows):
        return retain("Independent motor validation contains unusable speed evidence.")
    bands = validation_bands(rows)
    report["validation_bands"] = bands
    if any(not band["improves_baseline"] for band in bands):
        return retain("The held-out model error reached or exceeded the baseline in a PWM band.")
    speed_limits = [row.get("max_abs_speed_counts_s",math.nan) for row in rows]
    if any(not math.isfinite(v) or v<=0 for v in speed_limits):
        return retain("Held-out data do not bound the speed range.")
    speed_limit=max(speed_limits)

    # Recover the same signed linearization used by the upstream motor simulator.
    linear = SystemIdentificationObject.getPwmLinearizer(model["curve"])
    low, high = operating
    if low <= 0 or high <= low or high > 1000:
        return retain("The identified duty range is invalid for this board.")
    duties = np.arange(low, high + 1)
    linear_duty = np.array([linear.getY(u) for u in duties])
    slopes = np.diff(linear_duty) * model["continuous_b"]
    damping = model["continuous_a"] + model["emf"] * np.abs(linear_duty)
    if (not np.all(np.isfinite(slopes)) or not np.all(np.isfinite(damping)) or
            np.min(slopes) <= 0 or np.min(damping) <= 0):
        return retain("The measured PWM range contains a nonpositive drive slope or damping.")
    f_min, f_max = slope_factors
    if not (0 < f_min <= f_max and math.isfinite(f_max) and
            0 <= velocity_slope_bound and math.isfinite(velocity_slope_bound)):
        return retain("The active PWM correction has no qualified incremental gain.")
    emf_fraction = abs(model["emf"])*speed_limit/model["continuous_b"]
    if not math.isfinite(emf_fraction) or emf_fraction>=1:
        return retain("Motor speed exceeds the positive PWM slope of the identified EMF model.")

    alpha = 1 - (7/8)**(dt/motor_period_s)
    def worst_pole(gains):
        return max(_worst_pole(float(decay),float(slope)*bt,dt,alpha,gains,factor,dv)
                   for decay,slope in zip((damping[:-1]+damping[1:])/2,slopes)
                   for factor in set((f_min,f_max))
                   for dv in set((-velocity_slope_bound,velocity_slope_bound))
                   for bt in set((1-emf_fraction,1+emf_fraction)))
    # An unavailable pole-placement proposal does not invalidate the installed
    # loop. Qualify it independently before trying to construct new gains; rotor
    # acquisition can retain it only when this measured model proves stability.
    baseline_pole = worst_pole(original)
    report.update(baseline_worst_discrete_pole=baseline_pole,
                  motor_period_s=motor_period_s, output_period_s=output_period_s,
                  qualified_speed_counts_s=speed_limit)

    # Match two equal discrete speed poles for the integral-update-first PI.
    # Separate position by a factor of six and keep speed below the estimator bandwidth.
    time_constant = -motor_period_s / math.log(7/8)
    a = float(np.median(damping))
    b = float(np.median(slopes)) * math.sqrt(f_min * f_max)
    omega = min(max(a, 6*original[0]), 1/(4*time_constant), 1/(10*dt))
    ad = math.exp(-a*dt)
    bd = b * -math.expm1(-a*dt) / a
    pole = math.exp(-omega*dt)
    raw = ((omega/6, 8*(ad-pole**2)/bd, (-math.expm1(-omega*dt))**2/(bd*dt))
           if bd>0 and math.isfinite(bd) and bd*dt>0 else (omega/6,math.nan,math.nan))
    finite=all(math.isfinite(v) for v in raw)
    positive=finite and min(raw)>0
    design=report["gain_design"]=dict(method="bounded_positive_projection_v1",
        unconstrained_gains={name:value if math.isfinite(value) else None for name,value in zip(GAIN_NAMES,raw)},
        requested_speed_pole_rad_s=omega,requested_speed_pole=pole,
        median_decay_per_s=a,median_input_gain=b,
        positive_repeated_poles_feasible=positive,
        minimum_speed_pole_for_positive_kp_rad_s=a/2,
        velocity_filter_bandwidth_limit_rad_s=1/(4*time_constant),
        sampling_bandwidth_limit_rad_s=1/(10*dt))
    if not positive:
        design["infeasible_reason"]=("The bandwidth-limited repeated speed poles require a nonpositive "
            "velocity P coefficient." if finite and raw[1]<=0 else
            "The requested pole placement has nonpositive or non-finite coefficients.")
    # An infeasible equal-pole P target need not make the nearest positive
    # register setting unusable. Project it onto the same integer box used for
    # all other proposals, then test the complete sampled and filtered loop.
    # Non-finite coefficients or an invalid position/integral target still do
    # not define a candidate. Do not alter the filter to imitate upstream's clamp.
    if not finite or raw[0]<=0 or raw[2]<=0:
        if math.isfinite(baseline_pole) and 0 < baseline_pole < 1:
            # The selected controller is now the installed one. Downstream gain
            # qualification still requires its normal matched physical returns.
            report.update(worst_discrete_pole=baseline_pole, selected_gains="installed")
            return retain("The desired speed poles do not define finite positive position and integral gains. "
                          "Installed gains remain stable across the measured PWM interval.")
        return retain("The desired speed poles require coefficients outside the positive-gain controller, "
                      "and installed gains do not qualify as stable in the measured PWM interval.")
    # Retain effort caps. Limit upward changes to one bounded step from the installed profile.
    candidate = tuple(max(1, min(limit, old + max(1,old//2), round(value)))
                      for value,old,limit in zip(raw,original,(64,64,120)))
    design.update(projected_gains=dict(zip(GAIN_NAMES,candidate)),
        register_bounds={name:[1,min(limit,old+max(1,old//2))]
                         for name,old,limit in zip(GAIN_NAMES,original,(64,64,120))})
    worst = worst_pole(candidate)
    design["projected_worst_discrete_pole"]=worst
    report.update(requested_speed_pole_rad_s=omega, worst_discrete_pole=worst,
                  baseline_worst_discrete_pole=baseline_pole)
    if not math.isfinite(worst) or worst >= 1:
        if math.isfinite(baseline_pole) and 0<baseline_pole<1:
            report.update(worst_discrete_pole=baseline_pole,selected_gains="installed")
            return retain("The bounded positive gain projection is unstable in the measured duty range. "
                          "Installed gains remain stable across that interval.")
        return retain("The quantized closed loop is unstable in the measured duty range.")
    # Prepare one alternative before physical comparisons: partially restore the
    # installed velocity damping, keeping position gain, integral and PWM limits fixed.
    # If the first proposal already uses the installed P, test lower velocity P.
    old_p,trial_p=original[1],candidate[1]
    intermediate=round(math.sqrt(old_p*trial_p)) if old_p!=trial_p else trial_p//2
    alternate=(candidate[0],max(1,intermediate),candidate[2])
    if alternate not in (original,candidate):
        alternate_pole=worst_pole(alternate)
        if math.isfinite(alternate_pole) and alternate_pole<1:
            report["alternate"]=dict(gains=dict(zip(GAIN_NAMES,alternate)),worst_discrete_pole=alternate_pole,
                                     varied_gain="velocity_kp")
    if candidate == original:
        return retain("The measured model selects the installed quantized gains.")
    reason=("The repeated-pole target requires nonpositive velocity P; its bounded positive gain projection "
            "is stable in the sampled model and requires matched physical returns." if not positive else
            "Model-derived gains require matched physical returns.")
    report.update(state="proposed", reason=reason,
                  candidate_gains=dict(zip(GAIN_NAMES,candidate)))
    return report
