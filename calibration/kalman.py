"""Training noise estimates, discrete Riccati solution and GD32 gain qualification."""

import math

import numpy as np


def trunc_div(n, d):
    """Signed C quotient, including the negative sub-count increments."""
    return n // d if n >= 0 else -((-n) // d)


def device_step(
    state, ticks, u, velocity16, measured, plant, gains, *, saturated=False, interval_bounds=None
):
    """GD32 Q16/Q8/Q8 update. None advances only the predictor across a missing measurement."""
    x, v, d = state
    aq, bq, low, high, vmax = plant
    kx, kv, kd = gains
    lo, hi = (u, u) if interval_bounds is None else interval_bounds
    domain = (
        (low <= lo <= hi <= high or -high <= lo <= hi <= -low)
        and abs(velocity16) <= 16 * vmax
        and not saturated
    )
    x += trunc_div(2 * v * ticks, 46875)
    predicted = x
    if measured is not None and abs(measured - x) > 65536:
        return (measured, max(-65520, min(65520, velocity16)) * 16, 0), predicted
    if domain:
        a16 = bq * u - trunc_div(aq * trunc_div(v, 16), 16) + trunc_div(d, 16)
        v += trunc_div(a16 * ticks, 375000)
    else:
        d = 0
    if measured is not None:
        innovation = measured - x
        x += trunc_div(innovation * kx, 32768)
        v += trunc_div(innovation * kv, 65536)
        if domain:
            bound = bq * high * 16
            d = max(-bound, min(bound, d + trunc_div(innovation * kd, 512)))
    return (x, max(-4095 * 256, min(4095 * 256, v)), d), predicted


def process_noise(blocks, residuals):
    # A single MT6701 position quantum in transmission-referred output counts.
    quantum = 1 / 1380
    resting = []
    for parts in blocks.values():
        for t, x, edges, duty in parts:
            start = np.searchsorted(edges, t, side="right") - 1
            index = np.flatnonzero((start >= 0) & (duty[np.maximum(start, 0)] == 0))
            for group in np.split(index, np.flatnonzero(np.diff(index) > 1) + 1):
                if (
                    len(group) >= 4
                    and t[group[-1]] - t[group[0]] >= 0.012
                    and np.ptp(x[group]) <= quantum * 1.01
                ):
                    resting.extend(x[group] - np.mean(x[group]))
    r = max(quantum**2 / 12, float(np.mean(np.square(resting))) if resting else 0.0)
    fast = []
    slow = []
    # The error of the measured acceleration consists of fast process residuals,
    # slowly varying torque/friction and differentiated position quantization.
    # Use elapsed time within each real block to estimate their separate densities.
    for part in np.unique(residuals[:, 0]):
        rows = residuals[residuals[:, 0] == part]
        slots = np.floor((rows[:, 1] - rows[0, 1]) / 0.08).astype(int)
        previous = None
        for slot in np.unique(slots):
            group = rows[slots == slot]
            if len(group) < 4:
                continue
            center = float(np.median(group[:, 2]))
            t = float(np.mean(group[:, 1]))
            fast.extend(group[:, 2] - center)
            if previous is not None and previous[0] + 1 == slot:
                slow.append((center - previous[2]) / math.sqrt(t - previous[1]))
            previous = (slot, t, center)
    if len(fast) < 32 or len(slow) < 8:
        raise ValueError("Too few independent timed intervals to estimate observer process noise.")
    robust = lambda data: float((1.4826 * np.median(abs(np.array(data) - np.median(data)))) ** 2)
    # The centered acceleration uses two >=12-ms secants. Its finite resolution
    # supplies a floor if a perfectly repeatable block reports zero empirical MAD.
    qv = max(robust(fast) * 0.012, r / 0.012**3)
    qd = max(robust(slow), r / (0.012**4 * 0.08))
    return dict(
        position_variance=r,
        acceleration_noise_density=qv,
        disturbance_noise_density=qd,
        rest_samples=len(resting),
        acceleration_samples=len(fast),
        load_increments=len(slow),
    )


def steady_gain(a, noise, h=0.0005):
    """Stationary innovation gain for x,v,d and a measured MT6701 position."""
    # Normalize by measurement noise and nominal interval for conditioning.
    r = noise["position_variance"]
    F = np.array([[1, 1, 0], [0, 1 - a * h, 1], [0, 0, 1.0]])
    acc = np.array([0.5, 1.0, 0.0])
    drift = np.array([1 / 6, 0.5, 1.0])
    Q = noise["acceleration_noise_density"] * h**3 / r * np.outer(acc, acc) + noise[
        "disturbance_noise_density"
    ] * h**5 / r * np.outer(drift, drift)
    p = np.eye(3)
    prior_gain = np.zeros(3)
    for _ in range(15000):
        pp = F @ p @ F.T + Q
        gain = pp[:, 0] / (pp[0, 0] + 1)
        p = pp - np.outer(gain, pp[0])
        p = (p + p.T) / 2
        if np.max(abs(gain - prior_gain) / (1e-13 + abs(gain))) < 1e-10:
            break
        prior_gain = gain
    else:
        raise ValueError("The discrete Kalman covariance did not converge.")
    return gain / np.array([1, h, h * h])


def quantize_gain(gain):
    scales = np.array([32768.0, 256.0, 2.0])
    encoded = np.rint(gain * scales).astype(int)
    if not all(1 <= value <= limit for value, limit in zip(encoded, (32767, 65535, 65535))):
        raise ValueError(
            "The stationary gain exceeds the device representation: "
            + ", ".join(f"{x:.4g}" for x in gain)
            + "."
        )
    kx, kv, kd = map(int, encoded)
    if kx * kv <= 6292 * kd:
        raise ValueError("The quantized Kalman gain fails the largest-interval device stability bound.")
    return dict(kx_q15=kx, kv_q8=kv, kd_q1=kd)


def stable_intervals(a, gains):
    k = np.array([gains["kx_q15"] / 32768, gains["kv_q8"] / 256, gains["kd_q1"] / 2])
    correction = np.eye(3)
    correction[:, 0] -= k
    h = np.arange(500, 9001) / 6e6
    f = np.tile(np.eye(3), (len(h), 1, 1))
    f[:, 0, 1] = h
    f[:, 1, 1] = 1 - a * h
    f[:, 1, 2] = h
    active = correction @ f
    # Outside the measured duty/speed region d is reset; the kinematic fallback
    # still corrects position and velocity on every real measurement.
    fallback = f[:, :2, :2].copy()
    fallback[:, 1, 1] = 1.0
    passive = correction[:2, :2] @ fallback
    max_radius = lambda m: float(np.max(np.abs(np.linalg.eigvals(m))))
    bounds = dict(
        ticks=[500, 9000],
        tested_intervals=len(h),
        active_radius=max_radius(active),
        kinematic_radius=max_radius(passive),
    )
    if max(bounds["active_radius"], bounds["kinematic_radius"]) >= 1:
        raise ValueError(
            "The quantized estimator has an unstable active or kinematic pole in the device interval range."
        )
    return bounds
