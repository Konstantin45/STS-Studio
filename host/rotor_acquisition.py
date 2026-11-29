"""Bare-shaft rotor disturbance capture with the motor-position loop engaged."""
import zlib

import numpy as np

import device
import profile_transactions as profiles
from calibration.analysis import rotor_map, rotor_pass
from calibration_motion import EndpointNotSettled
from loaded_output_sweep import LoadedOutputSweep


def _port(run):
    if run.session.serial is not run.start_port or run.session.selected != run.node:
        raise OSError("Reconnect the original servo to verify the rotor capture profile")
    return run.start_port


def _settings(port, node, payload):
    dual = device.read_registers(port, node, 0xA0, 40)
    precision = device.read_registers(port, node, 0xA8, 24)
    if (len(dual) != 40 or dual[:3] != b"DF\1" or dual[9] or dual[4:9] != payload[1:6]
            or dual[36] != payload[6] or len(precision) != 24
            or precision[:4] != b"MP\1\0" or precision[4] != payload[7]):
        raise ValueError("The live controller, limits, map strength or feature flags differ from the intended profile")


def _released(run, old):
    """Check durable and live state together before and after an acquisition lease."""
    port = _port(run)
    uid, support = profiles._identity(port, run.node)
    status = profiles._status(port, run.node)
    if (uid.hex() != run.uid or not support.get("loaded_output_sweep")
            or status["generation"] != run.active["generation"] or status["crc32"] != zlib.crc32(old)
            or status["flags"] & 8 or (status["flags"] & 1 and status["stage_tx"] != run.tx)
            or device.read_registers(port, run.node, 40, 1) != b"\0"):
        raise ValueError("Rotor capture needs the original released servo, saved profile and exclusive trial ownership")
    _settings(port, run.node, old)


def _legs(run, speed, reverse, label, capture_profile, *, expected_errors=None, recenter=False):
    with run.session.lock:
        run.check()
        port = _port(run)
        if run.tx is not None:
            receipt = profiles.preview_candidate(port, run.node, run.tx)
            if receipt != dict(crc32=zlib.crc32(capture_profile), generation=run.active["generation"]):
                raise ValueError("Rotor capture preview did not match its verified profile and generation")
    with LoadedOutputSweep(run, run.stream) as guard:
        with run.session.lock:
            _settings(_port(run), run.node, capture_profile)
        # Motion samples DS2 before the first MOVE. Catch counter changes between
        # leases even if the new lease started after the bus had already recovered.
        if expected_errors is not None:
            guard.errors = expected_errors
        if recenter:
            if guard.origin != run.center:
                guard.move(run.center, speed, label, settling_extension_s=.5)
            return [], guard.errors
        amplitude = -run.amplitude if reverse else run.amplitude
        # Four nominal moves total under 8 s at the slowest condition. Allow a
        # bounded recheck of the same endpoint within the servo's 12 s hard lease.
        legs = [guard.move(run.center + delta, speed, f"{label}-{n}", settling_extension_s=.5)
                for n, delta in enumerate((amplitude, 0, -amplitude, 0), 1)]
        return legs, guard.errors


def _passes(run, sweep, ceiling, prefix="rotor"):
    passes = []
    description = "Temporary-gain rotor recording" if prefix == "rotor-trial" else "Rotor disturbance recording"
    for index, speed in enumerate((24, 32, 40, 24)):
        rows = []
        for repeat in range(2):
            step = 2 * index + repeat
            run.progress("rotor", step, 8, f"{description} {step + 1} of 8")
            label = f"{prefix}-{index + 1}" + ("-repeat" if repeat else "")
            rows.extend(rotor_pass(sweep(speed, bool(index % 2), label), speed, ceiling))
        passes.append(rows)
    return passes


def _confirm_sensor_continuity(run, endpoint):
    raw = device.read_registers(_port(run), run.node, 0xA1, 70)
    sample, errors = device.decode_snapshot(raw)
    now = sample[0]
    if (raw[:4] != b"DS\2\0" or errors != endpoint["encoder_errors"]
            or not 0 < ((now - endpoint["tick"]) & device.MASK) < (1 << 31)
            or max((now - t) & device.MASK for t in (sample[1], sample[3])) >= 12_000):
        raise ValueError("Servo time or encoder health changed before the temporary gain trial")


def _attempt(run, old, capture, record, prefix, conf, prior_failure=None):
    attempt = dict(prefix=prefix, gains=list(capture[2:5]), capture_crc32=zlib.crc32(capture), verified_segments=0)
    record["attempts"].append(attempt)
    try:
        with run.session.lock:
            run.check()
            _released(run, old)
            if prior_failure:
                _confirm_sensor_continuity(run, prior_failure)
    except Exception as exc:
        attempt.update(state="blocked_before_staging", reason=str(exc))
        raise
    record.update(capture_crc32=attempt["capture_crc32"], verified_segments=0, profile_restored=False,
                  sensor_settings_verified=False)
    try:
        if capture != old:
            with run.session.lock:
                run.check()
                run.tx = profiles.stage_candidate(_port(run), run.node, run.uid, run.active["generation"], capture)
            run.arm().wait_after_staging(run.tx)

        previous_errors = prior_failure["encoder_errors"] if prior_failure else None
        if prior_failure:
            with run.session.lock:
                _confirm_sensor_continuity(run, prior_failure)
            # An incomplete first series can leave the output at either endpoint.
            # This positioning lease has its own tag and never contributes fit data.
            _, errors = _legs(run, 24, False, prefix + "-recenter", capture, expected_errors=previous_errors, recenter=True)
            if errors is not None and errors != previous_errors:
                raise ValueError("Encoder acquisition errors changed before the trial-gain recording")
        def sweep(speed, reverse, label):
            nonlocal previous_errors
            with run.session.lock:
                _released(run, old)
            legs, errors = _legs(run, speed, reverse, label, capture, expected_errors=previous_errors)
            with run.session.lock:
                _released(run, old)
            if previous_errors is not None and errors != previous_errors:
                raise ValueError("Encoder acquisition errors changed across rotor capture leases")
            previous_errors = errors
            attempt["verified_segments"] += 1
            record["verified_segments"] = attempt["verified_segments"]
            return legs

        passes = _passes(run, sweep, record["analysis_pwm_ceiling"], prefix)
        attempt["state"] = "captured"
        return passes
    except Exception as exc:
        attempt.update(state="incomplete", reason=str(exc))
        if isinstance(exc, EndpointNotSettled) and exc.observation:
            attempt["endpoint"] = dict(exc.observation)
        raise
    finally:
        with run.session.lock:
            if run.tx is not None:
                profiles.discard_candidate(_port(run), run.node, run.tx, run.uid)
                run.tx = None
            _released(run, old)
            saved = profiles._read(_port(run), run.node)
            if any(saved[key] != run.active[key] for key in ("uid", "generation", "payload_hex")):
                raise ValueError("The committed rotor profile changed during isolated capture")
        record["profile_restored"] = attempt["profile_restored"] = True
        if not run.stop.is_set():
            if run.sensor_conf() != conf:
                raise ValueError("AS5600 configuration changed during rotor acquisition")
            record["sensor_settings_verified"] = attempt["sensor_settings_verified"] = True


def acquire(run, old):
    if (run.fixture != "bare" or old.hex() != run.active["payload_hex"] or run.tx is not None
            or run.uid != run.active["uid"]):
        raise ValueError("Rotor acquisition requires the unloaded shaft and its current saved profile")
    isolated = bool(run.active.get("loaded_output_sweep") and old[1] and old[7] & 1)
    incumbent_strength = int(old[6]) if old[1] else 0
    ceiling = min(run.cap, 10 * old[5]) if old[1] else run.cap
    record = run.metrics["rotor_acquisition"] = dict(
        method="motor_position_with_outer_bias_paused" if isolated else "ordinary_position_sweep",
        outer_bias_suspended=isolated, capture_map_percent=0 if isolated else incumbent_strength,
        incumbent_map_percent=incumbent_strength, incumbent_crc32=zlib.crc32(old),
        incumbent_generation=run.active["generation"], verified_segments=0,
        effort_source="DS2 CH2CV minus CH0CV, signed native PWM", analysis_pwm_ceiling=ceiling,
    )
    if not isolated:
        record["reason"] = ("The firmware does not advertise the isolated lease (including 0.3.0)."
                            if not run.active.get("loaded_output_sweep")
                            else "The saved profile does not enable the motor-position controller.")
        return _passes(run, run.sweep, ceiling)
    capture = bytearray(old)
    capture[6] = 0
    conf = run.sensor_conf()
    record.update(as5600_conf=conf, attempts=[])
    try:
        passes = _attempt(run, old, capture, record, "rotor", conf)
    except EndpointNotSettled as exc:
        endpoint = exc.observation
        if (not record.get("profile_restored") or not record.get("sensor_settings_verified") or not endpoint
                or endpoint.get("failure_kind") not in ("shaft_motion", "effort_saturation")):
            raise
        run.check()
        from rotor_trial_gains import select
        evidence = select(run, old)
        if evidence is None:
            record["gain_trial"] = dict(state="unavailable", reason="No matching controller comparison qualified")
            raise
        gains = evidence["gains"]
        if (len(gains) != 3 or any(type(g) is not int for g in gains)
                or not (1 <= gains[0] <= 64 and 1 <= gains[1] <= 64 and 0 <= gains[2] <= 120)
                or list(old[2:5]) == list(gains)):
            raise ValueError("Invalid or unchanged rotor acquisition trial gains")
        capture[2:5] = bytes(gains)
        record["gain_trial"] = evidence
        # Run a fresh set of eight. Any second miss or cleanup failure propagates.
        passes = _attempt(run, old, capture, record, "rotor-trial", conf, endpoint)
    record["fit_recording_prefix"] = record["attempts"][-1]["prefix"]
    return passes


def _device_effort(knots, percent, phase, direction):
    """Board-1 integer interpolation and signed half-away rounding from rotor_effort()."""
    index, fraction = np.divmod(phase, 128)
    left, right = knots[index], knots[(index + 1) % 128]
    a = left[:, 0] + direction * left[:, 1]
    b = right[:, 0] + direction * right[:, 1]
    value = ((128 - fraction) * a + fraction * b) * percent
    return np.sign(value) * ((np.abs(value) + 6400) // 12800)


def held_out(training, validation, old):
    fold = rotor_map(training, validation)
    phase = np.array([row["motor_raw"] for row in validation], dtype=np.int64)
    direction = np.array([row["direction"] for row in validation], dtype=np.int64)
    effort = np.array([row["effort"] for row in validation])
    incumbent = np.frombuffer(old[8:264], dtype=np.int8).astype(np.int64).reshape(128, 2)
    def errors(knots, strength):
        residual = _device_effort(knots, strength, phase, direction) - effort
        return {s: float(np.sqrt(np.mean(residual[direction == s] ** 2))) for s in (-1, 1)}
    previous = errors(incumbent, old[6] if old[1] else 0)
    candidate = errors(np.asarray(fold["knots"], dtype=np.int64), 100)
    fold.update(active_pwm_rmse=previous, candidate_pwm_rmse=candidate,
                improves_both=all(candidate[s] < previous[s] for s in (-1, 1)),
                effort_evaluation="Firmware interpolation, polarity and integer PWM units")
    return fold
