"""Unloaded, addressed MT6701/AS5600 checks before motor identification."""
import copy
import statistics
import time

import device
from calibration_motion import Cancelled


def difference(value, origin, modulus):
    return (value - origin + modulus // 2) % modulus - modulus // 2


def publish(run, key, report):
    with run.session.lock:
        run.metrics[key] = report
        # Each publication replaces the previous snapshot read by the UI.
        run.view[key] = copy.deepcopy(report)


def rest_frames(run, label, seconds, observe=None):
    """Acquire paired DS2 samples with the drive released, outside an A5 lease."""
    reader = run.arm()
    if reader.read(40, 1) != b"\0":
        raise ValueError("Release torque before recording the stationary encoders")
    regs = reader.read(0, 71)
    reader.origin = int.from_bytes(regs[56:58], "little")
    frames = []
    deadline = time.monotonic() + seconds + 1.0
    while time.monotonic() < deadline:
        raw = reader.read(0xA1, 70)
        values, errors = device.decode_snapshot(raw)
        if not frames:
            reader.raw_origin = values[4]
        row = reader.record(raw, label, "", 0, passive=True)
        row.update(errors)
        frames.append(row)
        if observe:
            observe(row)
        if ((values[0] - frames[0]["tick"]) & device.MASK) >= seconds * device.TICK_HZ:
            break
    if reader.read(40, 1) != b"\0":
        raise ValueError("The drive was enabled during the released measurement")
    return frames


def stationary(frames, axis):
    motor = axis == "motor"
    name = "MT6701" if motor else "AS5600"
    ticks = [row[axis + "_tick"] for row in frames]
    counts = [row["rotor" if motor else "output_raw"] for row in frames]
    deltas = [difference(value, counts[0], 2**32 if motor else 4096) for value in counts]
    ages = [(r["tick"] - tick) & device.MASK for r, tick in zip(frames, ticks)]
    errors = [r[axis + "_errors"] for r in frames]
    distinct = len(set(ticks))
    duration = (ticks[-1] - ticks[0]) & device.MASK
    span = max(deltas) - min(deltas)
    state, reason, action = "ok", "Acquisition advanced without new errors.", ""
    if max(ages) > 60_000 or distinct < 2 or any(difference(b, a, 2**32) < 0 for a, b in zip(ticks, ticks[1:])):
        state, reason, action = "fault", "Acquisition clock is stale or restarted.", "Check sensor power and I²C wiring."
    elif any(a != b for a, b in zip(errors, errors[1:])):
        state, reason, action = "fault", "Acquisition error counter changed.", "Check the sensor connection and repeat."
    elif distinct < 12 or duration < device.TICK_HZ * .28:
        state, reason, action = "inconclusive", "Too few independent stationary observations.", "Repeat with an idle serial link."
    elif span > (24 if motor else 2):
        state, reason, action = "warning", "The released shaft moved or its reading varied at rest.", "Check for vibration and magnet alignment."
    return dict(name=name, state=state, reason=reason, action=action, stationary_span_counts=span,
                stationary_samples=distinct, errors_delta=(errors[-1]-errors[0]) & device.MASK,
                max_age_ms=round(max(ages) * 1000 / device.TICK_HZ, 3), stationary_ms=round(duration/6000, 2))


def endpoint(rows, key):
    tick = "motor_tick" if key == "rotor" else "output_tick"
    end = rows[-1][tick]
    tail = {r[tick]:r[key] for r in rows if ((end-r[tick]) & device.MASK) <= 900000}
    if len(tail) < 3:
        raise ValueError("Endpoint has too few independent encoder acquisitions")
    values = list(tail.values())
    return values[0] + statistics.median(difference(v, values[0], 2**32) for v in values)


def assess_moves(report, endpoints):
    for direction, previous, current in zip((1, -1), endpoints, endpoints[1:]):
        output = endpoint(current, "native") - endpoint(previous, "native")
        rotor = difference(endpoint(current, "rotor"), endpoint(previous, "rotor"), 2**32)
        ratio = rotor/(4*output) if output else None
        report["moves"].append(dict(direction=direction,output_counts=output,motor_counts=rotor,ratio=ratio))
    for axis, name in (("motor","MT6701"), ("output","AS5600")):
        sensor = report["sensors"][axis]
        key = "motor_counts" if axis == "motor" else "output_counts"
        if any(move[key]*move["direction"] <= 0 for move in report["moves"]):
            sensor.update(state="fault", reason=f"{name} did not follow both guarded directions.",
                          action="Inspect encoder mounting and direction before motor identification.")
        elif any(abs(m[key]) < (4*345*2 if axis=="motor" else 2) for m in report["moves"]):
            sensor.update(state="inconclusive", reason="Shaft excursion was too small to resolve both directions.",
                          action="Inspect the traces and repeat with the bare shaft free.")
        elif sensor["state"] == "ok":
            sensor.update(reason="Fresh stationary samples and motion in both expected directions.")
    # These short reversals include gear clearance. Report both ratios and only
    # flag a large disagreement; this is not a tooth-count measurement.
    if any(m["ratio"] is not None and abs(m["ratio"]-345) > .40*345 for m in report["moves"]):
        for sensor in report["sensors"].values():
            if sensor["state"] == "ok":
                sensor.update(state="warning", reason="Short-travel ratio differs from the 345:1 board model.",
                              action="Check the gearing, shaft coupling and reversal traces.")


def summarize(run, report):
    severity = ("fault","inconclusive","warning","ok")
    report["state"] = next(s for s in severity if any(r["state"] == s for r in report["sensors"].values()))
    report["reason"] = " · ".join(f"{s['name']}: {s['state']}" for s in report["sensors"].values())
    publish(run, "encoder_health", report)


def measure(run):
    report = dict(state="running", reason="Recording both shafts with torque released.", moves=[],
                  sensors={axis:dict(name=name,state="inconclusive",reason="Awaiting samples.",action="")
                           for axis,name in (("motor","MT6701"),("output","AS5600"))})
    publish(run, "encoder_health", report)
    frames = rest_frames(run, "encoder-health-rest", .4)
    for axis in report["sensors"]:
        report["sensors"][axis] = stationary(frames, axis)
    summarize(run, report)
    if report["state"] in ("fault", "inconclusive"):
        raise ValueError("Cannot establish safe encoder acquisition. " + report["reason"])
    if getattr(run.session,"devices",{}).get(run.node,{}).get("as5600_diagnostics"):
        from as5600_trial import check_field
        check_field(run,report)
    amplitude = min(8,run.radius-4)
    endpoints = []
    partial = []
    goal = run.center
    try:
        with run.arm() as guard:
            for i, (delta, label) in enumerate(((-amplitude,"low"),(amplitude,"high"),(-amplitude,"return"))):
                run.progress("encoders",i+1,5,"Checking both encoders during bounded reversals")
                goal=run.center+delta
                partial=[]
                endpoints.append(guard.move(goal,24,"encoder-health-"+label,partial.append))
            guard.move(run.center,24,"encoder-health-center")
    except Cancelled:
        raise
    except (OSError,ValueError) as exc:
        for axis,sensor in report["sensors"].items():
            key = "rotor" if axis=="motor" else "native"
            threshold = 2*1380 if axis=="motor" else 2
            observed = difference(partial[-1][key],partial[0][key],2**32) if partial else 0
            commanded = goal-partial[0]["native"] if partial else 0
            progressed = abs(observed)>=threshold and observed*commanded>0
            sensor.update(state="inconclusive",reason=(
                "Moved in the expected direction before the guard stopped; the reversal check is incomplete." if progressed else
                "Motion could not be confirmed before the guard stopped."),
                action="Inspect the motion guard and both shaft traces.")
            sensor["partial_motion_counts"]=observed
        summarize(run, report)
        raise ValueError(f"Encoder motion check stopped: {exc}") from exc
    assess_moves(report, endpoints)
    summarize(run, report)
    if report["state"] == "fault":
        raise ValueError("Motor identification stopped. " + report["reason"])
