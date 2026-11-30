"""Unloaded, addressed MT6701/AS5600 checks before motor identification."""
import copy
import statistics
import time

import device
import measurement_profile
from calibration_motion import Cancelled, Motion


def difference(value, origin, modulus):
    return (value - origin + modulus // 2) % modulus - modulus // 2


def publish(run, key, report):
    with run.session.lock:
        run.metrics[key] = report
        # Each publication replaces the previous snapshot read by the UI.
        run.view[key] = copy.deepcopy(report)


def rest_frames(run, label, seconds, observe=None, *, reader=None):
    """Acquire paired DS2 samples with the drive released, outside an A5 lease."""
    reader = run.arm() if reader is None else reader
    if reader.read(40, 1) != b"\0":
        raise ValueError("Release torque before recording the stationary encoders")
    regs = reader.read(0, 71)
    reader.origin = int.from_bytes(regs[56:58], "little")
    frames = []
    deadline = time.monotonic() + seconds + 3.0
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
    state, reason, action, issue = "ok", "Acquisition advanced without new errors.", "", None
    if any(age >= 2**31 for age in ages) or any(difference(b, a, 2**32) < 0 for a, b in zip(ticks, ticks[1:])):
        state, reason, action, issue = "fault", "Acquisition clock restarted or disagrees with device time.", "Check sensor acquisition before motion.", "clock_restart"
    elif any(a != b for a, b in zip(errors, errors[1:])):
        state, reason, action, issue = "fault", "Acquisition error counter changed.", "Check the sensor connection and repeat.", "counter_changed"
    elif max(ages) > 60_000 or distinct < 2:
        state, reason, action, issue = "fault", "The observation includes stale encoder samples.", "Wait for a complete fresh observation while torque is released.", "stale_samples"
    elif distinct < 12 or duration < device.TICK_HZ * .28:
        state, reason, action = "inconclusive", "Too few independent stationary observations.", "Repeat with an idle serial link."
    elif span > (24 if motor else 2):
        state, reason, action = "warning", "The released shaft moved or its reading varied at rest.", "Check for vibration and magnet alignment."
    return dict(name=name, state=state, reason=reason, action=action, issue=issue, stationary_span_counts=span,
                stationary_samples=distinct, errors_delta=(errors[-1]-errors[0]) & device.MASK,
                max_age_ms=round(max(ages) * 1000 / device.TICK_HZ, 3), stationary_ms=round(duration/6000, 2))


def endpoint(rows, key):
    tick = "motor_tick" if key == "rotor" else "output_tick"
    end = rows[-1][tick]
    tail = {r[tick]:r[key] for r in rows if ((end-r[tick]) & device.MASK) <= 900000}
    if len(tail) < 3:
        raise ValueError("Endpoint has too few independent encoder acquisitions")
    values = list(tail.values())
    modulus=4096 if key=="output_raw" else 2**32
    return values[0] + statistics.median(difference(v, values[0], modulus) for v in values)


class EncoderMotion(Motion):
    """Encoder diagnostics compare sensor readings at the achieved stable pose."""

    def settled(self, rows, goal):
        last=rows[-1]
        window=[row for row in rows if (last["tick"]-row["tick"])&device.MASK <= 1_200_000]
        out=[row["native"] for row in window]
        motor=[difference(row["rotor"],window[0]["rotor"],2**32) for row in window]
        self.endpoint=dict(goal=goal,lease_native=last["native"],motor_ticks=last["rotor"],tick=last["tick"],
                           bracket_ticks=0,output_span=max(out)-min(out),motor_span=max(motor)-min(motor),
                           target_error_counts=last["native"]-goal,
                           peak_abs_pwm=max(abs(row["applied_pwm"]) for row in window))
        for axis in ("motor_tick","output_tick"):
            times=[r[axis] for r in window]
            gaps=[difference(b,a,2**32) for a,b in zip(times,times[1:])]
            if (len(set(times))<5 or min(gaps,default=0)<0 or max(gaps,default=0)>300_000 or
                    sum(gaps)<900_000):
                self.settle_failure=f"Encoder check needs 150 ms of fresh {axis.split('_')[0]} readings at arrival."
                return False
        if self.endpoint["output_span"]>2 or self.endpoint["motor_span"]>1380:
            self.settle_failure=(f"The shafts continued moving at the end of the encoder check "
                                 f"({self.endpoint['output_span']} output counts, {self.endpoint['motor_span']} motor ticks).")
            return False
        setup=getattr(self.run,"measurement_setup",None)
        profile=setup["payload"] if setup else bytes.fromhex((getattr(self.run,"active",None) or {}).get("payload_hex",""))
        ceiling=min(self.run.cap,10*profile[5]) if profile and profile[1] else self.run.cap
        duty=[r["applied_pwm"] for r in window]
        hits=sum(abs(p)>=ceiling for p in duty)
        self.endpoint.update(pwm_ceiling=ceiling,at_ceiling_samples=hits,effort_samples=len(duty),
                             signed_pwm_range=[min(duty),max(duty)])
        if self.endpoint["peak_abs_pwm"]>=ceiling:
            self.settle_failure=(f"Drive reached the effort limit at the end of the encoder check "
                                 f"({hits}/{len(duty)} samples at the {ceiling/10:g}% PWM limit, "
                                 f"applied range {min(duty)/10:+g} to {max(duty)/10:+g}%).")
            return False
        return True


def incompatible_gear_ratio(moves):
    """Use the board's existing tolerance and allow a count of uncertainty at each endpoint."""
    ratios={m["direction"]:m["ratio"] for m in moves if m.get("direction") in (-1,1)
            and isinstance(m.get("ratio"),(int,float)) and m["ratio"]>0}
    expected=345
    tolerance=.40*expected
    if len(ratios)==2 and all(abs(ratio-expected)>tolerance for ratio in ratios.values()):
        return (f"Measured ratios {ratios[1]:.1f}:1 and {ratios[-1]:.1f}:1 both fall outside the "
                "345:1 board model's 40% reversal tolerance. Check gearing and encoder coupling "
                "before motor identification.")
    for move in moves:
        travel=abs(move.get("output_counts",0))
        motor=abs(move.get("motor_counts",0))/4
        if (travel>=2 and move.get("ratio") and move["ratio"]>0 and
                (motor<(travel-2)*(expected-tolerance) or motor>(travel+2)*(expected+tolerance))):
            return (f"Measured {move['ratio']:.1f}:1 over {travel:g} output counts. The shaft travels "
                    "are inconsistent with the 345:1 board model even with one output count of "
                    "uncertainty at each end. Check gearing and encoder coupling.")
    return None


def measured_move(direction,previous,current):
    # Raw AS5600 phases share a persistent frame across independent ARM origins.
    if "output_raw" in previous[0] and "output_raw" in current[0]:
        output=difference(endpoint(current,"output_raw"),endpoint(previous,"output_raw"),4096)
    else:
        output=endpoint(current,"native")-endpoint(previous,"native")
    motor=difference(endpoint(current,"rotor"),endpoint(previous,"rotor"),2**32)
    return dict(direction=direction,output_counts=output,motor_counts=motor,
                ratio=motor/(4*output) if output else None)


def assess_moves(report, endpoints, directions=(1,-1)):
    report["moves"]=[measured_move(sign,previous,current)
                     for sign,previous,current in zip(directions,endpoints,endpoints[1:])]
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
    reason=incompatible_gear_ratio(report["moves"])
    if reason:
        report["geometry_reason"]=reason
        for sensor in report["sensors"].values():
            if sensor["state"]!="fault":
                sensor.update(state="inconclusive",reason=reason,action="Verify gearing and shaft coupling.")
    elif any(m["ratio"] is not None and abs(m["ratio"]-345) > .40*345 for m in report["moves"]):
        for sensor in report["sensors"].values():
            if sensor["state"] == "ok":
                sensor.update(state="warning", reason="Short-travel ratio differs from the 345:1 board model.",
                              action="Check the gearing, shaft coupling and reversal traces.")


def summarize(run, report):
    severity = ("fault","inconclusive","warning","ok")
    report["state"] = next(s for s in severity if any(r["state"] == s for r in report["sensors"].values()))
    report["reason"] = " · ".join(f"{s['name']}: {s['state']}" for s in report["sensors"].values())
    if report.get("geometry_reason"):
        report["reason"]=report["geometry_reason"]
    elif report.get("motion_error"):
        report["reason"]=report["motion_error"]
    elif report["state"] in ("fault","inconclusive"):
        report["reason"]=" · ".join(f"{s['name']}: {s['reason']}" for s in report["sensors"].values()
                                    if s["state"] in ("fault","inconclusive"))
    publish(run, "encoder_health", report)


def new_report(run):
    report = dict(state="running", reason="Recording both shafts with torque released.", moves=[],
                  sensors={axis:dict(name=name,state="inconclusive",reason="Awaiting samples.",action="")
                           for axis,name in (("motor","MT6701"),("output","AS5600"))})
    publish(run, "encoder_health", report)
    return report


def fresh_rest_frames(run, label, seconds):
    """Replace a stale released observation with a whole new window, without commands."""
    previous=None
    attempts=run.metrics.setdefault('released_freshness',{}).setdefault(label,[])
    for attempt in range(1,10):
        frames=rest_frames(run,label if attempt==1 else f'{label}-fresh-{attempt}',seconds)
        if not frames:
            raise ValueError('No released encoder observations.')
        if previous is not None:
            from encoder_positioning import same_release
            same_release(previous,frames)
        checks={axis:stationary(frames,axis) for axis in ('motor','output')}
        attempts.append(dict(start_tick=frames[0]['tick'],end_tick=frames[-1]['tick'],checks=checks))
        if (any(c['state']=='fault' and c.get('issue')!='stale_samples' for c in checks.values()) or
                not any(c.get('issue')=='stale_samples' for c in checks.values())):
            return frames
        if previous is None:
            from encoder_positioning import same_release
            same_release(frames[0],frames)
        previous=frames[-1]
    return frames  # The caller rejects persistent staleness using the recorded checks.


def checked_rest(run, report, label="encoder-health-rest", recovery=None):
    frames = fresh_rest_frames(run, label, .4)
    for axis in report["sensors"]:
        sensor=report["sensors"][axis]=stationary(frames,axis)
        key=axis+"_errors"
        sensor["baseline_errors"]=frames[0][key]
        if recovery and frames[0][key]!=recovery[key]:
            sensor.update(state="fault",reason="Acquisition error counter changed since the verified reference.",
                          action="Inspect the sensor connection before motion.")
        if sensor["state"]=="warning":
            sensor.update(state="inconclusive",reason="The released shaft did not establish a quiet reference.")
        sensor["rest_check"]=dict(state=sensor["state"],reason=sensor["reason"])
    summarize(run, report)
    if report["state"] in ("fault", "inconclusive"):
        raise ValueError("Cannot establish safe encoder acquisition. " + report["reason"])
    return frames


def check_magnet(run,report):
    if getattr(run.session,"devices",{}).get(run.node,{}).get("as5600_diagnostics"):
        from as5600_trial import check_field
        check_field(run,report)


def qualify_direct(run,report,frames):
    import encoder_direct
    report["baseline_errors"]={axis+"_errors":frames[-1][axis+"_errors"] for axis in report["sensors"]}
    try:
        encoder_direct.qualify(run,report,frames)
    except Cancelled:
        raise
    except (OSError,ValueError) as exc:
        report["motion_error"]=str(exc)
        for sensor in report["sensors"].values():
            if sensor["state"]=="ok":
                sensor.update(state="inconclusive",reason="The full bidirectional encoder check was incomplete.")
        summarize(run,report)
        from acquisition_recovery import AcquisitionInterrupted
        if isinstance(exc,AcquisitionInterrupted):
            raise
        raise ValueError(f"Direct encoder check stopped: {exc}") from exc
    summarize(run,report)
    if report["state"] in ("fault","inconclusive"):
        raise ValueError("Motor identification stopped. "+report["reason"])


def measure_guided(run):
    import encoder_direct
    from acquisition_experiments import repeat
    if not encoder_direct.supported(run):
        return run.measure_upstream("encoders",lambda:repeat(run,'encoders','encoder_health',lambda:measure(run)))
    return repeat(run,'encoders','encoder_health',lambda:_measure_guided_attempt(run),recover_attempt=_recover_experiment)


def _recover_experiment(run,error,label,*,expected_profile):
    from acquisition_recovery import geometry,recover
    from encoder_positioning import LABEL
    original=run.cap
    if error.context['geometry']!=geometry(run):
        # Entry positioning deliberately lowers the cap and restores it before
        # propagating an error. Reobserve its exact lower-cap lease, torque off.
        expected=geometry(run)
        expected['cap']=min(original,60)
        detail=run.metrics.get('encoder_health',{}).get('positioning',{})
        if (error.context['geometry']!=expected or not str(error.context['segment']).startswith(LABEL)
                or detail.get('pwm_ceiling')!=expected['cap']):
            raise ValueError('The interrupted encoder experiment changed its approved conditions.') from error
        run.cap=expected['cap']
    try:
        return recover(run,error,label,expected_profile=expected_profile)
    finally:
        run.cap=original


def _measure_guided_attempt(run):
    import encoder_positioning
    report=new_report(run)
    original=bytes.fromhex(run.active["payload_hex"])
    def positioning_failed(exc):
        report.setdefault("positioning",{}).update(state="failed",reason=str(exc))
        report.update(state="fault" if report.get("state")=="fault" else "inconclusive",reason=str(exc))
        publish(run,"encoder_health",report)
    try:
        with measurement_profile.using(run,original,"encoder_positioning") as setup:
            measurement_profile.stage_released(run.arm(),setup)
            frames=checked_rest(run,report)
            check_magnet(run,report)
            stopped=encoder_positioning.prepare(run,report,frames)
        if stopped is not None:
            run.check_drive_release(run.lo,run.hi)
    except (ValueError,OSError) as exc:
        if "positioning" in report:
            positioning_failed(exc)
        raise
    def check():
        try:
            current=frames if stopped is None else encoder_positioning.new_reference(run,report,stopped)
        except (ValueError,OSError) as exc:
            positioning_failed(exc)
            raise
        return qualify_direct(run,report,current)
    return run.measure_upstream("encoders",check)


def measure(run):
    from bare_sweep import verify_released_rest
    report=new_report(run)
    setup=getattr(run,"measurement_setup",None)
    recovery=None
    if setup and setup["payload"]!=setup["base"]:
        measurement_profile.stage_released(run.arm(),setup)
        recovery=run.metrics.get("post_flash_encoders",{})
        if (run.tx is None or run.tx!=run.ready_profile_tx or recovery.get("tx")!=run.tx):
            raise ValueError("Missing verified encoder recovery after staging the measurement profile.")
        report["staged_tx"]=run.tx
    frames=checked_rest(run,report,recovery=recovery)
    check_magnet(run,report)
    import encoder_direct
    if encoder_direct.supported(run):
        return qualify_direct(run,report,frames)
    amplitude = min(8,run.radius-4)
    endpoints = []
    partial = []
    goal = run.center
    errors={axis+"_errors":frames[-1][axis+"_errors"] for axis in ("motor","output")}
    report["positions"]=[]
    try:
        for i,(offset,label) in enumerate(((-amplitude,"low"),(amplitude,"high"),(-amplitude,"return"),(0,"center"))):
            run.progress("encoders",i+1,5,"Checking both encoders during bounded reversals")
            goal=run.center+offset
            segment="encoder-health-"+label
            partial=[]
            if recovery and (run.tx!=report["staged_tx"] or run.ready_profile_tx!=run.tx):
                raise ValueError("The recovered measurement profile changed during the encoder check.")
            with EncoderMotion(run,run.stream) as guard:
                guard.errors=errors
                guard.move(goal,24,segment,partial.append,settling_extension_s=.4)
            arrival=guard.endpoint
            arrival["segment"]=segment
            report["positions"].append(arrival)
            stopped=verify_released_rest(guard,arrival,segment)
            arrival.update(stopped_native=endpoint(stopped,"native"),stopped_motor=endpoint(stopped,"rotor"))
            if label!="center":
                endpoints.append(stopped)
            if label=="high" or label=="return":
                sign=1 if label=="high" else -1
                move=measured_move(sign,endpoints[-2],stopped)
                report["moves"].append(move)
                if sign*move["output_counts"]<2 or sign*move["motor_counts"]<2*1380:
                    raise ValueError(f"Insufficient signed reversal at {label}: {move['output_counts']:g} output "
                                     f"counts, {move['motor_counts']:g} motor ticks.")
                geometry=incompatible_gear_ratio(report["moves"])
                if geometry:
                    report["geometry_reason"]=geometry
                    raise ValueError(geometry)
    except Cancelled:
        raise
    except (OSError,ValueError) as exc:
        report["motion_error"]=str(exc)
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
        from acquisition_recovery import AcquisitionInterrupted
        if isinstance(exc,AcquisitionInterrupted):
            raise
        raise ValueError(f"Encoder motion check stopped: {exc}") from exc
    assess_moves(report, endpoints)
    summarize(run, report)
    if report["state"] in ("fault","inconclusive"):
        raise ValueError("Motor identification stopped. " + report["reason"])
