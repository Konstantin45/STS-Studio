"""Bare-shaft rotor disturbance capture with the motor-position loop engaged."""
import json
import math
import time
import zlib
from contextlib import contextmanager

import numpy as np

import device
import measurement_profile
import profile_transactions as profiles
from calibration.analysis import ROTOR_BOUNDED_TURNS, ROTOR_MIN_SAMPLES, ROTOR_PLANNER_BUILDS, ROTOR_PLANNER_SCHEDULE, ROTOR_PLANNER_SELECTION, ROTOR_SPEED_SELECTION, rotor_map, rotor_pass, rotor_phase_counts, rotor_selected_windows
from calibration_motion import EndpointNotSettled, POSITION_KEEPALIVE_S, PositionLeaseExpired, ReturnSampleGap
from bare_sweep import BareSweep, verify_released_rest
from drive_range import delta, start_noise_limit
from guided_calibration import record_recovery
from released_condition import stationary_window
from acquisition_recovery import AcquisitionInterrupted, recover

SWEEP_SPEEDS = (24, 32, 40, 24)
REFERENCE_SPEEDS = (6, 8, 10, 6)
END_MARGIN = 6
MAX_RECOVERIES_PER_SERIES = 6
MAX_RETRIES_PER_MOVE = 2


def automatic_paths(native_limits):
    # Allow five complete central motor turns plus the 3-count excluded region
    # at each end. A slow MOVE must also fit with worst-case released offset.
    desired=math.ceil(5*16384/1380)+8
    available=(native_limits[1]-native_limits[0])//2-END_MARGIN
    return [min(desired,available,math.floor((11-1.5)*speed)-1-END_MARGIN) for speed in REFERENCE_SPEEDS]

def supports_prior_measurement(run):
    """An identified motor-position build can collect rotor data before final gain selection."""
    old=bytes.fromhex(run.active["payload_hex"])
    identity=run.metrics.get("rotor_firmware_identity",{})
    return bool(run.fixture=="bare" and run.active.get("loaded_output_sweep") and old[1]==1 and old[7]&1
                and identity.get("build_id") in ROTOR_PLANNER_BUILDS and identity.get("uid")==run.uid
                and identity.get("id")==run.node and identity.get("run_id")==run.id
                and [identity.get(k) for k in ("board","motor","output","timed","clock")]==[1,1,2,2,device.TICK_HZ])


def measurement_gains(run, capture, record):
    """Stage only the bounded gains calculated for this isolated motor and its live sample periods."""
    model=getattr(run,"drive_model",None)
    if not model or model.get("qualified_for_control") is not True or model.get("status")!="fitted":
        raise ValueError("Rotor measurement requires the independently verified motor model for this servo.")
    from calibration.controller import GAIN_NAMES, model_operating_pwm
    periods=run.sample_periods()
    tuning=run.tune_candidate(capture,periods=periods)
    proposed=tuning.get("candidate_gains") if tuning.get("state")=="proposed" else None
    pole=tuning.get("worst_discrete_pole" if proposed else "baseline_worst_discrete_pole")
    if not isinstance(pole,(int,float)) or not 0<pole<1:
        raise ValueError("The measured motor model did not qualify a stable motor-only acquisition controller. "+tuning["reason"])
    if proposed:
        gains=[proposed[k] for k in GAIN_NAMES]
        if not all(type(v) is int and 1<=v<=cap for v,cap in zip(gains,(64,64,120))):
            raise ValueError("The motor-only acquisition gains exceed the qualified controller ranges.")
        capture[2:5]=bytes(gains)
    source=run.metrics.get("prerequisite_source",{})
    record.update(gain_source=("Held-out motor model, temporary acquisition settings" if proposed else
                               "Installed gains verified against the held-out motor model"),
                  gain_reason=tuning.get("reason",""),
                  model_source_run=source.get("model_run_id") or source.get("run_id") or
                                   run.metrics.get("resumed_drive",{}).get("source_run") or run.id,
                  motor_period_s=periods[0],output_period_s=periods[1],model_pwm=model["qualified_pwm"],
                  model_operating_pwm=model_operating_pwm(model),
                  acquisition_pole=pole,acquisition_gains=list(capture[2:5]))


class RotorMonitoringGap(ValueError):
    def __init__(self,previous,current,gap,*,window_issue=None):
        super().__init__(window_issue or f"Rotor drive monitoring lost PWM coverage for {gap/6000:.3f} ms. "
                         "Low-effort samples allow at most 45 ms; longer intervals require fully observed PWM history and at most 90 ms.")
        self.current=current
        self.proof=dict(previous_tick=previous["tick"],current_tick=current["tick"],gap_ms=gap/6000)
        if window_issue:
            self.proof["window_issue"]=window_issue
        if previous.get("host_read_end_ns") and current.get("host_read_start_ns") and current.get("host_read_end_ns"):
            self.proof.update(before_request_ms=(current["host_read_start_ns"]-previous["host_read_end_ns"])/1e6,
                              read_ms=(current["host_read_end_ns"]-current["host_read_start_ns"])/1e6)


class SweepDriveWatch:
    """Guard a temporary measurement controller while moving with its real PWM ceiling."""
    def __init__(self,limit,proof):
        from controller_evidence import EFFORT_SAMPLE_POLICY
        self.limit=limit
        self.proof=proof
        self.rows=[]
        self.last_check=None
        self.proof.update(checked_windows=0,limit_pwm=limit,sample_policy=EFFORT_SAMPLE_POLICY)

    def observe(self,row):
        from controller_evidence import effort_interval, terminal_effort
        tick=row["tick"]
        if abs(row["applied_pwm"])>self.limit:
            raise ValueError("Motor-only rotor measurement exceeded the verified PWM limit.")
        if self.rows:
            gap=(tick-self.rows[-1]["tick"])&device.MASK
            if not 0<gap<1<<31:
                raise ValueError("Rotor drive monitoring lost monotonic device time.")
            if gap>180_000:
                previous=self.rows[-1]
                kind=effort_interval(previous,row,self.limit)
                if kind=="missing":
                    exc=RotorMonitoringGap(previous,row,gap)
                    self.proof["gap"]=exc.proof
                    raise exc
                category="sampled_jitter" if kind=="sampled_jitter" else "resolved"
                self.proof[category+"_intervals"]=self.proof.get(category+"_intervals",0)+1
                key="max_"+category+"_interval_ms"
                self.proof[key]=max(self.proof.get(key,0),gap/6000)
            else:
                effort_interval(self.rows[-1],row,self.limit)
        self.rows.append(row)
        # Keep the genuine acquisition bracketing the beginning of the 200 ms
        # monitor. Sparse but monotone delivery must still trigger a coverage check.
        while len(self.rows)>1 and ((tick-self.rows[1]["tick"])&device.MASK)>=1_200_000:
            self.rows.pop(0)
        if ((tick-self.rows[0]["tick"])&device.MASK)<1_200_000:
            return
        if self.last_check is not None and ((tick-self.last_check)&device.MASK)<600_000:
            return
        try:
            effort=terminal_effort(self.rows,self.limit,row["native"])
        except ReturnSampleGap as exc:
            previous=self.rows[-2]
            incomplete=RotorMonitoringGap(previous,row,(tick-previous["tick"])&device.MASK,window_issue=str(exc))
            self.proof["gap"]=incomplete.proof
            raise incomplete from exc
        self.last_check=tick
        self.proof["checked_windows"]+=1
        if effort["state"]=="hunting" or all(2*w["at_limit"]>=w["samples"] for w in effort["windows"]):
            self.proof.update(failed_tick=tick,windows=effort["windows"])
            raise ValueError("Motor-only rotor measurement stopped after sustained high PWM reversals or clipping across two 100 ms windows.")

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
    limits=device.read_registers(port,run.node,16,14)
    runtime=device.read_registers(port,run.node,48,2)
    if len(limits)!=14 or len(runtime)!=2:
        raise ValueError("Rotor capture needs the native current and drive ceilings.")
    limits=dict(native_max_pwm=int.from_bytes(limits[:2],"little"),native_current_limit=int.from_bytes(limits[12:],"little"),
                released_pwm_limit=int.from_bytes(runtime,"little"),lease_pwm_limit=run.cap,profile_pwm_limit=10*old[5])
    record=run.metrics["rotor_acquisition"]
    if record.setdefault("protection_limits",limits)!=limits:
        raise ValueError("The native current or drive limits changed during rotor recording.")


def _referenced_move(run, guard, goal, speed, label, reference):
    observations=reference["observations"]
    planner=reference["planner_observations"]=[]
    planner_only=run.metrics["rotor_acquisition"]["sample_selection"]==ROTOR_PLANNER_SELECTION
    if planner_only:
        reference["planner_schedule"]=ROTOR_PLANNER_SCHEDULE
        reference["turn_period_method"]=ROTOR_BOUNDED_TURNS
    watch=None
    acquisition=run.metrics["rotor_acquisition"]
    if acquisition.get("motor_only_qualification"):
        reference["drive_watch"]={}
        watch=SweepDriveWatch(acquisition["analysis_pwm_ceiling"],reference["drive_watch"])
        def endpoint_effort(row):
            # The endpoint already reads a separately timed DS2 inside its bracket.
            # It is drive evidence; the measured trajectory for fitting stays unchanged.
            reference["drive_watch"].setdefault("endpoint_snapshots",[]).append(row)
            watch.observe(row)
        guard.observe_endpoint_effort=endpoint_effort
    pending=None
    last=None
    last_planner=None
    origin=None
    def observe(row):
        nonlocal pending,last,last_planner,origin
        tick=row["tick"]
        if watch is not None and origin is not None:
            watch.observe(row)
        if origin is None:
            origin=row["native"]
            reference["origin"]=origin
            start=reference.get("recapture_start")
            if start is not None and not start[0]<=origin<=start[1]:
                raise ValueError("The measured start of the repeated rotor leg left its verified starting area.")
            # The first observation precedes MOVE. Account for one count of
            # coordinate rounding and the full 1.5 s endpoint settling budget.
            if (abs(goal-origin)+1)/speed+1.5>11:
                raise ValueError(f"Rotor leg from {origin} to {goal} at {speed} counts/s "
                                 "does not fit the 12 s motion lease.")
            if planner_only:
                return  # This DS2 precedes MOVE and cannot bracket a moving trajectory.
        if reference.get("positioning_only"):
            # The guarded endpoint reads R67 directly. A positioning leg
            # contributes no trajectory references or samples to the rotor fit.
            return
        if pending is not None:
            destination,before,value=pending
            destination.append([before,value,tick])
            pending=None
        if planner_only:
            # Four observations per count at the fastest qualified speed (10/s).
            # Guard reads already verify controller health at both ends of the lease.
            if last_planner is not None and ((tick-last_planner)&device.MASK)<150_000:
                return
            if time.monotonic()-guard.last_renewal>=POSITION_KEEPALIVE_S:
                return
        elif last is None or ((tick-last)&device.MASK)>=300_000:
            dual=guard.read(0xa0,32)
            if len(dual)!=32 or dual[:3]!=b"DF\1" or dual[4]!=1 or dual[9]:
                raise ValueError("The inner controller did not report a healthy Dual feedback speed target.")
            target=int.from_bytes(dual[16:20],"little",signed=True) if dual[11] else None
            pending=(observations,tick,target)
            last=tick
            return
        elif ((last_planner is not None and ((tick-last_planner)&device.MASK)<600_000)
              or ((tick-last)&device.MASK)>=210_000 or time.monotonic()-guard.last_renewal>=.060):
            return
        data=guard.read(67,2)
        if len(data)!=2 or int.from_bytes(data,"little")>4095:
            raise ValueError("Invalid native trajectory position at register 67.")
        pending=(planner,tick,int.from_bytes(data,"little"))
        last_planner=tick
    rows=guard.move(goal,speed,label,observe=observe,settling_extension_s=.5)
    if origin is None:
        raise ValueError("The rotor recording has no initial shaft observation.")
    if watch is not None and not watch.proof["checked_windows"]:
        raise ValueError("The rotor leg did not cover a complete motor-drive observation window.")
    return rows


def _store_reference(run,leg,reference):
    run.metrics["rotor_acquisition"]["reference"][leg]=reference
    with (run.directory/"rotor-reference.jsonl").open("a",encoding="utf8") as stream:
        stream.write(json.dumps(dict(label=leg,**reference))+"\n")


def planner_rate_evidence(reference):
    """Bound the central trajectory rate using the servo clock and one count of quantization."""
    origin,goal=reference["origin"],reference["goal"]
    direction=1 if goal>origin else -1
    central=[]
    for before,position,after in reference["planner_observations"]:
        if min(direction*(position-origin),direction*(goal-position))<=3:
            continue
        if central:
            previous=central[-1]
            if ((before-previous[2])&device.MASK)>=2**31 or direction*(position-previous[1])<0:
                return None
            if position==previous[1]:
                continue
        if ((after-before)&device.MASK)>=2**31:
            return None
        central.append((before,position,after))
    if len(central)<4:
        return None
    first,last=central[0],central[-1]
    distance=direction*(last[1]-first[1])
    ticks=(last[2]-first[0])&device.MASK
    if distance<8 or not 0<ticks<2**31:
        return None
    return dict(distance_counts=distance,samples=len(central),elapsed_ms=ticks/6000,
                minimum_counts_s=(distance-1)*device.TICK_HZ/ticks)


@contextmanager
def _archive_partial(run,leg,reference):
    try:
        yield
    except Exception as exc:
        if reference is not None and "origin" in reference:
            # The inner motion context has already handled STOP and its readback.
            reference.update(state="incomplete",error=str(exc),windows=[],turns=[])
            _store_reference(run,leg,reference)
        raise


def _stop_after_gap(guard,leg,exc):
    guard.check_stop_owner=True
    status=guard.read(0xA5,33)
    if (len(status)!=33 or status[:4]!=b"SM\1\0" or int.from_bytes(status[4:8],"little")!=guard.token
            or int.from_bytes(status[8:10],"little")!=guard.seq or status[10:12]!=b"\2\0" or status[32]!=1):
        raise ValueError("The rotor observation gap ended without a healthy active lease of the same owner.") from exc
    guard.release()
    row=exc.current
    endpoint=dict(tick=row["tick"],bracket_ticks=0,lease_native=row["native"],motor_ticks=row["rotor"])
    tail=verify_released_rest(guard,endpoint,leg,stage="rotor")
    # The next lease uses a new native anchor. Require both the stopped
    # lease's coordinates and the persistent output zero to fit its start area.
    positions=[r["native"] for r in tail]+[(r["output_raw"]-guard.run.output_zero)%4096 for r in tail]
    exc.proof.update(released_stop=endpoint["released_stop"],encoder_errors=dict(guard.errors),
                     released_counts=[min(positions),max(positions)],released_tick=tail[-1]["tick"])


def _rest_after_expiry(guard,leg,exc):
    """Discard an expired MOVE and establish a new released pose, never an arrival."""
    event=getattr(exc,"event",None) or {}
    proof=exc.proof=dict(kind="position_lease_expired",expiry=event)
    run=guard.run
    guard.check_stop_owner=True
    if (event.get("deadline_kind")!="command" or event.get("operation") not in ("command 4","position end")
            or (event.get("token"),event.get("expected_token"),event.get("expected_sequence"))!=
               (guard.token,guard.token,guard.seq)
            or (event.get("state"),event.get("reason"))!=(4,2)
            or (event.get("result"),event.get("sequence")) not in ((4,guard.seq-1),(0,guard.seq))
            or (event.get("origin"),event.get("raw_origin"))!=(guard.origin,guard.raw_origin)
            or (event.get("low"),event.get("high"))!=(run.lo,run.hi)):
        raise ValueError("Rotor recovery requires the original position lease's verified command deadline.") from exc
    def stopped(status,*,released=False):
        return (len(status) in (32,33) and status[:3]==b"SM\1" and status[3] in ((0,) if released else (0,4))
                and int.from_bytes(status[4:8],"little")==guard.token
                and int.from_bytes(status[8:10],"little")==event["sequence"]
                and status[10:12]==b"\4\2" and int.from_bytes(status[24:28],"little")==event["stop_tick"]
                and (len(status)==32 or status[32]==0))
    status=guard.read(0xA5,33)
    if len(status)!=33 or not stopped(status):
        raise ValueError("The expired rotor lease changed owner, sequence or stop reason before release.") from exc
    # A rejected keepalive did not advance the device sequence. STOP preserves
    # that sequence and the original expiry time; it cannot prove a fresh arrival.
    guard.seq=event["sequence"]
    errors=dict(guard.errors or {})
    if set(errors)!={"motor_errors","output_errors"}:
        raise ValueError("The expired rotor leg has no verified encoder error baseline.") from exc
    guard.release()
    if not stopped(guard.release_receipt or b"",released=True):
        raise ValueError("The original expired rotor lease was not confirmed released.") from exc
    proof["release_status_hex"]=guard.release_receipt.hex()
    # The new passive reader shares samples.csv. Preserve chronology after
    # torque-off, before starting its independent rest window.
    guard.flush_samples()
    rows,positions=stationary_window(run,leg+"-expired",proof,start_noise_limit(run.metrics))
    positions.extend(guard.origin+(r["output_raw"]-guard.raw_origin+2048)%4096-2048 for r in rows)
    if (any(any(r.get(k)!=v for k,v in errors.items()) for r in rows)
            or any(delta(r[k],event["stop_tick"])<=0 for r in rows for k in ("tick","motor_tick","output_tick"))
            or not run.lo<=min(positions)<=max(positions)<=run.hi):
        raise ValueError("The new released rotor pose has changed encoder errors, stale clocks or out-of-range travel.") from exc
    after=guard.read(0xA5,33)
    if (len(after)!=33 or not stopped(after,released=True) or delta(int.from_bytes(after[12:16],"little"),rows[-1]["tick"])<=0
            or guard.read(40,1)!=b"\0"):
        raise ValueError("Rotor lease ownership or torque changed during the released recovery window.") from exc
    quiet=proof["rest_windows"][-1]
    proof.update(released_stop=dict(stop_tick=event["stop_tick"],reacquired_after_expiry=True,
                     first_observed_tick=rows[0]["tick"],window_ms=min(quiet["motor_ms"],quiet["output_ms"])),
                 encoder_errors=errors,released_counts=[min(positions),max(positions)],released_tick=rows[-1]["tick"])


def _legs(run, speed, reverse, label, capture_profile, *, expected_errors=None, leg_index=None,
          retry_start=None, reposition=None, recapture_number=1):
    with run.session.lock:
        run.check()
        port = _port(run)
        if run.tx is not None and not getattr(run,"pending_stage_start",None):
            receipt = profiles.preview_candidate(port, run.node, run.tx)
            if receipt != dict(crc32=zlib.crc32(capture_profile), generation=run.active["generation"]):
                raise ValueError("Rotor capture preview did not match its verified profile and generation")
    leg=label
    if reposition is not None:
        reference=dict(goal=reposition,speed=speed,observations=[],positioning_only=True)
    else:
        amplitude = -run.amplitude if reverse else run.amplitude
        delta=(amplitude,0,-amplitude,0)[leg_index]
        leg=f"{label}-{leg_index+1}"
        reference=dict(goal=run.center+delta,speed=speed,observations=[])
        if retry_start is not None:
            reference["recording"]=leg+("-recapture" if recapture_number==1 else f"-recapture-{recapture_number}")
    physical=reference.get("recording",leg)
    motion=BareSweep(run,run.stream)
    motion.capture_profile=capture_profile
    with _archive_partial(run,leg,reference), motion as guard:
        reference["origin"]=guard.origin
        with run.session.lock:
            _settings(_port(run), run.node, capture_profile)
        if capture_profile[7]&128:
            run.metrics["rotor_acquisition"]["planner_velocity_readback"]=True
        # Motion samples DS2 before the first MOVE. Catch counter changes between
        # leases even if the new lease started after the bus had already recovered.
        if expected_errors is not None:
            guard.errors = expected_errors
        goal=reference["goal"]
        # The original guard already includes this clearance beyond the measured
        # amplitude; preserve it for the next start instead of retuning holding accuracy.
        margin=min(run.center-run.amplitude-run.lo,run.hi-run.center-run.amplitude)
        if margin<0:
            raise ValueError("Rotor legs exceed the armed measurement range.")
        guard.next_start=max(run.lo,goal-margin),min(run.hi,goal+margin)
        if retry_start is not None:
            reference["recapture_start"]=[max(run.lo,retry_start-margin),min(run.hi,retry_start+margin)]
        guard.record_rotor=reposition is None
        if reposition is not None and guard.origin==reposition:
            row=guard.sample(physical+"-stationary","",0)
            guard.release()
            endpoint=dict(tick=row["tick"],bracket_ticks=0,lease_native=row["native"],motor_ticks=row["rotor"])
            tail=verify_released_rest(guard,endpoint,physical,stage="rotor")
            if any(not guard.next_start[0]<=r["native"]<=guard.next_start[1] for r in tail):
                raise ValueError("The released shaft left the rotor positioning area.")
            reference.update(origin=guard.origin,state="positioned",windows=[],turns=[],released_stop=endpoint["released_stop"])
            _store_reference(run,leg,reference)
            return [],guard.errors
        try:
            rows=_referenced_move(run,guard,reference["goal"],speed,physical,reference)
        except RotorMonitoringGap as exc:
            _stop_after_gap(guard,physical,exc)
            raise
        except PositionLeaseExpired as exc:
            try:
                _rest_after_expiry(guard,physical,exc)
            finally:
                reference["lease_expiry"]=getattr(exc,"proof",{})
            raise
    if reposition is not None:
        reference.update(state="positioned",windows=[],turns=[])
        _store_reference(run,leg,reference)
        return [],guard.errors
    endpoint=getattr(guard,"endpoint",None)
    if endpoint and "planned" in endpoint and "bracket_ticks" in endpoint:
        before=endpoint["tick"]
        reference["endpoint_planner"]=[before,endpoint["planned"],(before+endpoint["bracket_ticks"])&device.MASK]
    # Release the MOVE lease before analysing samples or writing to disk.
    method=run.metrics["rotor_acquisition"]["sample_selection"]
    command,windows,turns=rotor_selected_windows(reference,rows,method)
    reference.update(state="captured",command_windows=command,windows=windows,turns=turns)
    if method==ROTOR_PLANNER_SELECTION:
        rate=planner_rate_evidence(reference)
        if rate:
            reference["planner_rate"]=rate
            if rate["minimum_counts_s"]>1.2*speed:
                reason=(f"The servo trajectory advanced at least {rate['minimum_counts_s']:.1f} counts/s "
                        f"with {speed} counts/s requested. Check calibration MOVE speed and the native minimum "
                        "speed before recording a rotor map.")
                reference.update(state="rate_mismatch",error=reason)
                _store_reference(run,leg,reference)
                raise ValueError(reason)
    _store_reference(run,leg,reference)
    return [rows], guard.errors


def _passes(run, sweep, ceiling, prefix="rotor"):
    passes = []
    timing_counts = run.metrics["rotor_acquisition"].setdefault("pwm_samples",{}).setdefault(prefix,{})
    description = "Temporary-gain rotor recording" if prefix == "rotor-trial" else "Rotor disturbance recording"
    acquisition=run.metrics["rotor_acquisition"]
    for index, speed in enumerate(acquisition["sweep_speeds"]):
        rows = []
        labels=[f"{prefix}-{index+1}",f"{prefix}-{index+1}-repeat"]
        for repeat,label in enumerate(labels):
            step = 2 * index + repeat
            if repeat==2:
                run.progress("rotor",2*index+1,8,f"Additional rotor sweep at {speed} counts/s for under-sampled phases")
            else:
                run.progress("rotor", step, 8, f"{description} {step + 1} of 8")
            legs=sweep(speed,bool(index%2)^(repeat==2),label)
            if "reference" in acquisition:
                refs=[acquisition["reference"][f"{label}-{n}"] for n in range(1,5)]
                rows.extend(rotor_pass(legs,speed,ceiling,timing_counts,refs))
            else:
                rows.extend(rotor_pass(legs,speed,ceiling,timing_counts))
            if repeat==1 and acquisition.get("coverage_supplement_enabled"):
                counts=rotor_phase_counts(rows)
                if min(min(side) for side in counts)<ROTOR_MIN_SAMPLES:
                    supplement=label.removesuffix("-repeat")+"-supplement"
                    acquisition.setdefault("supplemental_sweeps",[]).append(
                        dict(fold=index+1,speed=speed,label=supplement,state="planned",
                             decreasing_before=counts[0],increasing_before=counts[1]))
                    labels.append(supplement)
            elif repeat==2:
                counts=rotor_phase_counts(rows)
                acquisition["supplemental_sweeps"][-1].update(state="captured",
                    decreasing_after=counts[0],increasing_after=counts[1])
        passes.append(rows)
    return passes


def _confirm_sensor_continuity(run, endpoint):
    previous = endpoint["tick"]
    # The shaft is released. A single stale register snapshot can be replaced
    # by a fresh observation before arming, provided clock and error counters agree.
    for _ in range(3):
        run.check()
        sample, errors = device.decode_snapshot(device.read_calibration_snapshot(_port(run), run.node))
        now = sample[0]
        if errors != endpoint["encoder_errors"]:
            raise ValueError(f"Motor or output encoder health changed before the rotor trial: "
                             f"{endpoint['encoder_errors']} to {errors}.")
        if not 0 < ((now - previous) & device.MASK) < (1 << 31):
            raise ValueError(f"Device clock did not advance before the rotor trial ({previous} to {now} ticks).")
        previous = now
        motor_age, output_age = ((now - t) & device.MASK for t in (sample[1], sample[3]))
        if max(motor_age, output_age) < 12_000:
            return
    raise ValueError(f"Rotor trial needs both samples younger than 2 ms. Measured motor "
                     f"{1000*motor_age/device.TICK_HZ:.2f} ms and output {1000*output_age/device.TICK_HZ:.2f} ms.")


def _attempt(run, old, capture, record, prefix, conf, prior_failure=None):
    attempt = dict(prefix=prefix, gains=list(capture[2:5]),capture_flags=capture[7],rotor_percent=capture[6],
                   recapture_limits=dict(per_series=MAX_RECOVERIES_PER_SERIES, per_move=MAX_RETRIES_PER_MOVE),
                   capture_crc32=zlib.crc32(capture), verified_segments=0)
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
        continuity = prior_failure
        if capture != old:
            with run.session.lock:
                run.check()
                run.tx = profiles.stage_candidate(_port(run), run.node, run.uid, run.active["generation"], capture)
            recovered = run.arm().wait_after_staging(run.tx)
            if prior_failure:
                if recovered["tx"] != run.tx or not 0 < ((recovered["tick"] - prior_failure["tick"]) & device.MASK) < (1 << 31):
                    raise ValueError("The released encoder recovery did not follow this profile transaction.")
                counters = {k:recovered[k] for k in ("motor_errors","output_errors")}
                if any(((counters[k]-prior_failure["encoder_errors"][k]) & device.MASK) >= (1 << 31) for k in counters):
                    raise ValueError("Encoder error counters restarted during staging.")
                attempt["staging_recovery"] = dict(before=prior_failure["encoder_errors"],after=counters,
                                                   stable_ticks=recovered["stable_ticks"],frames=recovered["frames"])
                continuity = dict(tick=recovered["tick"], encoder_errors=counters)

        previous_errors = continuity["encoder_errors"] if continuity else None
        shifted=record.get("recording_geometry",{}).get("shifted",False)
        def position(goal,label,speed=max(REFERENCE_SPEEDS),reverse=False):
            nonlocal previous_errors
            margin=min(run.center-run.amplitude-run.lo,run.hi-run.center-run.amplitude)
            low,high=max(run.lo,goal-margin),min(run.hi,goal+margin)
            physical=label
            extra=0
            while True:
                with run.session.lock:
                    _released(run,old)
                try:
                    _,errors=_legs(run,speed,reverse,physical,capture,
                                   expected_errors=previous_errors,reposition=goal)
                except (RotorMonitoringGap,PositionLeaseExpired) as gap:
                    proof=gap.proof
                    if "released_counts" not in proof or "released_stop" not in proof:
                        raise
                    with run.session.lock:
                        _released(run,old)
                    errors=proof["encoder_errors"]
                    if previous_errors is not None and errors!=previous_errors:
                        raise ValueError("Encoder error counters changed during interrupted rotor positioning.") from gap
                    previous_errors=errors
                    points=proof["released_counts"]
                    event=dict(recording=physical,goal=goal,accepted_counts=[low,high],evidence=proof,reason=str(gap))
                    repairs=attempt.setdefault("positioning_gaps",[])
                    repairs.append(event)
                    if low<=points[0]<=points[1]<=high:
                        event["state"]="released_in_area"
                        record_recovery(run.metrics,"rotor",gap,f"Both released shafts settled inside the start area for {label}.")
                        return
                    if extra>=MAX_RETRIES_PER_MOVE or sum(r.get("state")=="retry_started" for r in repairs)>=MAX_RECOVERIES_PER_SERIES:
                        event["state"]="outside_start_area"
                        raise
                    event["state"]="retry_started"
                    extra+=1
                    physical=label+("-retry" if extra==1 else "-retry-2")
                    continue
                if previous_errors is not None and errors!=previous_errors:
                    raise ValueError("Encoder error counters changed during rotor positioning.")
                previous_errors=errors
                with run.session.lock:
                    _released(run,old)
                if physical!=label:
                    record_recovery(run.metrics,"rotor",event["reason"],f"Completed positioning in {physical}.")
                return
        if prior_failure:
            with run.session.lock:
                _confirm_sensor_continuity(run, continuity)
            position(run.center,prefix+"-recenter",24)
        if shifted:
            position(run.center,prefix+"-recording-center")
        def record_legs(speed, reverse, label):
            nonlocal previous_errors
            legs=[]
            # Each slow leg has its own 12 s device deadline and profile readback.
            for n in range(4):
                with run.session.lock:
                    _released(run,old)
                leg=f"{label}-{n+1}"
                replacement=None
                options={}
                replacements=0
                acquisition_recovered=False
                while True:
                    try:
                        part,errors=_legs(run,speed,reverse,label,capture,expected_errors=previous_errors,leg_index=n,**options)
                    except (RotorMonitoringGap,PositionLeaseExpired,AcquisitionInterrupted) as gap:
                        interrupted=record.get("reference",{}).get(leg,{})
                        retries=attempt.setdefault("leg_recaptures",[])
                        if (len(retries)>=MAX_RECOVERIES_PER_SERIES or replacements>=MAX_RETRIES_PER_MOVE
                                or interrupted.get("state")!="incomplete"):
                            raise
                        if isinstance(gap,AcquisitionInterrupted):
                            if acquisition_recovered or run.fixture!='bare':
                                gap.args=(f"Rotor leg {leg} stopped after an acquisition fault; no further automatic retry. {gap}",)
                                raise
                            epoch=recover(run,gap,leg+"-acquisition-recovery",expected_profile=bytes(capture))
                            acquisition_recovered=True
                            gap.proof=dict(kind="acquisition_interrupted",acquisition_epoch=epoch,
                                released_stop=epoch["released_stop"],encoder_errors=epoch["errors"],
                                released_counts=epoch["released_counts"],released_tick=epoch["released_tick"])
                            previous_errors=epoch["errors"]
                        if "released_stop" not in gap.proof:
                            raise
                        run.check()
                        with run.session.lock:
                            _released(run,old)
                        error_counts=gap.proof["encoder_errors"]
                        if previous_errors is not None and error_counts!=previous_errors:
                            raise ValueError("Encoder errors changed during an interrupted rotor leg.") from gap
                        previous_errors=error_counts
                        replacements+=1
                        start=replacement["start"] if replacement else interrupted["origin"]
                        if replacement:
                            replacement["state"]="interrupted"
                        physical=leg+("-recapture" if replacements==1 else "-recapture-2")
                        replacement=dict(leg=leg,start=start,recording=physical,interrupted_recording=interrupted.get("recording",leg),
                                         state="incomplete",reason=str(gap),evidence=gap.proof)
                        retries.append(replacement)
                        margin=min(run.center-run.amplitude-run.lo,run.hi-run.center-run.amplitude)
                        low,high=gap.proof["released_counts"]
                        if max(run.lo,start-margin)<=low<=high<=min(run.hi,start+margin):
                            replacement["positioning"]="already_in_start_area"
                        else:
                            position(start,leg+("-reposition" if replacements==1 else "-reposition-2"),speed,reverse)
                        options=dict(retry_start=start,recapture_number=replacements)
                        continue
                    if replacement:
                        if errors!=previous_errors:
                            raise ValueError("Encoder acquisition errors changed during the repeated rotor leg.")
                        replacement["state"]="captured"
                        record_recovery(run.metrics,"rotor",replacement["reason"],
                                        f"Recorded {leg} again from its starting area after confirmed torque-off rest.")
                    break
                with run.session.lock:
                    _released(run,old)
                if previous_errors is not None and errors!=previous_errors:
                    raise ValueError("Encoder acquisition errors changed across rotor capture leases")
                previous_errors=errors
                legs.extend(part)
            if not label.endswith("-supplement"):
                attempt["verified_segments"] += 1
            record["verified_segments"] = attempt["verified_segments"]
            return legs
        def sweep(speed,reverse,label):
            geometry=record.get("recording_geometry",{})
            widths=geometry.get("lengths_by_speed")
            if not widths:
                return record_legs(speed,reverse,label)
            saved=run.lo,run.hi,run.amplitude
            try:
                run.amplitude=widths[str(speed)]
                run.lo,run.hi=run.center-run.amplitude-END_MARGIN,run.center+run.amplitude+END_MARGIN
                return record_legs(speed,reverse,label)
            finally:
                run.lo,run.hi,run.amplitude=saved

        passes = _passes(run, sweep, record["analysis_pwm_ceiling"], prefix)
        if shifted:
            position(record["recording_geometry"]["original_center"],prefix+"-handoff")
            record["recording_geometry"]["handoff_verified"]=True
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
        attempt.update(restored_flags=old[7],restored_gains=list(old[2:5]),restored_rotor_percent=old[6])
        if not run.stop.is_set():
            if run.sensor_conf() != conf:
                raise ValueError("AS5600 configuration changed during rotor acquisition")
            record["sensor_settings_verified"] = attempt["sensor_settings_verified"] = True


def acquire(run,old):
    # Keep later comparisons and their default 12-count returns at the original geometry.
    if (getattr(run,"guide",None) and run.fixture=="bare" and run.args.get("ready") is True
            and "radius_counts" not in run.args and run.active.get("loaded_output_sweep") and old[1] and old[7]&1):
        previous=run.lo,run.hi,run.amplitude,run.center
        low,high=run.native_limits
        try:
            full=bool(getattr(run,"rotor_first",False) and run.full_turn_bare())
            geometry=dict(original_center=run.center)
            if full:
                paths=automatic_paths(run.native_limits)
                amplitude=max(paths)
                radius=amplitude+END_MARGIN
                run.center=min(high-radius,max(low+radius,run.center))
                geometry.update(lengths_by_speed={str(s):a for s,a in zip(REFERENCE_SPEEDS,paths)})
            else:
                amplitude=min(48,run.center-low-6,high-run.center-6)
            if full or amplitude>run.amplitude:
                run.amplitude=amplitude
                run.lo,run.hi=run.center-amplitude-6,run.center+amplitude+6
            geometry.update(center=run.center,shifted=run.center!=previous[3],amplitude=run.amplitude,
                            low=run.lo,high=run.hi,full_turn_bare=full)
            run.metrics["rotor_recording_geometry"]=geometry
            return _acquire(run,old)
        finally:
            run.lo,run.hi,run.amplitude,run.center=previous
    return _acquire(run,old)


def _acquire(run, old):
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
        incumbent_generation=run.active["generation"], incumbent_flags=old[7],incumbent_gains=list(old[2:5]), verified_segments=0,
        effort_source="DS2 CH2CV minus CH0CV, signed native PWM", analysis_pwm_ceiling=ceiling,
        sweep_speeds=list(REFERENCE_SPEEDS if isolated else SWEEP_SPEEDS),
    )
    if not isolated:
        record["reason"] = ("The firmware does not advertise the isolated lease (including 0.3.0)."
                            if not run.active.get("loaded_output_sweep")
                            else "The saved profile does not enable the motor-position controller.")
        if incumbent_strength or old[7]:
            raise ValueError("This profile needs a motor-position sweep lease to isolate the rotor map and controller corrections.")
        return _passes(run, run.sweep, ceiling)
    capture = bytearray(old)
    capture[6] = 0
    capture[7] = 1  # Motor position only. Also isolates the initial output anchor from its angle map.
    ident=run.metrics.get("rotor_firmware_identity",{})
    use_planner=(ident.get("build_id") in ROTOR_PLANNER_BUILDS and ident.get("uid")==run.uid
                 and ident.get("id")==run.node and ident.get("run_id")==getattr(run,"id",None)
                 and [ident.get(k) for k in ("board","motor","output","timed","clock")]==[1,1,2,2,6_000_000])
    record.update(sample_selection=ROTOR_PLANNER_SELECTION if use_planner else ROTOR_SPEED_SELECTION,
                  reference_build=ident.get("build_id"),reference={},capture_flags=1,
                  amplitude_counts=run.amplitude,
                  lease_opcode=6,velocity_feedforward_enabled=False,output_map_enabled=False,drive_model_enabled=False)
    if getattr(run,"rotor_first",False):
        if not use_planner or not supports_prior_measurement(run):
            raise ValueError("The motor-only rotor measurement no longer matches the verified servo and planner.")
        record["motor_only_qualification"]=True
        if "rotor_recording_geometry" in run.metrics:
            geometry=run.metrics["rotor_recording_geometry"]
            record.update(recording_geometry=geometry,coverage_supplement_enabled=True,
                          coverage_supplement_scope="verified_local_or_full_turn_v1")
        if measurement_profile.supports_planner_velocity(run):
            capture=bytearray(profiles.with_planner_velocity(capture))
            record.update(capture_flags=capture[7],planner_velocity_enabled=True)
        measurement_gains(run,capture,record)
    conf = run.sensor_conf()
    record.update(as5600_conf=conf, attempts=[])
    try:
        passes = _attempt(run, old, capture, record, "rotor", conf)
    except EndpointNotSettled as exc:
        endpoint = exc.observation
        if record.get("motor_only_qualification"):
            raise  # The model-selected trial has a single acquisition budget.
        if (not record.get("profile_restored") or not record.get("sensor_settings_verified") or not endpoint
                or endpoint.get("failure_kind") not in ("shaft_motion", "effort_saturation")):
            raise
        run.check()
        from rotor_trial_gains import select
        evidence = select(run, old)
        if evidence is None:
            record["gain_trial"] = dict(state="unavailable", reason=run.metrics.get("rotor_trial_evidence_rejection")
                                      or "No matching controller comparison qualified")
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
        record_recovery(run.metrics,"rotor",exc,
                        "Recorded all eight rotor sweeps again with the independently qualified trial gains.")
    record["fit_recording_prefix"] = record["attempts"][-1]["prefix"]
    from rotor_turns import finish
    finish(run)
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
