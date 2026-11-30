"""Prepare the working coordinate and prove rest before measuring a free shaft."""
import json
import struct

import device
import drive_range
import encoder_health
import encoder_positioning as entry
import measurement_profile
from as5600_trial import check_field
from calibration_motion import Cancelled
from released_condition import stationary_window


def requested(run):
    args=getattr(run,"args",{})
    return bool(getattr(run,"guide",None) and run.fixture=="bare" and not args.get("resume_drive_run")
                and "center_counts" not in args and not (args.get("loaded_output") or args.get("loaded_backlash"))
                and (args.get("center_bare_shaft") is True or (args.get("full_turn_output") is True
                     and "radius_counts" not in args)))


def measurement_arc(run):
    low,high=run.native_limits
    center=(low+high+1)//2
    # A single-turn range of an even number of counts has two middle codes.
    center=min(max(center,low+run.radius),high-run.radius)
    if run.radius<12 or not low<=center-run.radius<center+run.radius<=high:
        raise ValueError("The requested measurement radius does not fit inside the permitted native travel.")
    return center-run.radius,center,center+run.radius


def prepare_stage(run,stage,*,handoff=False):
    """Every invocation verifies the actual released pose, including manual retries."""
    if not requested(run) or stage in ("preflight","verify","fixed_output","backlash"):
        return
    if run.tx is not None or getattr(run,"measurement_setup",None):
        raise ValueError("Finish and verify the current profile trial before positioning the shaft.")
    from calibration_workflow import _save
    original=run.lo,run.center,run.hi
    low,center,high=measurement_arc(run)
    margin=entry.RESERVE
    if handoff:
        measured=run.metrics["drive_range"]
        level=max(measured["levels"])
        margin=max([margin,*[p["start_excursion_counts"] for p in measured["probes"] if p.get("level")==level
                           and p.get("working") and "start_excursion_counts" in p]])
    acceptable=low+margin,high-margin
    if not acceptable[0]<=center<=acceptable[1]:
        raise ValueError("The measured travel reserve does not fit inside the midpoint working arc.")
    details=run.metrics.setdefault("stage_preparation",{}).setdefault(stage,[])
    detail=dict(state="checking",purpose="post-drive parking" if handoff else "before measurement",source_window=list(original),
                requested_center=center,measurement_window=[low,center,high],accepted_counts=list(acceptable),legs=[])
    details.append(detail)
    label=f"prepare-{stage}-{len(details)}"
    noise=drive_range.start_noise_limit(run.metrics)
    payload=bytes.fromhex(run.active["payload_hex"])
    try:
        with measurement_profile.using(run,payload,"stage_positioning") as setup:
            measurement_profile.stage_released(run.arm(),setup)
            detail.update(generation=setup["generation"],crc32=setup["crc32"],motor_rest_limit_ticks=noise)
            run.lo,run.hi=run.native_limits  # Passive reads only. Every ARM uses a separate <=256-count window.
            if stage in ("range","drive"):
                measurement_profile.carry_encoder_epoch(run,setup)
            run.preparation_progress(stage,f"Waiting for both shafts to stop before preparing the midpoint at {center} counts")
            rows,points=stationary_window(run,label,detail,noise)
            if stage in ("range","drive"):
                drive_range.check_errors(run,rows[-1])
            run.check_drive_release(*run.native_limits)
            field={"sensors":{"output":{}}}
            if run.session.devices[run.node].get("as5600_diagnostics"):
                check_field(run,field,publish_health=False)
                detail["magnet"]=field["sensors"]["output"]
            first=drive_range.canonical_output(run,rows[-1]["output_raw"])
            detail["initial_counts"]=first
            allowed_steps=(abs(center-first)+223)//224+2
            while not acceptable[0]<=min(points)<=max(points)<=acceptable[1]:
                if not entry.known_position_planner(run) or "magnet" not in detail:
                    raise ValueError("Automatic midpoint positioning needs a verified low-speed planner and AS5600 field diagnostics.")
                if len(detail["legs"])>=allowed_steps:
                    raise ValueError("The bounded positioning moves did not reach the midpoint working area.")
                start=drive_range.canonical_output(run,rows[-1]["output_raw"])
                sign=1 if center>start else -1
                goal=start+sign*min(224,abs(center-start))
                run.lo=max(run.native_limits[0],min(start,goal)-16)
                run.hi=min(run.native_limits[1],max(start,goal)+16)
                width=min(8,center-acceptable[0],acceptable[1]-center)
                inner=(goal-width,goal+width)
                leg=dict(goal_counts=goal,pwm_ceiling=min(run.cap,60),approved_counts=[run.lo,run.hi],
                         accepted_on_move=list(inner))
                detail["legs"].append(leg)
                prefix=f"{label}-leg-{len(detail['legs'])}"
                run.preparation_progress(stage,f"Preparing the midpoint at {center} counts. "
                                         f"Moving the unloaded shaft to the next area near {goal}")
                tail=[r for r in rows if 0<=drive_range.delta(rows[-1]["tick"],r["tick"])<=600_000]
                # At 32 counts/s a full 224-count leg plus the existing 1 s
                # settling allowance and 2 s extension still fits a 12 s A5 lease.
                stopped=entry.position_leg(run,leg,tail,goal,inner,prefix,noise,settling_extension_s=2)
                rows,points=stationary_window(run,prefix+"-released",leg,noise,stopped,arrival=leg["arrival"])
                leg.update(state="released",actual_counts=points)
                if sign*(drive_range.canonical_output(run,rows[-1]["output_raw"])-start)<2:
                    raise ValueError("The released shaft made no resolved progress toward the midpoint.")
            run.lo,run.center,run.hi=low,center,high
            raw=run.check_drive_release(low,high)
            sample,errors=device.decode_snapshot(raw)
            last=rows[-1]
            fresh=drive_range.canonical_output(run,sample[4])
            if (errors!={k:last[k] for k in ("motor_errors","output_errors")}
                    or not acceptable[0]<=fresh<=acceptable[1]
                    or not 0<drive_range.delta(sample[0],last["tick"])<=device.TICK_HZ
                    or any(drive_range.delta(t,last[k])<=0 for t,k in (
                        (sample[1],"motor_tick"),(sample[3],"output_tick"),
                        (struct.unpack_from("<I",raw,12)[0],"motor_sample_count"),
                        (struct.unpack_from("<I",raw,28)[0],"output_sample_count")))
                    or struct.unpack_from("<IIh",raw,60)!=(last["pwm_tick"],last["pwm_seq"],0)
                    or abs(drive_range.delta(sample[2],last["rotor"]))>noise
                    or abs(fresh-drive_range.canonical_output(run,last["output_raw"]))>1):
                raise ValueError("The released readback changed after the confirmed stationary window.")
            detail.update(achieved_reference=drive_range.canonical_output(run,sample[4]),motor_reference=sample[2],
                          reference_tick=sample[0],sensor_ticks=[sample[1],sample[3]],
                          sensor_counts=[struct.unpack_from("<I",raw,k)[0] for k in (12,28)])
        path=run.directory/"experiment.json"
        exp=json.loads(path.read_text(encoding="utf8"))
        exp.setdefault("initial_window",[exp["low"],exp["center"],exp["high"]])
        exp.update(low=low,center=center,high=high,center_bare_shaft=True)
        _save(path,exp)
        latest=(detail["legs"][-1] if detail["legs"] else detail)["rest_windows"][-1]
        detail.update(state="verified",quiet_ms=min(latest["motor_ms"],latest["output_ms"]),
                      errors=errors,pwm_seq=last["pwm_seq"],pwm_tick=last["pwm_tick"],
                      recovery_tx=run.metrics.get("post_flash_encoders",{}).get("tx"),stored_gains=list(payload[2:5]),
                      enabled_features=payload[7],map_percent=payload[6],pwm_ceiling=min(run.cap,60))
        run.preparation_progress(stage,f"Both shafts settled for {detail['quiet_ms']:.0f} ms. Measured start {fresh} counts")
        if not handoff:
            run.pending_stage_start=detail
        return detail
    except (ValueError,OSError,Cancelled) as exc:
        detail.update(state="failed",reason=str(exc))
        run.lo,run.center,run.hi=original
        raise


def before_first_arm(guard,receipt):
    """Establish a quiet start again after any analysis, profile staging or UI delay."""
    run=guard.run
    frame=receipt["first_arm"]=dict(state="checking")
    try:
        noise=receipt["motor_rest_limit_ticks"]
        rows,points=stationary_window(run,"prepare-first-arm",frame,noise)
        last=rows[-1]
        # Repeated valid released windows can exceed the firmware's two-second
        # unarmed preview lifetime. Activate only after the quiet window, then
        # bind its exact staged/live CRC before the immediately following ARM.
        measurement_profile.activate_staged_start(guard)
        setup=getattr(run,"measurement_setup",None)
        recovery=run.metrics.get("post_flash_encoders",{})
        expected=receipt["errors"]
        counts,ticks=receipt["sensor_counts"],receipt["sensor_ticks"]
        edge=(receipt["pwm_seq"],receipt["pwm_tick"])
        if getattr(run,"tx",None) is not None:
            frame["staged_profile"],_=measurement_profile.verify_staged_start(guard,receipt)
        if "staged_profile" in frame or recovery.get("tx")!=receipt["recovery_tx"]:
            if ("staged_profile" not in frame or (setup and (setup["base_crc32"]!=receipt["crc32"] or
                    setup["generation"]!=receipt["generation"] or setup["record"].get("encoder_recovery_tx")!=run.tx))
                    or recovery.get("frames",0)<3 or recovery.get("stable_ticks",0)<750_000
                    or recovery.get("warm",0)<16 or recovery.get("applied_pwm")!=0
                    or max(recovery.get("motor_age",12000),recovery.get("output_age",12000))>=12_000
                    or (recovery["pwm_seq"],recovery["pwm_tick"])!=edge
                    or any(drive_range.delta(recovery[k],v)<0 for k,v in expected.items())
                    or any(drive_range.delta(recovery[axis+"_tick"],tick)<=0 or
                           drive_range.delta(recovery[axis+"_count"],count)<=0 for axis,tick,count in
                           zip(("motor","output"),ticks,counts))
                    or drive_range.delta(recovery["tick"],receipt["reference_tick"])<=0
                    or drive_range.delta(last["tick"],recovery["tick"])<=0
                    or abs(drive_range.delta(recovery["rotor"],receipt["motor_reference"]))>noise
                    or abs(drive_range.canonical_output(run,recovery["output_raw"])-receipt["achieved_reference"])>1):
                raise ValueError("Encoder acquisition changed without a verified profile transaction before the measurement.")
            expected={k:recovery[k] for k in expected}
            counts=[recovery["motor_count"],recovery["output_count"]]
            ticks=[recovery["motor_tick"],recovery["output_tick"]]
            frame["recovery_tx"]=run.tx
        lo,hi=receipt["accepted_counts"]
        actual=drive_range.canonical_output(run,last["output_raw"])
        if (any(last[k]!=v for k,v in expected.items()) or not lo<=min(points)<=max(points)<=hi
                or drive_range.delta(last["tick"],receipt["reference_tick"])<=0
                or any(drive_range.delta(last[axis+"_tick"],tick)<=0 or
                       drive_range.delta(last[axis+"_sample_count"],count)<=0 for axis,tick,count in
                       zip(("motor","output"),ticks,counts))
                or abs(actual-receipt["achieved_reference"])>1
                or abs(drive_range.delta(last["rotor"],receipt["motor_reference"]))>noise
                or (last["pwm_seq"],last["pwm_tick"])!=edge):
            raise ValueError("The measured starting position, PWM or encoder errors changed before the first motion.")
        frame.update(native=actual,motor=last["rotor"],tick=last["tick"],errors=expected)
        return rows
    except (ValueError,OSError) as exc:
        frame.update(state="failed",reason=str(exc))
        raise


def after_first_arm(guard,receipt,rows):
    frame=receipt["first_arm"]
    try:
        zero=guard.sample("prepare-first-arm-zero","",0)
        run=guard.run
        if "staged_profile" in frame or getattr(run,"tx",None) is not None:
            actual,payload=measurement_profile.verify_staged_start(guard,receipt)
            if actual!=frame.get("staged_profile"):
                raise ValueError("The staged measurement profile changed during the first ARM.")
        elif not getattr(run,"measurement_setup",None):
            payload=getattr(run,"expected_profile",None) or bytes.fromhex(run.active["payload_hex"])
        if not getattr(run,"measurement_setup",None):
            measurement_profile._verify_live(guard.read,payload,receipt["generation"])
        last=rows[-1]
        raw=[r["output_raw"] for r in rows if 0<=drive_range.delta(last["tick"],r["tick"])<=600_000]
        origins=drive_range.direct_start_origins(run,guard,raw,zero,frame)
        entry.same_release(last,[zero])
        if (not 0<drive_range.delta(guard.arm_status_tick,last["tick"])<=device.TICK_HZ
                or not 0<drive_range.delta(zero["tick"],guard.arm_status_tick)<=device.TICK_HZ
                or any(drive_range.delta(zero[key],last[key])<=0 for key in
                       ("motor_tick","output_tick","motor_sample_count","output_sample_count"))
                or struct.unpack_from("<HH",guard.last_guard_ack[0],28)!=(run.lo,run.hi)
                or abs(drive_range.delta(zero["rotor"],last["rotor"]))>receipt["motor_rest_limit_ticks"]
                or not receipt["accepted_counts"][0]<=min(origins)<=max(origins)<=receipt["accepted_counts"][1]):
            raise ValueError("An armed encoder observation no longer matches the settled starting pose.")
        frame.update(state="verified",token=guard.token,arm_tick=guard.arm_status_tick,zero_tick=zero["tick"])
        run.pending_stage_start=None
    except (ValueError,OSError) as exc:
        frame.update(state="failed",reason=str(exc))
        raise
