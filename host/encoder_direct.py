"""Check the bare board-1 encoder pair using released poses and timed direct PWM."""
import struct
from time import monotonic

import device
import drive_range
import encoder_health
from bare_sweep import verify_released_rest

LEG_COUNTS=6
EXCURSION_COUNTS=8
PROBES_PER_LEG=4
# Allow the two low-duty pilots per direction and up to one pulse for each
# required output count. Both directions share this budget; a stalled leg
# cannot use it up with repeated pulses into the same phase.
MAX_PULSES=2*(2+LEG_COUNTS)
SEARCH_SECONDS=12


def supported(run):
    dev=getattr(run.session,"devices",{}).get(run.node,{})
    return (getattr(run,"fixture",None)=="bare" and dev.get("uid")==getattr(run,"uid",None) and
            (dev.get("board"),dev.get("motor"),dev.get("output"),dev.get("timed"))==(1,1,2,2) and
            bool(dev.get("caps",0)&16) and dev.get("clock")==device.TICK_HZ)


def pulsed_rows(zero,rows,status,guard,sign,level,width_ms=drive_range.PULSE_MS):
    deadline,=struct.unpack_from("<I",status,16)
    stop,=struct.unpack_from("<I",status,24)
    if (status[:4]!=b"SM\1\0" or struct.unpack_from("<IH",status,4)!=(guard.token,guard.seq) or
            status[10:12]!=bytes((4,2)) or not 0<=drive_range.delta(stop,deadline)<=12000):
        raise ValueError("Encoder pulse did not stop on its own device deadline within two milliseconds.")
    sequence=zero["pwm_seq"]
    driven=[r for r in rows if r["applied_pwm"]]
    if not driven:
        raise ValueError("No signed applied PWM was observed during the encoder pulse.")
    edge=driven[0]["pwm_tick"]
    start=(deadline-width_ms*6000)&device.MASK
    if not 0<=drive_range.delta(edge,start)<width_ms*6000:
        raise ValueError("The signed drive did not begin within the verified pulse interval.")
    released=[]
    for row in rows:
        advance=(row["pwm_seq"]-sequence)&device.MASK
        if advance==0 and row["applied_pwm"]==0 and drive_range.delta(row["tick"],edge)<0:
            continue
        if advance==1 and row["applied_pwm"]==sign*level and row["pwm_tick"]==edge and not released:
            continue
        if (advance==2 and row["applied_pwm"]==0 and 0<=drive_range.delta(row["pwm_tick"],deadline)<=12000
                and (not released or row["pwm_tick"]==released[0]["pwm_tick"])):
            released.append(row)
            continue
        raise ValueError("Applied PWM or its edge sequence differed from the single signed encoder pulse.")
    if not released or drive_range.delta(released[0]["tick"],stop)>90000:
        raise ValueError("The end of the encoder pulse was not observed within 15 ms of release.")
    return driven,released


def powered_response(zero,row,sign,duty,detail,sensors,motor_noise):
    """Score an encoder only when its own acquisition is inside the signed PWM plateau."""
    if not row["applied_pwm"]:
        return
    edge=detail.setdefault("powered_edge",row["pwm_tick"])
    if (row["applied_pwm"]!=sign*duty or (row["pwm_seq"]-zero["pwm_seq"])&device.MASK!=1
            or row["pwm_tick"]!=edge):
        raise ValueError("The signed drive or PWM edge changed during the encoder pulse.")
    detail["applied_pwm"]=row["applied_pwm"]
    for axis,key,modulus,noise in (("motor","rotor",2**32,max(8,4*motor_noise)),("output","output_raw",4096,1)):
        tick=row[axis+"_tick"]
        if not 0<=drive_range.delta(row["tick"],tick)<=60_000:
            raise ValueError(f"Stale {axis} acquisition during the encoder pulse.")
        if drive_range.delta(tick,edge)<0:
            continue
        travel=encoder_health.difference(row[key],zero[key],modulus)
        item=detail.setdefault("powered_"+axis,dict(samples=0,min_counts=0,max_counts=0))
        if item["samples"]:
            elapsed=drive_range.delta(tick,item["last_tick"])
            if elapsed<0 or (elapsed==0 and travel!=item["last_counts"]):
                raise ValueError(f"Inconsistent {axis} acquisition during the encoder pulse.")
            if elapsed==0:
                continue
        item.update(samples=item["samples"]+1,last_tick=tick,last_counts=travel,
                    min_counts=min(travel,item["min_counts"]),max_counts=max(travel,item["max_counts"]))
        sensors[axis].setdefault("observed_by_drive_direction",{})["positive" if sign>0 else "negative"]=travel
        if sign*travel < -noise:
            sensors[axis].update(state="fault",reason=f"{axis.title()} encoder moved opposite to the verified drive direction while PWM was applied.")
            raise ValueError(sensors[axis]["reason"])


def resolved_powered_counts(response,sign,zero,quiet,modulus):
    """Count only signed movement beyond the observed pre-pulse position band."""
    if response.get("samples",0)<2:
        return 0
    quiet_edge=max(0,max(sign*encoder_health.difference(value,zero,modulus) for value in quiet))
    peak=sign*response["max_counts" if sign>0 else "min_counts"]
    response.update(start_band_counts=quiet_edge,resolved_counts=max(0,peak-quiet_edge))
    return response["resolved_counts"]


def checked_output(run,row,reserve=0):
    """Compare across leases with the saved zero; enforce both physical travel readings."""
    position=(row["output_raw"]-run.output_zero)%4096
    native=row["native"]
    if abs(native-position)>1:
        raise ValueError(f"Output {position} referenced to the saved zero disagrees with native {native} by more than one count.")
    if not run.lo+reserve<=min(native,position)<=max(native,position)<=run.hi-reserve:
        raise ValueError(f"Native {native} and output {position} need {reserve} counts of reserve inside travel {run.lo} to {run.hi}.")
    return position


def released_start(run,rows,noise,reserve,errors,detail,label):
    def recent(frames):
        return [r for r in frames if 0<=drive_range.delta(frames[-1]["tick"],r["tick"])<=600_000]

    def verify(tail):
        drive_range.start_evidence(tail,noise)
        drive_range.released_launch(tail,travel=(run.lo,run.hi),reserve=reserve)
        for row in tail:
            checked_output(run,row,reserve)

    tail=recent(rows)
    try:
        verify(tail)
        return rows
    except drive_range.UnsettledStart as exc:
        gaps={axis:max((drive_range.delta(b[axis+"_tick"],a[axis+"_tick"])
                        for a,b in zip(tail,tail[1:])),default=0) for axis in ("motor","output")}
        if max(gaps.values())<=90_000:
            raise
        retry=detail["released_start_retry"]=dict(first_error=str(exc),first_samples=len(tail),
            first_tick=tail[0]["tick"],last_tick=tail[-1]["tick"],motor_gap_ms=gaps["motor"]/6000,
            output_gap_ms=gaps["output"]/6000,state="pending")

    anchor=tail[0]
    spans={"rotor":[0,0],"output_raw":[0,0]}
    def validate_frames(frames,previous):
        for row in frames:
            # Torque is checked at both ends of rest_frames. The PWM edge and
            # both clocks/counters also cover the time between the two records.
            checked_output(run,row,reserve)
            if (row["applied_pwm"] or (row["pwm_seq"],row["pwm_tick"])!=(anchor["pwm_seq"],anchor["pwm_tick"]) or
                    row["rotor"]%16384!=row["motor_raw"] or any(row.get(k,v)!=v for k,v in errors.items())):
                raise ValueError("Released position, available travel, encoder errors or PWM changed during the start check.")
            for key,modulus,tolerance in (("rotor",2**32,noise),("output_raw",4096,1)):
                movement=encoder_health.difference(row[key],anchor[key],modulus)
                low,high=spans[key]
                low,high=min(low,movement),max(high,movement)
                if high-low>tolerance:
                    raise ValueError("Shaft moved during the released-start observation.")
                spans[key]=[low,high]
            if not 0<=drive_range.delta(row["tick"],previous["tick"])<=device.TICK_HZ:
                raise ValueError("Device time restarted or the released-start observation expired.")
            for axis,position in (("motor","rotor"),("output","output_raw")):
                key,count=axis+"_tick",axis+"_sample_count"
                elapsed=drive_range.delta(row[key],previous[key])
                if (not 0<=drive_range.delta(row["tick"],row[key])<=60_000 or elapsed<0 or
                        (elapsed==0 and row[position]!=previous[position])):
                    raise ValueError(f"Inconsistent {axis} acquisition while checking the released start.")
                if count not in row or count not in previous:
                    raise ValueError(f"No {axis} acquisition counter for the released-start recovery.")
                advance=drive_range.delta(row[count],previous[count])
                if advance<0 or (advance==0)!=(elapsed==0):
                    raise ValueError(f"The {axis} acquisition counter restarted or disagreed with its clock.")
            previous=row

    try:
        validate_frames(tail,anchor)
        # One new passive recording. It never sends ARM or a motion command.
        fresh=encoder_health.rest_frames(run,label+"-start-recheck",.16)
        if not fresh or drive_range.delta(fresh[-1]["tick"],tail[-1]["tick"])>device.TICK_HZ:
            raise ValueError("No fresh released-start window within one second.")
        validate_frames(fresh,rows[-1])
        verify(recent(fresh))
    except (OSError,ValueError) as exc:
        retry.update(state="inconclusive",reason=str(exc))
        raise
    retry.update(state="verified",fresh_samples=len(fresh),fresh_last_tick=fresh[-1]["tick"])
    run.metrics.setdefault("measurement_retries",{}).setdefault("encoders",[]).append(
        dict(reason=retry["first_error"],recovery="Verified a fresh stationary window before applying PWM.",
             segment=label,motor_gap_ms=retry["motor_gap_ms"],output_gap_ms=retry["output_gap_ms"]))
    return fresh


def next_pulse(ceiling,previous,budget):
    """Probe each direction independently and leave room for unpowered coast."""
    pilot=min(40,ceiling)
    if previous is None:
        return pilot,drive_range.PULSE_MS,"First released probe in this direction."
    sign=previous["direction"]
    ticks=drive_range.MOTOR_COUNTS_PER_OUTPUT_COUNT
    reached=min(sign*previous["released_pulse_motor_ticks"]/ticks,sign*previous["released_pulse_output_counts"])
    remaining=max(LEG_COUNTS-sign*previous["signed_leg_motor_counts"]/ticks,
                  LEG_COUNTS-sign*previous["signed_leg_output_counts"])
    peak=previous["peak_excursion_counts"]
    duty=abs(previous["requested_physical_pwm"])
    reason="Repeat the measured setting from a fresh released start."
    # Three counts on each shaft per pulse suffice for a six-count leg in two pulses.
    # Increase breakaway effort without increasing the pilot's duty-time product.
    if peak<budget/2 and reached<min(3,remaining) and duty<ceiling:
        duty=min(ceiling,duty+10)
        reason="Little retained travel. Increase duty one percentage point with a shorter timed pulse."
    width=min(previous["width_ms"],pilot*drive_range.PULSE_MS//duty)
    if peak>budget/2:
        # Peak already includes the entire coast. Target half the excursion allowance
        # on a repeat; every actual sample still obeys the independent hard limit.
        width=min(width,max(20,int(previous["width_ms"]*budget/(2*peak))))
        reason="Shorten the pulse using the measured powered and coasting excursion."
    return duty,width,reason


def progressing(pulses):
    """Use two released intervals to resolve a slow signed step on both shafts."""
    if len(pulses)<3:
        return False
    old,current=pulses[-3],pulses[-1]
    sign=current["direction"]
    for field,quantum in (("signed_leg_motor_counts",drive_range.MOTOR_COUNTS_PER_OUTPUT_COUNT),
                          ("signed_leg_output_counts",1)):
        if min(sign*current[field],sign*(current[field]-old[field]))<quantum:
            return False
    return True


def qualify(run,report,rest):
    from drive_range import released_pulse
    ticks=drive_range.MOTOR_COUNTS_PER_OUTPUT_COUNT
    # Archived 50 ms pulses reached 6.12 output-equivalent counts by the first
    # 10–15 ms after expiry. Enforce the entire eight-count budget through rest.
    budget=EXCURSION_COUNTS
    level=min(run.cap,60)
    reference=rest[-1]
    initial_position=checked_output(run,reference)
    def motor_position(row):
        return initial_position+drive_range.delta(row["rotor"],reference["rotor"])/ticks
    sign=1 if run.hi-initial_position>=initial_position-run.lo else -1
    directions=(sign,-sign)
    report.update(method="timed_direct_pwm",max_pulse_ms=drive_range.PULSE_MS,pwm_ceiling=level,
                  excursion_limit_counts=budget,max_pulses=MAX_PULSES,pulse_launch_deadline_s=SEARCH_SECONDS,
                  positions=[],pulses=[],moves=[],direction_attempts=[])
    deadline=monotonic()+SEARCH_SECONDS
    endpoints=[rest]
    while len(report["moves"])<2:
        leg=len(report["moves"])
        sign=directions[leg]
        label="encoder-health-"+("high" if sign>0 else "low")
        if report.get("reversed_start"):
            label+="-retry"
        launch=endpoints[-1]
        powered={"motor":0,"output":0}
        previous=None
        start=len(report["pulses"])
        attempt=dict(direction=sign,pulses=0,motor_ticks=0,output_counts=0,state="measuring")
        report["direction_attempts"].append(attempt)
        def check_time():
            if monotonic()>=deadline:
                attempt["state"]="timed_out"
                raise ValueError(f"Encoder search reached its {SEARCH_SECONDS} s time budget for starting pulses. Last released travel "
                                 f"in direction {sign:+d}: {attempt['motor_ticks']:+g} motor ticks, "
                                 f"{attempt['output_counts']:+g} output counts.")
        # Continue a slow leg after the pilots only while its released positions
        # establish net signed progress. Both legs share the finite search budget.
        qualified=False
        retained=False
        for index in range(MAX_PULSES-start):
            if index>=PROBES_PER_LEG and not progressing(report["pulses"][start:]):
                break
            duty,width,reason=next_pulse(level,previous,budget)
            if retained:
                reason="Released travel is sufficient. Collect another observation during applied PWM. "+reason
            elif index>=PROBES_PER_LEG:
                reason="Continue the same direction after measured progress on both released shafts. "+reason
            check_time()
            detail=dict(direction=sign,requested_physical_pwm=sign*duty,width_ms=width,selection_reason=reason,
                        leg=leg+1,attempt=index+1,peak_excursion_counts=0)
            report["pulses"].append(detail)
            run.progress("encoders",leg+1,3,"Checking both encoder directions with timed direct PWM")
            motor_noise=drive_range.start_noise_limit(run.metrics)
            rest=released_start(run,rest,motor_noise,budget,report["baseline_errors"],detail,
                                f"{label}-pulse-{index+1}")
            base=rest[-1]
            quiet=[r for r in rest if 0<=drive_range.delta(base["tick"],r["tick"])<=600_000]
            quiet_raw=[r["output_raw"] for r in quiet]
            zero_sample=None
            def before(guard,zero):
                nonlocal zero_sample
                fields=("tick","motor_tick","output_tick","motor_sample_count","output_sample_count","rotor","output_raw",
                        "native","pwm_tick","pwm_seq","applied_pwm","motor_errors","output_errors")
                proof=detail["start_frame"]=dict(state="checking",required_reserve_counts=budget,
                    released={k:base.get(k) for k in fields},zero={k:zero.get(k) for k in fields})
                try:
                    check_time()
                    if any(type(sample[k]) is not int for sample in (proof["released"],proof["zero"]) for k in fields):
                        raise ValueError("Missing timed encoder, counter or PWM data at the released-to-armed start.")
                    origins=drive_range.direct_start_origins(run,guard,quiet_raw,zero,proof)
                    reserve=min(min(origins)-run.lo,run.hi-max(origins))
                    proof["remaining_counts"]=reserve
                    if reserve<budget:
                        raise ValueError(f"Encoder pulse needs {budget} counts of reserve from all ARM readings "
                                         f"{origins} inside {run.lo} to {run.hi}.")
                    if not 0<=drive_range.delta(zero["tick"],base["tick"])<=device.TICK_HZ:
                        raise ValueError("Released encoder start expired or the device clock restarted before ARM.")
                    for axis,position in (("motor","rotor"),("output","output_raw")):
                        clock,count=axis+"_tick",axis+"_sample_count"
                        elapsed=drive_range.delta(zero[clock],base[clock])
                        advance=drive_range.delta(zero[count],base[count])
                        if (elapsed<0 or advance<0 or (elapsed==0)!=(advance==0)
                                or (elapsed==0 and base[position]!=zero[position])):
                            raise ValueError(f"Inconsistent {axis} clock or count between released pose and armed zero.")
                    if (zero["applied_pwm"] or (zero["pwm_seq"],zero["pwm_tick"])!=(base["pwm_seq"],base["pwm_tick"]) or
                            abs(drive_range.delta(zero["rotor"],base["rotor"]))>motor_noise):
                        raise ValueError("The drive or released motor position changed before the encoder pulse.")
                    if guard.errors!=report["baseline_errors"]:
                        raise ValueError("Encoder errors increased before the pulse.")
                    rotor_pose=motor_position(zero)
                    if min(rotor_pose-run.lo,run.hi-rotor_pose)<budget:
                        raise ValueError("Motor travel since the first released pose leaves insufficient pulse reserve.")
                except (ValueError,OSError) as exc:
                    proof.update(state="rejected",reason=str(exc))
                    raise
                proof["state"]="verified"
                detail.update(start_native=zero["native"],start_motor_output_counts=rotor_pose)
                zero_sample=zero

            def observe(guard,row):
                dm=drive_range.delta(row["rotor"],base["rotor"])
                do=encoder_health.difference(row["output_raw"],base["output_raw"],4096)
                detail.update(last_motor_ticks=dm,last_output_counts=do,
                              peak_excursion_counts=max(detail["peak_excursion_counts"],abs(dm)/ticks,abs(do)))
                checked_output(run,row)
                if row["rotor"]%16384!=row["motor_raw"]:
                    raise ValueError("Encoder phase or actual output travel was inconsistent during a direct pulse.")
                if not run.lo<=motor_position(row)<=run.hi:
                    raise ValueError("Motor travel since the first released pose exceeded the armed range.")
                if abs(dm)>budget*ticks or abs(do)>budget:
                    phase="under applied PWM" if row["applied_pwm"] else "with PWM off"
                    raise ValueError(f"Direct encoder pulse exceeded its {budget}-count travel budget {phase}. "
                                     f"Motor {dm:+d} ticks ({dm/ticks:+.3f} output counts), output {do:+d} counts.")
                powered_response(zero_sample,row,sign,duty,detail,report["sensors"],motor_noise)
            segment=f"{label}-pulse-{index+1}"
            guard,zero,rows,status=released_pulse(run,duty,sign,width,segment,before=before,observe=observe)
            driven,coast=pulsed_rows(zero,rows,status,guard,sign,duty,width)
            # The last powered observation bounds coast even if the first released
            # USB frame arrives late. All travelled samples also obey the launch budget.
            end=driven[-1]
            detail.update(segment=segment,lease_native=end["native"],motor_ticks=end["rotor"],
                          tick=end["tick"],bracket_ticks=0,applied_pwm=sign*duty)
            rest=verify_released_rest(guard,detail,segment,pulse_status=status,coast_limit=budget,
                                      initial=coast,observe=observe)
            final=encoder_health.measured_move(sign,launch,rest)
            attempt.update(pulses=index+1,motor_ticks=final["motor_counts"],output_counts=final["output_counts"])
            detail.update(stopped_native=encoder_health.endpoint(rest,"native"),stopped_motor=encoder_health.endpoint(rest,"rotor"),
                          signed_leg_motor_counts=final["motor_counts"],signed_leg_output_counts=final["output_counts"])
            detail["released_pulse_motor_ticks"]=drive_range.delta(rest[-1]["rotor"],zero["rotor"])
            detail["released_pulse_output_counts"]=encoder_health.difference(rest[-1]["output_raw"],zero["output_raw"],4096)
            detail["actual_pwm_ms"]=drive_range.delta(coast[0]["pwm_tick"],driven[0]["pwm_tick"])/6000
            previous=detail
            powered["motor"]+=resolved_powered_counts(detail.get("powered_motor",{}),sign,zero["rotor"],
                                                       (r["rotor"] for r in quiet),2**32)
            powered["output"]+=resolved_powered_counts(detail.get("powered_output",{}),sign,zero["output_raw"],
                                                        [*quiet_raw,guard.raw_origin],4096)
            attempt.update(powered_motor_ticks=powered["motor"],powered_output_counts=powered["output"])
            # Even a one-count error at each AS5600 endpoint is under the
            # board's 40% short-reversal allowance over a six-count leg.
            retained=sign*final["motor_counts"]>=LEG_COUNTS*ticks and sign*final["output_counts"]>=LEG_COUNTS
            if retained and powered["motor"]>max(8,4*motor_noise) and powered["output"]>=2:
                qualified=True
                attempt["state"]="verified"
                break
            if sign*final["motor_counts"]>budget*ticks and sign*final["output_counts"]<2:
                raise ValueError("Motor travelled through the expected output range while the output encoder stayed unresolved.")
        if not qualified:
            if retained:
                attempt["state"]="insufficient_powered_response"
                raise ValueError(f"Released travel reached {LEG_COUNTS} counts in direction {sign:+d}, but movement "
                                 f"during applied PWM was insufficient (motor ticks: {powered['motor']}, "
                                 f"output counts: {powered['output']}). Used {len(report['pulses'])} of {MAX_PULSES} allowed pulses.")
            attempt["state"]="insufficient_travel"
            if (leg==0 and not report.get("reversed_start") and len(report["pulses"])<MAX_PULSES
                    and not progressing(report["pulses"][start:])):
                # Try the other phase once after repeated release without progress.
                report["reversed_start"]=True
                endpoints=[rest]
                directions=(-sign,sign)
                continue
            raise ValueError(f"The bounded direct pulses did not produce enough retained travel in direction {sign:+d}. "
                             f"After {attempt['pulses']} pulses: {attempt['motor_ticks']:+g} motor ticks "
                             f"({attempt['motor_ticks']/ticks:+.2f} output counts), output {attempt['output_counts']:+g} counts. "
                             f"Both shafts need {LEG_COUNTS} counts in the commanded direction. "
                             f"Used {len(report['pulses'])} of {MAX_PULSES} allowed pulses.")
        endpoints.append(rest)
        report["positions"].append(detail.copy())
        report["moves"].append(final)
        mismatch=encoder_health.incompatible_gear_ratio(report["moves"])
        if mismatch:raise ValueError(mismatch)
    # The next operation may choose its own approach. Check its available room
    # at the real final pose, without energizing to return to an exact coordinate.
    tail=[r for r in rest if 0<=drive_range.delta(rest[-1]["tick"],r["tick"])<=600_000]
    report["handoff"]=drive_range.released_launch(tail,travel=(run.lo,run.hi),reserve=budget)
    positions=[checked_output(run,row,budget) for row in tail]
    registers=guard.read(0,66)
    stopped=int.from_bytes(registers[56:58],"little")
    rotor_pose=motor_position(rest[-1])
    measured=(encoder_health.endpoint(rest,"output_raw")-run.output_zero)%4096
    if (len(registers)!=66 or registers[33] or registers[40] or registers[65] or
            abs(stopped-measured)>1 or
            min(stopped-run.lo,run.hi-stopped,rotor_pose-run.lo,run.hi-rotor_pose)<budget):
        raise ValueError("Servo release, native pose or travel reserve changed after the encoder check.")
    report["handoff"].update(motor_tick=rest[-1]["motor_tick"],motor_phase=rest[-1]["motor_raw"],
                             native_readback=stopped,canonical_output_counts=[min(positions),max(positions)],
                             motor_output_counts=rotor_pose,torque=0)
    encoder_health.assess_moves(report,endpoints,directions)
