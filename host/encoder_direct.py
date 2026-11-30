"""Check the bare board-1 encoder pair using released poses and timed direct PWM."""
import struct

import device
import drive_range
import encoder_health
from bare_sweep import verify_released_rest


def supported(run):
    dev=getattr(run.session,"devices",{}).get(run.node,{})
    return (getattr(run,"fixture",None)=="bare" and dev.get("uid")==getattr(run,"uid",None) and
            (dev.get("board"),dev.get("motor"),dev.get("output"),dev.get("timed"))==(1,1,2,2) and
            bool(dev.get("caps",0)&16) and dev.get("clock")==device.TICK_HZ)


def pulsed_rows(zero,rows,status,guard,sign,level):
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
    start=(deadline-drive_range.PULSE_MS*6000)&device.MASK
    if not 0<=drive_range.delta(edge,start)<drive_range.PULSE_MS*6000:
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


def qualify(run,report,rest):
    from drive_range import released_pulse
    ticks=drive_range.MOTOR_COUNTS_PER_OUTPUT_COUNT
    # Archived 50 ms pulses reached 6.12 output-equivalent counts by the first
    # 10–15 ms after expiry. Enforce the entire eight-count budget through rest.
    budget=8
    level=min(run.cap,60)
    reference=rest[-1]
    def motor_position(row):
        return reference["native"]+drive_range.delta(row["rotor"],reference["rotor"])/ticks
    sign=1 if run.hi-reference["native"]>=reference["native"]-run.lo else -1
    directions=(sign,-sign)
    report.update(method="timed_direct_pwm",pulse_ms=drive_range.PULSE_MS,pwm_ceiling=level,
                  excursion_limit_counts=budget,positions=[],pulses=[],moves=[])
    endpoints=[rest]
    for leg,sign in enumerate(directions):
        label="encoder-health-"+("high" if sign>0 else "low")
        launch=endpoints[-1]
        for index in range(4):
            # Start gently and escalate only on a subsequent, separately verified release.
            duty=min(level,40) if index==0 and leg==0 else level
            detail=dict(direction=sign,requested_physical_pwm=sign*duty,leg=leg+1,attempt=index+1)
            report["pulses"].append(detail)
            run.progress("encoders",leg+1,3,"Checking both encoder directions with timed direct PWM")
            base=rest[-1]
            motor_noise=drive_range.start_noise_limit(run.metrics)
            def before(guard,zero):
                tail=[r for r in rest if 0<=drive_range.delta(base["tick"],r["tick"])<=600_000]
                drive_range.start_evidence(tail,motor_noise)
                drive_range.released_launch(tail,travel=(run.lo,run.hi),reserve=budget)
                if (zero["applied_pwm"] or (zero["pwm_seq"],zero["pwm_tick"])!=(base["pwm_seq"],base["pwm_tick"]) or
                    abs(drive_range.delta(zero["rotor"],base["rotor"]))>motor_noise or
                    abs(encoder_health.difference(zero["output_raw"],base["output_raw"],4096))>1 or
                    abs(zero["native"]-base["native"])>1 or
                    min(guard.origin-run.lo,run.hi-guard.origin,zero["native"]-run.lo,run.hi-zero["native"])<budget):
                    raise ValueError("The released shaft or travel reserve changed before the encoder pulse.")
                if guard.errors!=report["baseline_errors"]:
                    raise ValueError("Encoder errors increased before the pulse.")
                rotor_pose=motor_position(zero)
                if min(rotor_pose-run.lo,run.hi-rotor_pose)<budget:
                    raise ValueError("Motor travel since the first released pose leaves insufficient pulse reserve.")
                detail.update(start_native=zero["native"],start_motor_output_counts=rotor_pose)

            def observe(guard,row):
                dm=drive_range.delta(row["rotor"],base["rotor"])
                do=encoder_health.difference(row["output_raw"],base["output_raw"],4096)
                detail.update(last_motor_ticks=dm,last_output_counts=do)
                for axis,travel in (("motor",drive_range.delta(row["rotor"],launch[-1]["rotor"])),
                                    ("output",encoder_health.difference(row["output_raw"],launch[-1]["output_raw"],4096))):
                    report["sensors"][axis].setdefault("observed_by_drive_direction",{})[
                        "positive" if sign>0 else "negative"]=travel
                if row["rotor"]%16384!=row["motor_raw"] or not run.lo<=row["native"]<=run.hi:
                    raise ValueError("Encoder phase or actual output travel was inconsistent during a direct pulse.")
                if not run.lo<=motor_position(row)<=run.hi:
                    raise ValueError("Motor travel since the first released pose exceeded the armed range.")
                if abs(dm)>budget*ticks or abs(do)>budget:
                    raise ValueError("Direct encoder pulse exceeded its total travel budget including coast.")
                for axis,travel,noise in (("motor",dm,max(8,4*motor_noise)),("output",do,1)):
                    if sign*travel < -noise:
                        report["sensors"][axis].update(state="fault",reason=f"{axis.title()} encoder moved opposite to the verified drive direction.")
                        raise ValueError(report["sensors"][axis]["reason"])
            segment=f"{label}-pulse-{index+1}"
            guard,zero,rows,status=released_pulse(run,duty,sign,drive_range.PULSE_MS,segment,before=before,observe=observe)
            driven,coast=pulsed_rows(zero,rows,status,guard,sign,duty)
            # The last powered observation bounds coast even if the first released
            # USB frame arrives late. All travelled samples also obey the launch budget.
            end=driven[-1]
            detail.update(segment=segment,lease_native=end["native"],motor_ticks=end["rotor"],
                          tick=end["tick"],bracket_ticks=0,applied_pwm=sign*duty)
            rest=verify_released_rest(guard,detail,segment,pulse_status=status,coast_limit=budget,
                                      initial=coast,observe=observe)
            final=encoder_health.measured_move(sign,launch,rest)
            detail.update(stopped_native=encoder_health.endpoint(rest,"native"),stopped_motor=encoder_health.endpoint(rest,"rotor"),
                          signed_leg_motor_counts=final["motor_counts"],signed_leg_output_counts=final["output_counts"])
            # Even a one-count error at each AS5600 endpoint is under the
            # board's 40% short-reversal allowance over a six-count leg.
            if sign*final["motor_counts"]>=6*ticks and sign*final["output_counts"]>=6:
                break
            if sign*final["motor_counts"]>budget*ticks and sign*final["output_counts"]<2:
                raise ValueError("Motor travelled through the expected output range while the output encoder stayed unresolved.")
        else:
            raise ValueError("Four released encoder pulses did not resolve six output counts on both shafts in this direction.")
        endpoints.append(rest)
        report["positions"].append(detail.copy())
        report["moves"].append(final)
        mismatch=encoder_health.incompatible_gear_ratio(report["moves"])
        if mismatch:raise ValueError(mismatch)
    # The next operation may choose its own approach. Check its available room
    # at the real final pose, without energizing to return to an exact coordinate.
    tail=[r for r in rest if 0<=drive_range.delta(rest[-1]["tick"],r["tick"])<=600_000]
    report["handoff"]=drive_range.released_launch(tail,travel=(run.lo,run.hi),reserve=budget)
    registers=guard.read(0,66)
    stopped=int.from_bytes(registers[56:58],"little")
    rotor_pose=motor_position(rest[-1])
    if (len(registers)!=66 or registers[33] or registers[40] or registers[65] or
            abs(stopped-encoder_health.endpoint(rest,"native"))>1 or
            min(stopped-run.lo,run.hi-stopped,rotor_pose-run.lo,run.hi-rotor_pose)<budget):
        raise ValueError("Servo release, native pose or travel reserve changed after the encoder check.")
    report["handoff"].update(motor_tick=rest[-1]["motor_tick"],motor_phase=rest[-1]["motor_raw"],
                             native_readback=stopped,motor_output_counts=rotor_pose,torque=0)
    encoder_health.assess_moves(report,endpoints,directions)
