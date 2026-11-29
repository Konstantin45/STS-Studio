"""Bare-shaft direct-PWM working range, measured on the addressed servo at rest."""
import statistics
import struct
import time

import device
import encoder_health
from calibration_motion import PulseExpired


class RangeRejected(ValueError):
    """The direct drive could not demonstrate a usable range."""


class SparseProbe(RangeRejected):
    """The motor stopped on its hardware deadline but a measurement window was missed."""


PULSE_MS = 50
MOTOR_COUNTS_PER_OUTPUT_COUNT = 4 * 345


def delta(a,b):
    return (a-b+2**31) % 2**32-2**31


def stationary(rest):
    end=rest[-1]["motor_tick"]
    tail={r["motor_tick"]:r for r in rest if 0<=delta(end,r["motor_tick"])<=device.TICK_HZ*.080}
    values=list(tail.values())
    if len(values)<5 or delta(end,values[0]["motor_tick"]) < device.TICK_HZ*.045:
        raise RangeRejected("Insufficient independent motor readings before the threshold pulse.")
    ref=values[0]["rotor"]
    displacements=[delta(r["rotor"],ref) for r in values]
    noise=max(displacements)-min(displacements)
    if (noise>24 or any(r["applied_pwm"] for r in values) or
            any((r["motor_errors"],r["output_errors"])!=(values[0]["motor_errors"],values[0]["output_errors"]) for r in values)):
        raise RangeRejected("The released rotor did not settle before the direct-PWM probe.")
    return ref+statistics.median(displacements),noise


def assess(rest,rows,level,sign):
    origin,noise=stationary(rest)
    ticks={}
    first_edge=None
    for row in rows:
        if row["applied_pwm"]==0:
            continue
        if row["applied_pwm"]!=sign*level:
            raise RangeRejected("Applied PWM direction or amplitude differed from the probe.")
        if first_edge is None:
            first_edge=row["pwm_tick"]
        if row["pwm_tick"]!=first_edge:
            raise RangeRejected("Direct PWM changed during a threshold probe.")
        ms=delta(row["motor_tick"],first_edge)*1000/device.TICK_HZ
        if 0<=ms<=PULSE_MS:
            ticks[row["motor_tick"]]=(ms,sign*delta(row["rotor"],origin))
    windows=[[(ms,x) for ms,x in ticks.values() if lo<=ms<hi]
             for lo,hi in ((9,23),(23,37),(37,50.01))]
    if any(len(w)<2 for w in windows):
        raise SparseProbe("Motor samples did not cover all three parts of the threshold pulse.")
    a,b,c=[statistics.median(x for _,x in window) for window in windows]
    threshold=max(8.,4*noise+4.)
    increments=[b-a,c-b]
    moved=max(a,b,c)>threshold
    # This fit observes the motor. Each late interval must resolve continued
    # movement above the stationary motor noise even below one output code.
    working=moved and min(increments)>threshold
    return dict(level=level,physical_sign=sign,start_motor_raw=rest[-1].get("motor_raw"),
                displacement_motor_counts=c,exceeds_one_output_code=c>=MOTOR_COUNTS_PER_OUTPUT_COUNT,
                late_increments_motor_counts=increments,noise_counts=noise,moved=moved,working=working,
                observed_ms=[min(t[0] for t in ticks.values()),max(t[0] for t in ticks.values())])


def probe(run,level,sign,repeat,attempt=1):
    label=f"threshold-{level}-{sign:+d}-{repeat}-attempt-{attempt}"
    run.recenter()
    rest=encoder_health.rest_frames(run,label+"-rest",.16)
    _,noise=stationary(rest)
    # PWM sent through the native A5 direct-drive register has the opposite
    # sign to the board-1 timer differential and the MT6701 positive direction.
    command=-sign*level
    with run.arm() as guard:
        check=guard.sample(label+"-zero","",0)
        if check["applied_pwm"] or abs(delta(check["rotor"],rest[-1]["rotor"]))>max(8,4*noise+4):
            raise RangeRejected("The released rotor moved before the threshold pulse.")
        guard.seq+=1
        status=guard._command(struct.pack("<BIHhH",3,guard.token,guard.seq,command,PULSE_MS),3)
        deadline=struct.unpack_from("<I",status,16)[0]
        samples=[]
        stop_by=time.monotonic()+.35
        while time.monotonic()<stop_by:
            row=guard.sample(label,"",command)
            samples.append(row)
            if delta(row["tick"],deadline)>=device.TICK_HZ//100:
                break
        end=guard.read(0xa5,32)
        if (end[:4]!=b"SM\x01\x00" or int.from_bytes(end[4:8],"little")!=guard.token or
                end[10:12]!=bytes((4,2)) or guard.read(40,1)!=b"\0"):
            raise RangeRejected("The servo did not confirm the expected timed release after the threshold pulse.")
    result=assess(rest,samples,level,sign)
    result["repeat"]=repeat
    return result


def measure(run,save):
    cap=min(60,run.cap)
    steps=sorted({*range(10,cap+1,5),cap})
    directions={1:"positive",-1:"negative"}
    onset={v:None for v in directions.values()}
    sustained=dict(onset)
    report=dict(state="measuring",pwm_ceiling=cap,pulse_ms=PULSE_MS,max_probes=4*len(steps),motor_threshold_pwm=onset,
                working_threshold_pwm=sustained,working_pwm=None,levels=[],probes=[],reason="")
    run.metrics["drive_range"]=report
    save(report)
    common_floor=None
    try:
        for level in steps:
            # Once the lower bound is proved, corroborate it at the independent upper bound.
            if level!=cap and common_floor is not None:
                continue
            passed={s:[] for s in directions}
            for repeat in (1,2):
                for sign in ((1,-1) if repeat==1 else (-1,1)):
                    report.update(current_pwm=level,physical_sign=sign,repeat=repeat)
                    run.progress("range",len(report["probes"]),report["max_probes"],
                                 f"Direct-PWM motion threshold · {level} PWM, {directions[sign]}, repeat {repeat}")
                    try:
                        measured=probe(run,level,sign,repeat)
                    except (SparseProbe, PulseExpired) as exc:
                        report.setdefault("discarded_probes",[]).append(dict(level=level,sign=sign,repeat=repeat,reason=str(exc)))
                        save(report)
                        measured=probe(run,level,sign,repeat,attempt=2)
                    report["probes"].append(measured)
                    passed[sign].append(measured)
                    save(report)
            for sign,key in directions.items():
                if onset[key] is None and all(r["moved"] for r in passed[sign]):
                    onset[key]=level
                if sustained[key] is None and all(r["working"] for r in passed[sign]):
                    sustained[key]=level
            joint_pass=all(r["working"] for pair in passed.values() for r in pair)
            if joint_pass and common_floor is None:
                common_floor=level
            if level==cap and not joint_pass:
                raise RangeRejected("Both directions must sustain motion in both repeats at the allowed PWM ceiling.")
        if common_floor is None:
            raise RangeRejected("No reproducible bidirectional working range within the allowed PWM ceiling.")
        low=common_floor
        # The independent validation splits these distinct whole PWM values into
        # three bands. Each must contain at least two measured duty levels.
        if cap-low+1<6:
            raise RangeRejected("Each of three validation bands needs at least two distinct working PWM levels.")
        count=min(30,cap-low+1)
        levels=[low+round((cap-low)*i/(count-1)) for i in range(count)]
        report.update(state="qualified",working_pwm=[low,cap],levels=levels,
                      reason="Both signed drive directions sustained repeatable motion at the measured limits.")
        return levels[::-1]
    except RangeRejected as error:
        report.update(state="rejected",reason=str(error))
        raise
    finally:
        save(report)


def extended_safe(report,level,room):
    """Require measured high-duty displacement and enough room for a renewed signed plateau."""
    if not isinstance(report,dict) or report.get("state")!="qualified" or level not in report.get("levels",[]):
        return False
    largest=max(report["levels"])
    peaks=[max(r["late_increments_motor_counts"]) for r in report["probes"] if r["level"]==largest and r["working"]]
    if len(peaks)!=4:
        return False
    # Twofold measured late rate for the plateau plus a full 60 ms lease.
    # The device separately aborts on actual travel, age, alarm or time limits.
    reserve=2*max(peaks)/MOTOR_COUNTS_PER_OUTPUT_COUNT*(84+60)/14+3
    return room>=reserve


def model_rejection(model,levels,periods):
    if model.get("validation_method")!="free_running_pwm" or not model.get("stable_on_levels"):
        return "The measured plant or its independent PWM-only predictions are invalid."
    if not all(isinstance(t,(int,float)) for t in periods) or not (.00035<=periods[0]<=.00075 and .0007<=periods[1]<=.0014):
        return "Encoder counters did not confirm the required acquisition rates."
    if set(levels)!={row["level"] for row in model["validation"]}:
        return "Held-out records do not cover every working PWM level."
    if len(model["local_response"])!=len(levels) or any(not (row["input_gain"]>0 and row["decay_per_s"]>0)
                                                        for row in model["local_response"]):
        return "The local motor response has incompatible polarity or damping within the working interval."
    if len(model["validation_bands"])!=3 or not all(b["improves_baseline"] for b in model["validation_bands"]):
        return "Held-out velocity prediction did not beat the directional baseline in every working PWM band."
    if any(r["samples"]<32 for r in model["validation"]):
        return "Too few independent held-out samples in the working interval."
    return None
