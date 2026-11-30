"""Bare-shaft direct-PWM working range, measured on the addressed servo at rest."""
import math
from itertools import groupby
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
MOTOR_CPR = 16384
ROTOR_PHASE_SECTOR = MOTOR_CPR // 16


def delta(a,b):
    return (a-b+2**31) % 2**32-2**31


class UnsettledStart(RangeRejected):
    """The released motor has not demonstrated a usable stationary initial state."""


class LaunchPositionMiss(UnsettledStart):
    """A new released measurement by itself cannot fix a launch outside the experiment."""


def start_noise_limit(metrics):
    measured=metrics.get('encoder_health',{}).get('sensors',{}).get('motor',{}).get('stationary_span_counts')
    if measured is None:
        values=[r['noise_counts'] for r in metrics.get('drive_range',{}).get('probes',[]) if 'noise_counts' in r]
        measured=statistics.median(values) if values else 0
    return min(24,max(1,math.ceil(measured)))


def start_evidence(rows,limit):
    if len(rows)<5 or any(int(r['applied_pwm']) for r in rows):
        raise UnsettledStart('No stationary zero-effort motor window before identification.')
    initial=rows[0]
    times=[]
    positions=[]
    for r in rows:
        if (int(r['pwm_seq']),int(r['pwm_tick']))!=(int(initial['pwm_seq']),int(initial['pwm_tick'])):
            raise UnsettledStart('The PWM edge changed during the released starting window.')
        t=delta(int(r['motor_tick']),int(initial['motor_tick']))
        position=delta(int(r['rotor']),int(initial['rotor']))
        if int(r['rotor'])%16384!=int(r['motor_raw']) or not 0<=delta(int(r['tick']),int(r['motor_tick']))<=60_000:
            raise UnsettledStart('Inconsistent or stale motor acquisition before identification.')
        if times and t==times[-1] and position==positions[-1]:
            continue
        if times and not 0<t-times[-1]<=90_000:
            raise UnsettledStart('Motor acquisition clock did not advance continuously before identification.')
        times.append(t)
        positions.append(position)
    span=max(positions)-min(positions)
    if len(times)<5 or times[-1]<360_000 or span>limit:
        raise UnsettledStart(f'Motor rest needs 60 ms within {limit} MT6701 counts. Observed {times[-1]/6000:.1f} ms and {span} counts.')
    return dict(motor_phase=int(rows[-1]['motor_raw']),motor_tick=int(rows[-1]['motor_tick']),
                output_raw=int(rows[-1]['output_raw']),native=int(rows[-1]['native']),unique=len(times),
                stationary_ms=times[-1]/6000,motor_span_counts=span,limit_counts=limit,
                motor_speed_counts_s=(positions[-1]-positions[0])*device.TICK_HZ/times[-1])


def start_edge_delay(idle,row):
    delay=delta(int(row['pwm_tick']),int(idle['motor_tick']))
    sample_gap=delta(int(row['motor_tick']),int(idle['motor_tick']))
    advance=(int(row['pwm_seq'])-int(idle['pwm_seq']))&device.MASK
    if advance!=1 or not 0<=delay<=device.TICK_HZ*.032 or not int(row['applied_pwm']):
        raise UnsettledStart(f'First PWM edge after rest: {delay*1000/device.TICK_HZ:.2f} ms (limit 32 ms), '
                             f'{advance} edges (expected one), applied PWM {int(row["applied_pwm"])}.')
    if not 0<=sample_gap<=device.TICK_HZ*.015:
        raise UnsettledStart(f'Motor sample interval from rest to the first PWM edge: '
                             f'{sample_gap*1000/device.TICK_HZ:.2f} ms (limit 15 ms).')
    return 1000*delay/device.TICK_HZ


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
        counts=", ".join(str(len(w)) for w in windows)
        raise SparseProbe(f"Motor samples did not cover all three parts of the {PULSE_MS} ms threshold pulse. "
                          f"Observed {counts} distinct readings at 9–23, 23–37 and 37–50 ms. "
                          "Each interval needs two. This probe cannot establish motor response.")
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


def phase_separation(a,b):
    return abs((a-b+MOTOR_CPR//2)%MOTOR_CPR-MOTOR_CPR//2)


def threshold_start(run,level,sign,repeat,label):
    probes=run.metrics['drive_range']['probes']
    # A central interval one motor turn wide lets either offset select a rotor
    # phase. Retain clearance for the largest observed pulse plus one output code.
    half_turn=math.ceil(MOTOR_CPR/(2*MOTOR_COUNTS_PER_OUTPUT_COUNT))
    clearance=1+max((p['start_excursion_counts'] for p in probes),default=0)
    bounds=max(run.lo+clearance,run.center-half_turn),min(run.hi-clearance,run.center+half_turn)
    goal=run.center+{3:3,4:-3}.get(repeat,0)
    if not bounds[0]<=goal<=bounds[1]:
        raise RangeRejected('The threshold approach has insufficient measured travel clearance.')
    previous=None
    if repeat==4:
        previous=next((p for p in reversed(probes) if (p['level'],p['physical_sign'],p['repeat'])==(level,sign,3)),None)
        if previous is None:
            raise RangeRejected('The first offset rotor phase is missing for this direction.')
    for target in dict.fromkeys((goal,bounds[0]) if previous else (goal,)):
        run.recenter(target,launch_interval=bounds,force_move=repeat>=3)
        for observation in (1,2):
            suffix='-rest' if observation==1 else '-rest-recheck'
            rows=encoder_health.rest_frames(run,label+suffix,.16)
            end=rows[-1]['tick'] if rows else 0
            tail=[r for r in rows if 0<=delta(end,r['tick'])<=device.TICK_HZ*.080]
            try:
                motor=start_evidence(tail,24)
                released_launch(tail,travel=(run.lo,run.hi),reserve=clearance)
                break
            except UnsettledStart:
                if observation==2:
                    raise
        _,noise=stationary(rows)
        if previous is None or phase_separation(motor['motor_phase'],previous['start_motor_raw'])>=ROTOR_PHASE_SECTOR+noise+previous['noise_counts']:
            return rows,noise,target,bounds,previous
    raise RangeRejected('The offset approaches did not produce two released rotor phases a full 22.5° sector apart.')


def probe(run,level,sign,repeat,attempt=1):
    label=f"threshold-{level}-{sign:+d}-{repeat}-attempt-{attempt}"
    rest,noise,start_goal,bounds,previous=threshold_start(run,level,sign,repeat,label)
    # PWM sent through the native A5 direct-drive register has the opposite
    # sign to the board-1 timer differential and the MT6701 positive direction.
    command=-sign*level
    with run.arm() as guard:
        guard.segment=label
        check=guard.sample(label+"-zero","",0)
        if check["applied_pwm"] or abs(delta(check["rotor"],rest[-1]["rotor"]))>max(8,4*noise+4):
            raise RangeRejected("The released rotor moved before the threshold pulse.")
        if not bounds[0]<=min(guard.origin,check['native'])<=max(guard.origin,check['native'])<=bounds[1]:
            raise RangeRejected('The released output moved outside the threshold approach interval before PWM.')
        separation=phase_separation(check['motor_raw'],previous['start_motor_raw']) if previous else None
        if previous and separation<ROTOR_PHASE_SECTOR+noise+previous['noise_counts']:
            raise RangeRejected('The final rotor acquisition did not confirm the offset phase separation before PWM.')
        guard.seq+=1
        status=guard._command(struct.pack("<BIHhH",3,guard.token,guard.seq,command,PULSE_MS),3)
        pulse_io=guard.guard_io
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
    # Measure the output excursion from the released origin, including the
    # sampled coast after the 50 ms pulse. Use native counts in the ARM frame.
    result["start_excursion_counts"]=max(abs(row["native"]-guard.origin) for row in samples)
    result["repeat"]=repeat
    result["start_goal_counts"]=start_goal
    result["start_native_counts"]=check["native"]
    result["start_output_tick"]=check["output_tick"]
    result['start_motor_raw']=check['motor_raw']
    result['start_motor_tick']=check['motor_tick']
    if previous:
        result['offset_phase_separation_counts']=separation
    if isinstance(pulse_io,dict):
        result["pulse_write_ms"]=(pulse_io["host_write_end_ns"]-pulse_io["host_write_start_ns"])/1e6
        result["status_read_ms"]=(pulse_io["host_read_end_ns"]-pulse_io["host_read_start_ns"])/1e6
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
            for repeat in (1,2,3,4):
                if repeat==3:
                    if level==cap or not all(r["working"] for group in passed.values() for r in group):
                        break
                    report["max_probes"]+=4
                for sign in ((1,-1) if repeat%2 else (-1,1)):
                    report.update(current_pwm=level,physical_sign=sign,repeat=repeat)
                    run.progress("range",len(report["probes"]),report["max_probes"],
                                 f"Direct-PWM motion threshold · {level} PWM, {directions[sign]}, repeat {repeat}")
                    for attempt in (1,2):
                        try:
                            measured=probe(run,level,sign,repeat,attempt)
                            break
                        except (SparseProbe, PulseExpired) as exc:
                            report.setdefault("discarded_probes",[]).append(
                                dict(level=level,sign=sign,repeat=repeat,attempt=attempt,reason=str(exc)))
                            save(report)
                            if attempt==2:
                                raise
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
                      reason="Both directions sustained motion at the lower limit in four starts each, including offset starts, and twice each at the ceiling.")
        return levels[::-1]
    except RangeRejected as error:
        report.update(state="rejected",reason=str(error))
        raise
    finally:
        save(report)


def longest_plateau(signs,dwell_ms):
    if dwell_ms not in (28,84) or not signs or any(s not in (-1,1) for s in signs):
        raise ValueError('Invalid identification pulse schedule.')
    return dwell_ms*max(sum(1 for _ in group) for _,group in groupby(signs))


def required_plateau_room(report,plateau_ms=84):
    """Travel for the longest commanded plateau followed by a full device lease."""
    if not isinstance(report,dict) or report.get("state")!="qualified" or not report.get("levels"):
        return None
    largest=max(report["levels"])
    peaks=[max(r["late_increments_motor_counts"]) for r in report["probes"] if r["level"]==largest and r["working"]]
    if len(peaks)!=4 or any(not math.isfinite(v) or v<=0 for v in peaks):
        return None
    return 2*max(peaks)/MOTOR_COUNTS_PER_OUTPUT_COUNT*(plateau_ms+60)/14+3


def extended_safe(report,level,room):
    reserve=required_plateau_room(report)
    return reserve is not None and level in report["levels"] and room>=reserve


def launch_interval(report,level,center,low,high,plateau_ms=84):
    """Allow a full measured plateau and its remaining hardware lease in either direction."""
    reserve=required_plateau_room(report,plateau_ms)
    if reserve is None or level not in report["levels"]:
        return None
    margin=math.ceil(reserve)
    left,right=low+margin,high-margin
    return (left,right) if left<=center<=right else None


def released_launch(rows,*,travel,reserve):
    """Prove stationary output and travel room in the same released window as motor rest."""
    positions=[r["native"] for r in rows]
    ticks=[delta(r["output_tick"],rows[0]["output_tick"]) for r in rows]
    if (any(not 0<=delta(r["tick"],r["output_tick"])<=60_000 for r in rows)
            or any(not 0<=b-a<=90_000 for a,b in zip(ticks,ticks[1:]))
            or any(a==b and p!=q for a,b,p,q in zip(ticks,ticks[1:],positions,positions[1:]))
            or len(set(ticks))<5 or ticks[-1]<270_000):
        raise UnsettledStart("The released output encoder did not supply continuous fresh launch-position observations.")
    lower,upper=min(positions),max(positions)
    if upper-lower>1:
        raise UnsettledStart(f"Released output spanned {upper-lower} counts before PWM (limit one).")
    if reserve is None or not math.isfinite(reserve) or reserve<=0:
        raise ValueError("The qualified pulse travel reserve is missing.")
    room=min(lower-travel[0],travel[1]-upper)
    if room<reserve:
        raise LaunchPositionMiss(f"Released output {lower}–{upper} leaves {room} counts of travel. "
                                 f"PWM requires {reserve:.2f} counts.")
    margin=math.ceil(reserve)
    return dict(launch_interval_counts=[travel[0]+margin,travel[1]-margin],released_output_counts=[lower,upper],
                output_stationary_ms=ticks[-1]/6000,minimum_travel_remaining_counts=room,required_travel_counts=reserve)


def park_evidence(rows,travel,reserve,motor_noise):
    if not rows:
        raise UnsettledStart("No observations after torque release at parking.")
    if (any(r['applied_pwm'] for r in rows) or len({(r['pwm_seq'],r['pwm_tick']) for r in rows})!=1 or
            len({(r['motor_errors'],r['output_errors']) for r in rows})!=1):
        raise ValueError("Drive effort or encoder errors occurred during released parking.")
    # The shaft may coast initially. Score both encoders in the same final 100 ms.
    end=rows[-1]['tick']
    tail=[r for r in rows if 0<=delta(end,r['tick'])<=device.TICK_HZ*.100]
    evidence=start_evidence(tail,motor_noise)
    evidence.update(released_launch(tail,travel=travel,reserve=reserve))
    return evidence


def capture_window(report,center,radius,max_radius,requested):
    # Centering allows two counts of residual. Device travel checks stay active
    # on every pulse and during the last lease if host communication stops.
    room=required_plateau_room(report)
    required=math.ceil(room)+2 if room is not None else None
    longer=requested=="extended" and required is not None and required<=max_radius
    chosen=max(radius,required) if longer else radius
    window=dict(requested_mode=requested,mode="extended" if longer else "standard",
                low=center-chosen,high=center+chosen,required_radius_counts=required,
                available_radius_counts=max_radius)
    if longer:
        peak=max(report["levels"])
        offsets=[probe.get("start_excursion_counts") for probe in report["probes"] if probe["level"]==peak and probe["working"]]
        if len(offsets)==4 and all(type(v) is int and 0<=v<=4095 for v in offsets):
            # A released shaft can coast after centering. The actual ARM origin
            # is still checked for every long block, even with this allowance.
            chosen=max(chosen,min(max_radius,required+max(offsets)))
            window.update(low=center-chosen,high=center+chosen,probe_excursion_counts=max(offsets))
    return window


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
