"""Bare-shaft direct-PWM working range, measured on the addressed servo at rest."""
from contextlib import contextmanager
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


class PhaseUnavailable(RangeRejected):
    """The independently released rotor phase could not be established for this PWM level."""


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
    if c < -threshold and max(increments) < -threshold:
        raise RangeRejected("The motor moved persistently opposite to the measured signed PWM in both late intervals.")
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


def check_errors(run,errors):
    pair=[errors["motor_errors"],errors["output_errors"]]
    first=run.metrics.setdefault("pwm_start_errors",pair)
    if first!=pair:
        raise RangeRejected(f"Encoder error counters changed between released PWM measurements: {first} to {pair}.")


def confirm_quiet_frame(run,label,last,noise):
    """Bracket an independent native register read by fresh quiet DS2 captures."""
    reader=run.arm()
    reader.origin=last["native"]
    reader.raw_origin=last["output_raw"]
    if reader.read(40,1)!=b"\0":
        raise RangeRejected("Torque was enabled before the released frame check.")
    def capture(side):
        sample=reader.record(reader.read(0xa1,70),label+"-frame-"+side,"",0,passive=True)
        check_errors(run,reader.errors)
        return sample
    left=capture("left")
    native=int.from_bytes(reader.read(56,2),"little")
    right=capture("right")
    if reader.read(40,1)!=b"\0" or any(r["applied_pwm"] for r in (left,right)):
        raise RangeRejected("Drive effort changed during the native-position readback.")
    positions=[(r["output_raw"]-run.output_zero)%4096 for r in (last,left,right)]
    dt=delta(right["tick"],left["tick"])
    proof=dict(segment=label,register_native=native,canonical=positions,raw=[r["output_raw"] for r in (left,right)],
               before_tick=left["tick"],after_tick=right["tick"],elapsed_ticks=dt)
    run.metrics["last_released_frame_check"]=proof
    if (not 0<dt<=180_000 or not 0<delta(left["tick"],last["tick"])<=600_000
            or any(not 0<delta(right[k],left[k])<=180_000 or not 0<delta(left[k],last[k])<=600_000
                   for k in ("motor_tick","output_tick"))
            or any(not 0<=delta(r["tick"],r[k])<=60_000 for r in (left,right) for k in ("motor_tick","output_tick"))
            or any((r["pwm_seq"],r["pwm_tick"])!=(last["pwm_seq"],last["pwm_tick"]) for r in (left,right))
            or any(abs(delta(r["rotor"],last["rotor"]))>noise for r in (left,right))
            or max(positions)-min(positions)>1):
        raise UnsettledStart("The encoders did not remain quiet and fresh across the native register read. "
                             f"AS positions {positions}, native {native}, bracket {dt/6000:.1f} ms.")
    if max(abs(native-p) for p in positions[1:])>1 or not run.lo<=native<=run.hi:
        raise RangeRejected(f"Released native position {native} disagrees with the fresh bracket {positions[1:]}, "
                            f"travel [{run.lo}, {run.hi}].")
    proof["verified"]=True
    return proof


def measured_rest(run,label):
    for attempt in (1,2):
        rows=encoder_health.rest_frames(run,label if attempt==1 else label+"-recheck",.16)
        for row in rows:
            check_errors(run,row)
        if not rows:
            raise UnsettledStart("No released encoder observations before PWM.")
        end=rows[-1]["tick"]
        tail=[r for r in rows if 0<=delta(end,r["tick"])<=device.TICK_HZ*.080]
        try:
            rest=start_evidence(tail,24)
            lower,upper,_=released_position(tail)
            if lower<run.lo or upper>run.hi:
                raise RangeRejected("The released position is outside the approved travel.")
            rest["released_output_counts"]=[lower,upper]
            _,noise=stationary(rows)
            if run.metrics.get("drive_range",{}).get("capture_window",{}).get("origin_policy")=="released_native_v2":
                rest["native_bracket"]=confirm_quiet_frame(run,label,rows[-1],start_noise_limit(run.metrics))
            return rows,rest,noise
        except UnsettledStart:
            if attempt==2:
                raise


def in_launch(rest,bounds,previous,noise):
    lower,upper=rest["released_output_counts"]
    if not bounds[0]<=lower<=upper<=bounds[1]:
        return False
    return (previous is None or phase_separation(rest["motor_phase"],previous["start_motor_raw"])
            >=ROTOR_PHASE_SECTOR+noise+previous["noise_counts"])


def prepare_launch(run,bounds,label,*,previous=None,initial=None,phase_level=None):
    """Use the achieved released pose, then bounded, independently recorded direct pulses only if needed."""
    low,high=bounds
    if not run.lo<=low<=high<=run.hi:
        raise RangeRejected("The released launch interval lies outside the approved working arc.")
    rows,rest,noise=initial or measured_rest(run,label+"-rest")
    attempts=run.metrics.setdefault("pwm_preparation",[])
    probes=run.metrics["drive_range"]["probes"]
    slow_phase_pulses=0
    for index in range(13):
        if in_launch(rest,bounds,previous,noise):
            return rows,noise,rest["native"]
        observed_low,observed_high=rest["released_output_counts"]
        phase_only=previous is not None and low<=observed_low<=observed_high<=high
        if phase_only and (slow_phase_pulses>=2 or index==12):
            separation=phase_separation(rest["motor_phase"],previous["start_motor_raw"])
            raise PhaseUnavailable(f"The released positions are {separation} motor counts apart; "
                                   f"the independent phase requires {ROTOR_PHASE_SECTOR+noise+previous['noise_counts']:.0f}.")
        if index==12:
            raise RangeRejected(f"Direct preparation stopped after 12 pulses at {rest['native']}; "
                                f"the required launch interval {low} to {high} or independent rotor phase was not reached.")
        pos=rest["native"]
        # Favor a movement into the middle. If only phase separation is needed,
        # use the side with available native room. The phase is measured again afterwards.
        direction=1 if pos<(low+high)/2 else -1
        # Within an approved interval a separately verified motor displacement can
        # shift rotor phase even below one output count. Reserve space on both sides.
        # For output repositioning require measured output motion in the intended direction.
        choices=[p for p in probes if p["working"] and p["physical_sign"]==direction
                 and p.get("displacement_motor_counts",0)>0
                 and (p.get("signed_output_travel_counts",0)>0 or phase_only)]
        if not choices and phase_only:
            raise PhaseUnavailable("No measured direct pulse in this direction can establish the independent rotor phase.")
        if not choices:
            raise RangeRejected(f"No measured direct pulse in direction {direction:+d} has demonstrated both "
                                f"motor and output travel for preparation from {pos} into {low} to {high}.")
        strongest=max(p["level"] for p in choices)
        # A phase change needs only a fraction of a motor turn. For a larger transit,
        # use the strongest recorded working pulse; within the interval use the smallest.
        level=strongest if pos<low or pos>high else min(p["level"] for p in choices)
        if phase_only and any(p["level"]==phase_level for p in choices):
            # Use the current candidate, already sustained in this direction.
            level=phase_level
        matched=[p for p in choices if p["level"]==level]
        excursion=max(p["start_excursion_counts"] for p in matched)
        earlier=[a["released_excursion_counts"] for a in attempts if a.get("physical_sign")==direction
                 and a.get("level")==level and "released_excursion_counts" in a]
        reserve=2+2*max([excursion,*earlier])
        room=run.hi-pos if direction>0 else pos-run.lo
        if phase_only:
            room=min(pos-run.lo,run.hi-pos)
        if room<reserve:
            raise RangeRejected(f"Only {room} counts of approved travel from {pos} for preparation; "
                                f"the measured direct pulse needs {reserve}.")
        target_distance=max(1,abs((low+high)/2-pos)) if not low<=pos<=high else 1
        width=max(20,min(PULSE_MS,math.ceil(PULSE_MS*min(1.,target_distance/max(1,excursion)))))
        if phase_only:
            width=PULSE_MS
        trial=dict(series=label,attempt=index+1,level=level,physical_sign=direction,width_ms=width,
                   released_start_counts=pos,start_motor_raw=rest["motor_phase"],accepted_interval_counts=list(bounds))
        attempts.append(trial)
        def before(guard,zero):
            check_errors(run,guard.errors)
            if ((zero["pwm_seq"],zero["pwm_tick"])!=(rows[-1]["pwm_seq"],rows[-1]["pwm_tick"])
                    or abs(delta(zero["rotor"],rows[-1]["rotor"]))>max(8,4*noise+4)
                    or abs(zero["native"]-pos)>1 or abs(guard.origin-pos)>1):
                raise RangeRejected("Shaft moved between the released observation and the direct preparation pulse.")
            available=run.hi-max(guard.origin,zero["native"]) if direction>0 else min(guard.origin,zero["native"])-run.lo
            if phase_only:
                available=min(available,run.hi-max(guard.origin,zero["native"]),min(guard.origin,zero["native"])-run.lo)
            if available<reserve:
                raise RangeRejected(f"New ARM origin {guard.origin} has only {available} counts for direct preparation.")
        pulse_label=f"{label}-direct-{index+1}"
        guard,zero,samples,status=released_pulse(run,level,direction,width,pulse_label,before=before)
        if not any(r["applied_pwm"]==direction*level for r in samples):
            raise RangeRejected("The preparation pulse had no measured applied drive.")
        rows,rest,noise=measured_rest(run,pulse_label+"-released")
        response=preparation_response(zero,samples,rows[-1],direction,level,noise)
        if phase_only:
            # With twelve attempts available, two negligible net displacements
            # at this phase cannot establish separation at the observed rate.
            needed=max(0,ROTOR_PHASE_SECTOR+noise+previous["noise_counts"]-
                       phase_separation(trial["start_motor_raw"],previous["start_motor_raw"]))
            negligible=abs(response["signed_motor_travel"])*max(1,12-index)<needed
            slow_phase_pulses=slow_phase_pulses+1 if negligible else 0
        else:
            slow_phase_pulses=0
        trial.update(released_end_counts=rest["native"],end_motor_raw=rest["motor_phase"],
                     **response,stop_tick=int.from_bytes(status[24:28],"little"),
                     released_excursion_counts=max([abs(r["native"]-guard.origin) for r in samples+rows]))


def preparation_response(zero,samples,released,sign,level,noise):
    """Test polarity under the applied effort separately from recoil after the device deadline."""
    limit=max(8,4*noise+4)
    driven={r["motor_tick"]:sign*delta(r["rotor"],zero["rotor"]) for r in samples if r["applied_pwm"]==sign*level}
    if len(driven)<3:
        raise RangeRejected("Fewer than three independent motor readings during direct preparation.")
    peak=0
    reverse_since=None
    for tick,travel in driven.items():
        peak=max(peak,travel)
        if travel < -limit or peak-travel>limit:
            if reverse_since is None:
                reverse_since=tick
            if delta(tick,reverse_since)>=36_000 or travel < -MOTOR_COUNTS_PER_OUTPUT_COUNT:
                raise RangeRejected("Motor travelled in the opposite direction while direct PWM was applied.")
        else:
            reverse_since=None
    rest_motor=sign*delta(released["rotor"],zero["rotor"])
    raw_output=sign*encoder_health.difference(released["output_raw"],zero["output_raw"],4096)
    if raw_output < -1 or rest_motor < -limit and (peak<=limit or rest_motor < -MOTOR_COUNTS_PER_OUTPUT_COUNT):
        raise RangeRejected("Released shafts travelled opposite the preparation drive beyond the resolved recoil allowance.")
    return dict(powered_motor_peak_ticks=peak,signed_motor_travel=rest_motor,signed_output_travel=raw_output,
                recoil_ticks=max(0,peak-rest_motor),output_advanced=raw_output>0)


def threshold_start(run,level,sign,repeat,label):
    report=run.metrics["drive_range"]
    probes=report["probes"]
    initial=measured_rest(run,label+"-rest")
    anchor=report.setdefault("threshold_anchor_counts",initial[1]["native"])
    half_turn=math.ceil(MOTOR_CPR/(2*MOTOR_COUNTS_PER_OUTPUT_COUNT))
    clearance=1+max((p["start_excursion_counts"] for p in probes),default=0)
    bounds=max(run.lo+clearance,anchor-half_turn),min(run.hi-clearance,anchor+half_turn)
    previous=None
    if repeat==4:
        previous=next((p for p in reversed(probes) if (p["level"],p["physical_sign"],p["repeat"])==(level,sign,3)),None)
        if previous is None:
            raise RangeRejected("The first offset rotor phase is missing for this direction.")
    rows,noise,achieved=prepare_launch(run,bounds,"pwm-prepare-"+label,previous=previous,initial=initial,phase_level=level)
    return rows,noise,achieved,bounds,previous


def released_pulse(run,level,physical_sign,width_ms,label,*,before=None,observe=None):
    """One addressed direct PWM interval, followed by verified device expiry and release."""
    if (type(level) is not int or not 1<=level<=min(run.cap,60) or physical_sign not in (-1,1)
            or type(width_ms) is not int or not 1<=width_ms<=60):
        raise ValueError("The direct pulse exceeds its bounded measurement conditions.")
    command=-physical_sign*level
    with run.arm() as guard:
        guard.segment=label
        zero=guard.sample(label+"-zero","",0)
        if zero["applied_pwm"]:
            raise RangeRejected("The motor was driven before the requested direct pulse.")
        if before:
            before(guard,zero)
        guard.seq+=1
        reply=guard._command(struct.pack("<BIHhH",3,guard.token,guard.seq,command,width_ms),3)
        guard.pulse_io=guard.guard_io
        deadline=struct.unpack_from("<I",reply,16)[0]
        samples=[]
        stop_by=time.monotonic()+.35
        while time.monotonic()<stop_by:
            row=guard.sample(label,"",command)
            if row["applied_pwm"] not in (0,-command):
                raise RangeRejected("The applied drive differs from the bounded signed pulse.")
            samples.append(row)
            if observe:
                observe(guard,row)
            if delta(row["tick"],deadline)>=device.TICK_HZ//100:
                break
        end=guard.read(0xa5,32)
        if (len(end)!=32 or end[:4]!=b"SM\1\0" or struct.unpack_from("<IH",end,4)!=(guard.token,guard.seq)
                or end[10:12]!=bytes((4,2)) or int.from_bytes(end[16:20],"little")!=deadline
                or not 0<=delta(int.from_bytes(end[24:28],"little"),deadline)<=12_000
                or guard.read(40,1)!=b"\0"):
            raise RangeRejected("The servo did not confirm the expected timed release of this direct pulse.")
    return guard,zero,samples,end


def probe(run,level,sign,repeat,attempt=1):
    label=f"threshold-{level}-{sign:+d}-{repeat}-attempt-{attempt}"
    rest,noise,start_goal,bounds,previous=threshold_start(run,level,sign,repeat,label)
    def before(guard,check):
        check_errors(run,guard.errors)
        if ((check["pwm_seq"],check["pwm_tick"])!=(rest[-1]["pwm_seq"],rest[-1]["pwm_tick"])
                or abs(delta(check["rotor"],rest[-1]["rotor"]))>max(8,4*noise+4)):
            raise RangeRejected("The released rotor moved before the threshold pulse.")
        if not bounds[0]<=min(guard.origin,check["native"])<=max(guard.origin,check["native"])<=bounds[1]:
            raise RangeRejected("The released output moved outside the threshold approach interval before PWM.")
        if previous and phase_separation(check["motor_raw"],previous["start_motor_raw"])<ROTOR_PHASE_SECTOR+noise+previous["noise_counts"]:
            raise PhaseUnavailable("The final rotor acquisition did not confirm the independent phase before PWM.")
    guard,check,samples,_=released_pulse(run,level,sign,PULSE_MS,label,before=before)
    pulse_io=guard.pulse_io
    result=assess(rest,samples,level,sign)
    # Measure the output excursion from the released origin, including the
    # sampled coast after the 50 ms pulse. Use native counts in the ARM frame.
    result["start_excursion_counts"]=max(abs(row["native"]-guard.origin) for row in samples)
    result["repeat"]=repeat
    result["released_start_counts"]=start_goal
    result["signed_output_travel_counts"]=sign*(samples[-1]["native"]-guard.origin)
    result["start_native_counts"]=check["native"]
    result["start_output_tick"]=check["output_tick"]
    result['start_motor_raw']=check['motor_raw']
    result['start_motor_tick']=check['motor_tick']
    if previous:
        result['offset_phase_separation_counts']=phase_separation(check['motor_raw'],previous['start_motor_raw'])
    if isinstance(pulse_io,dict):
        result["pulse_write_ms"]=(pulse_io["host_write_end_ns"]-pulse_io["host_write_start_ns"])/1e6
        result["status_read_ms"]=(pulse_io["host_read_end_ns"]-pulse_io["host_read_start_ns"])/1e6
    return result


def confirm_range_release(run):
    raw=run.check_drive_release(run.lo,run.hi)
    _,errors=device.decode_snapshot(raw)
    check_errors(run,errors)
    status=run.arm().read(0xa0,40)
    if len(status)!=40 or status[:3]!=b"DF\1" or status[9]:
        raise RangeRejected("The released controller must confirm a clear fault register before testing another PWM level.")


def measure(run,save):
    cap=min(60,run.cap)
    steps=sorted({*range(10,cap+1,5),cap})
    directions={1:"positive",-1:"negative"}
    onset={v:None for v in directions.values()}
    sustained=dict(onset)
    report=dict(state="measuring",start_method="released_direct_pwm_v1",pwm_ceiling=cap,pulse_ms=PULSE_MS,max_probes=4*len(steps),motor_threshold_pwm=onset,
                working_threshold_pwm=sustained,working_pwm=None,levels=[],probes=[],reason="")
    run.metrics["drive_range"]=report
    save(report)
    common_floor=None
    decisions=report["level_decisions"]=[]
    try:
        for level in steps:
            # Once the lower bound is proved, corroborate it at the independent upper bound.
            if level!=cap and common_floor is not None:
                continue
            passed={s:[] for s in directions}
            target_repeats=2 if level==cap else 4
            reason=None
            for repeat in range(1,target_repeats+1):
                if repeat>=3 and any(not row["working"] for group in passed.values() for row in group):
                    reason="A measured start did not sustain motion. No further phase test is needed at this PWM."
                    break
                if repeat==3:
                    report["max_probes"]+=4
                for sign in ((1,-1) if repeat%2 else (-1,1)):
                    report.update(current_pwm=level,physical_sign=sign,repeat=repeat)
                    run.progress("range",len(report["probes"]),report["max_probes"],
                                 f"Direct-PWM motion threshold · {level/10:g}% PWM, {directions[sign]}, repeat {repeat}")
                    for attempt in (1,2):
                        try:
                            measured=probe(run,level,sign,repeat,attempt)
                            break
                        except PhaseUnavailable as exc:
                            if repeat!=4 or level==cap:
                                raise
                            confirm_range_release(run)
                            reason=str(exc)
                            break
                        except (SparseProbe, PulseExpired) as exc:
                            report.setdefault("discarded_probes",[]).append(
                                dict(level=level,sign=sign,repeat=repeat,attempt=attempt,reason=str(exc)))
                            save(report)
                            if attempt==2:
                                raise
                    if reason:
                        break
                    report["probes"].append(measured)
                    passed[sign].append(measured)
                    save(report)
                    if repeat>=3 and not measured["working"] and level!=cap:
                        reason="The offset start did not sustain motion in both late intervals."
                        break
                if reason:
                    break
            joint_pass=all(len(pair)==target_repeats and all(r["working"] for r in pair) for pair in passed.values())
            decisions.append(dict(level=level,state="qualified" if joint_pass else "not_proven",reason=reason or
                ("All required signed starts sustained motion." if joint_pass else "Motion was not sustained in both directions."),
                completed={directions[sign]:len(rows) for sign,rows in passed.items()}))
            save(report)
            for sign,key in directions.items():
                if onset[key] is None and all(r["moved"] for r in passed[sign]):
                    onset[key]=level
                if sustained[key] is None and all(r["working"] for r in passed[sign]):
                    sustained[key]=level
            if joint_pass and level!=cap and common_floor is None:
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


def released_position(rows):
    """Observe the two extremes of a quiet, fresh output-encoder window."""
    if not rows:
        raise UnsettledStart("The released output encoder has no observations.")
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
    return lower,upper,ticks


def released_launch(rows,*,travel,reserve):
    """Prove travel room for a qualified waveform at the actual released pose."""
    lower,upper,ticks=released_position(rows)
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


def capture_window(report,center,radius,max_radius,requested,*,released_origins=False,free_travel=None):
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
    if released_origins and longer and max_radius>chosen:
        window.update(origin_policy="released_pose_v1",allowed_low=center-max_radius,allowed_high=center+max_radius)
    if free_travel is not None:
        low,high=free_travel
        if not 0<=low<=center<=high<=4095 or not 2*chosen<=high-low or not released_origins:
            raise ValueError("The verified single-turn travel cannot contain the requested local measurement arc.")
        anchor=max(low+chosen,min(high-chosen,center))
        window.update(origin_policy="released_native_v2",allowed_low=low,allowed_high=high,
                      low=anchor-chosen,high=anchor+chosen)
    return window


def local_window(window,observed):
    radius=(window["high"]-window["low"])//2
    low,high=window["allowed_low"],window["allowed_high"]
    if not low<=observed<=high:
        raise RangeRejected(f"Released shaft {observed} lies outside approved travel {low} to {high}.")
    center=max(low+radius,min(high-radius,observed))
    return center-radius,center+radius


@contextmanager
def capture_at_rest(run,label):
    window=run.metrics.get("drive_range",{}).get("capture_window",{})
    if window.get("origin_policy") not in ("released_pose_v1","released_native_v2"):
        yield run.center
        return
    permitted=run.lo,run.hi
    if permitted!=(window["allowed_low"],window["allowed_high"]):
        raise RangeRejected("The permitted bare-shaft travel changed before motor acquisition.")
    rows,rest,_=measured_rest(run,"pwm-prepare-origin-"+label)
    observed=rest["native"]
    if window["origin_policy"]=="released_native_v2":
        observed=(rest["output_raw"]-run.output_zero)%4096
        if abs(observed-rest["native"])>1:
            raise UnsettledStart("Canonical AS5600 position and the released native reference differ by more than one count.")
    run.lo,run.hi=local_window(window,observed)
    try:
        run.metrics.setdefault("drive_capture_windows",{})[label]=dict(observed=observed,released_native=rest["native"],
            motor_phase=rest["motor_phase"],motor_tick=rows[-1]["motor_tick"],output_tick=rows[-1]["output_tick"],
            low=run.lo,high=run.hi)
        if "native_bracket" in rest:
            run.metrics["drive_capture_windows"][label]["native_bracket"]=rest["native_bracket"]
        yield (run.lo+run.hi)//2
    finally:
        run.lo,run.hi=permitted


def block_positions(rows,zero):
    """Device observations of each independent waveform, including interior signed plateau durations."""
    a,b=rows[0],rows[-1]
    previous=None
    durations={1:[],-1:[]}
    for row in rows:
        duty=int(row["applied_pwm"])
        if not duty:
            continue
        edge=int(row["pwm_tick"])
        seq=int(row["pwm_seq"])
        if previous and edge!=previous[0] and ((seq-previous[1])&device.MASK)==1:
            durations[previous[2]].append(delta(edge,previous[0])/6000)
        previous=edge,seq,1 if duty>0 else -1
    raw_start=(int(a["output_raw"])-zero)%4096
    raw_end=(int(b["output_raw"])-zero)%4096
    return dict(canonical_start=raw_start,canonical_end=raw_end,signed_output_change=raw_end-raw_start,
                motor_phase_start=int(a["motor_raw"]),motor_phase_end=int(b["motor_raw"]),
                signed_motor_change=delta(int(b["rotor"]),int(a["rotor"])),
                interior_plateau_ms={"positive":durations[1],"negative":durations[-1]})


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
