"""Bare-shaft direct-PWM working range, measured on the addressed servo at rest."""
from contextlib import contextmanager
import math
from itertools import groupby
import statistics
import struct
import time

import device
import encoder_health
from guided_calibration import record_recovery
from calibration_motion import PulseExpired, direct_native_frame
from calibration_attempts import AcquisitionIncomplete
from acquisition_recovery import AcquisitionInterrupted


class RangeRejected(ValueError):
    """The direct drive could not demonstrate a usable range."""


class PreparationIncomplete(RangeRejected, AcquisitionIncomplete):
    """No measurement result exists because its released launch could not be prepared."""

    phase = "preparation"


class PhaseUnavailable(PreparationIncomplete):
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


class SparseRegisterRead(UnsettledStart):
    """Both encoder observations were valid but too far apart to bracket the register."""


def start_noise_limit(metrics):
    measured=metrics.get('encoder_health',{}).get('sensors',{}).get('motor',{}).get('stationary_span_counts')
    if measured is None:
        values=[r['noise_counts'] for r in metrics.get('drive_range',{}).get('probes',[]) if 'noise_counts' in r]
        measured=statistics.median(values) if values else 0
    return min(24,max(1,math.ceil(measured)))


def start_evidence(rows,limit):
    from released_condition import resolved_rest_gap
    if len(rows)<5 or any(int(r['applied_pwm']) for r in rows):
        raise UnsettledStart('No stationary zero-effort motor window before identification.')
    initial=rows[0]
    times=[]
    positions=[]
    previous=initial
    for r in rows:
        if (int(r['pwm_seq']),int(r['pwm_tick']))!=(int(initial['pwm_seq']),int(initial['pwm_tick'])):
            raise UnsettledStart('The PWM edge changed during the released starting window.')
        t=delta(int(r['motor_tick']),int(initial['motor_tick']))
        position=delta(int(r['rotor']),int(initial['rotor']))
        if int(r['rotor'])%16384!=int(r['motor_raw']) or not 0<=delta(int(r['tick']),int(r['motor_tick']))<=60_000:
            raise UnsettledStart('Inconsistent or stale motor acquisition before identification.')
        if times and t==times[-1] and position==positions[-1]:
            continue
        if times and (t<=times[-1] or t-times[-1]>90_000 and not resolved_rest_gap(previous,r)):
            raise UnsettledStart('Motor acquisition clock did not advance continuously before identification.')
        previous=r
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
                             f'{advance} edges (expected one), applied {row["applied_pwm"]/10:g}% PWM.')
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
    # Take the time and position from the same central observations. USB timing
    # can put these representative points substantially less than 14 ms apart.
    midpoints=[]
    for window in windows:
        ordered=sorted(window)
        left,right=ordered[(len(ordered)-1)//2],ordered[len(ordered)//2]
        midpoints.append([(left[0]+right[0])/2,(left[1]+right[1])/2])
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
                late_increments_motor_counts=increments,motor_midpoints_ms_counts=midpoints,noise_counts=noise,moved=moved,working=working,
                observed_ms=[min(t[0] for t in ticks.values()),max(t[0] for t in ticks.values())])


def phase_separation(a,b):
    return abs((a-b+MOTOR_CPR//2)%MOTOR_CPR-MOTOR_CPR//2)


def check_errors(run,errors):
    pair=[errors["motor_errors"],errors["output_errors"]]
    first=run.metrics.setdefault("pwm_start_errors",pair)
    if run.metrics.get('acquisition_epochs'):
        from acquisition_recovery import current_errors
        resolved=current_errors(run,dict(zip(('motor_errors','output_errors'),first)))
        first=[resolved['motor_errors'],resolved['output_errors']]
    if first!=pair:
        raise RangeRejected(f"Encoder error counters changed between released PWM measurements: {first} to {pair}.")


def canonical_output(run,raw):
    return (raw-run.output_zero)%4096


def direct_start_origins(run,guard,quiet_raw,zero,proof):
    """Compare AS codes in the saved frame and keep the device's own travel limits."""
    def reject(reason):
        proof.update(state="rejected",reason=reason)
        raise RangeRejected(reason)
    quiet_raw=list(quiet_raw)
    if any(type(raw) is not int or not 0<=raw<4096 for raw in (*quiet_raw,guard.raw_origin,zero["output_raw"])):
        reject("A released or armed AS5600 value is outside its 12-bit range.")
    quiet=[canonical_output(run,raw) for raw in quiet_raw]
    if not quiet:
        reject("No released AS5600 samples for the direct start.")
    arm=canonical_output(run,guard.raw_origin)
    current=canonical_output(run,zero["output_raw"])
    band=[min(quiet),max(quiet),arm,current]
    origins=[guard.origin,zero["native"],arm,current]
    proof.update(released_canonical=band[:2],arm_native=guard.origin,arm_raw=guard.raw_origin,
                 arm_canonical=arm,zero_native=zero["native"],zero_raw=zero["output_raw"],zero_canonical=current)
    if max(band)-min(band)>1:
        reject(f"The output moved across released and armed AS readings {band} (one count allowed).")
    if abs(guard.origin-arm)>1 or abs(zero["native"]-current)>1:
        reject(f"The armed native and AS coordinates disagree: ARM {guard.origin}/{arm}, "
               f"sample {zero['native']}/{current} (one count allowed).")
    if zero["native"]!=guard.origin+encoder_health.difference(zero["output_raw"],guard.raw_origin,4096):
        reject("The zero sample does not share the confirmed ARM reference.")
    if not run.lo<=min(origins)<=max(origins)<=run.hi:
        reject(f"Armed output readings {origins} exceed approved travel {run.lo} to {run.hi}.")
    return origins


def checked_direct_start(run,guard,rows,zero,noise,label,*,expected_errors=None):
    last=rows[-1]
    bracket=last.get("native_bracket",{})
    proof=run.metrics["last_pwm_start_check"]=dict(segment=label,state="checking",native_bracket=bracket,
        arm_status_tick=getattr(guard,"arm_status_tick",None),arm_native=guard.origin,arm_raw=guard.raw_origin)
    fields=("tick","motor_tick","output_tick","rotor","motor_raw","output_raw","native","applied_pwm","pwm_tick","pwm_seq",
            "motor_sample_count","output_sample_count","motor_errors","output_errors")
    proof.update(released={k:last[k] for k in fields if k in last},zero={k:zero[k] for k in fields if k in zero})
    try:
        if len(proof["released"])!=len(fields) or len(proof["zero"])!=len(fields):
            raise UnsettledStart("Missing released or armed DS2 fields for direct PWM.")
        if expected_errors is None:
            check_errors(run,guard.errors)
        elif guard.errors!=expected_errors:
            raise RangeRejected("Encoder error counters changed before the positioning command.")
        if any(row["rotor"]%MOTOR_CPR!=row["motor_raw"] for row in (last,zero)):
            raise RangeRejected("The multi-turn motor counter disagrees with the observed rotor phase.")
        if any(not 0<=delta(row["tick"],row[k])<=60_000 for row in (last,zero) for k in ("motor_tick","output_tick")):
            raise UnsettledStart("A released or armed shaft acquisition is stale.")
        if any(zero[k]!=last[k] for k in ("motor_errors","output_errors")):
            raise RangeRejected("Encoder error counters changed before the direct pulse.")
        if zero["applied_pwm"] or last["applied_pwm"] or any(zero[k]!=last[k] for k in ("pwm_tick","pwm_seq")):
            raise RangeRejected("The PWM edge changed between torque-off observation and the armed zero.")
        mt=delta(zero["rotor"],last["rotor"])
        limit=max(8,4*noise+4)
        proof.update(motor_change_ticks=mt,motor_limit_ticks=limit)
        if abs(mt)>limit:
            raise RangeRejected(f"The released motor moved {mt} ticks before the direct pulse (limit {limit}).")
        arm_tick=proof["arm_status_tick"]
        if (bracket.get("verified") is not True or bracket.get("released_tick")!=last["tick"] or
                type(arm_tick) is not int or not 0<delta(arm_tick,bracket["after_tick"])<=device.TICK_HZ or
                not 0<delta(zero["tick"],arm_tick)<=device.TICK_HZ or not 0<delta(zero["tick"],last["tick"])<=device.TICK_HZ or
                any(delta(zero[k],last[k])<=0 for k in ("motor_tick","output_tick","motor_sample_count","output_sample_count"))):
            raise UnsettledStart("No fresh, clock-consistent released register bracket for this armed zero.")
        raw=[r["output_raw"] for r in rows if 0<=delta(last["tick"],r["tick"])<=device.TICK_HZ*.080]
        origins=direct_start_origins(run,guard,raw+bracket["raw"],zero,proof)
        if abs(guard.origin-bracket["register_native"])>1:
            raise RangeRejected(f"Native register changed from {bracket['register_native']} to ARM {guard.origin} "
                                "(one count allowed).")
    except (ValueError,OSError) as exc:
        proof.update(state="rejected",reason=str(exc))
        raise
    proof["state"]="verified"
    return origins


def confirm_quiet_frame(run,label,last,noise,*,expected_errors=None):
    """Bracket an independent native register read by fresh quiet DS2 captures."""
    reader=run.arm()
    reader.origin=last["native"]
    reader.raw_origin=last["output_raw"]
    if reader.read(40,1)!=b"\0":
        raise RangeRejected("Torque was enabled before the released frame check.")
    def capture(side):
        sample=reader.record(reader.read(0xa1,70),label+"-frame-"+side,"",0,passive=True)
        if expected_errors is None:
            check_errors(run,reader.errors)
        elif reader.errors!=expected_errors:
            raise RangeRejected("Encoder error counters changed across the released register readback.")
        return sample
    left=capture("left")
    native=int.from_bytes(reader.read(56,2),"little")
    right=capture("right")
    if reader.read(40,1)!=b"\0" or any(r["applied_pwm"] for r in (left,right)):
        raise RangeRejected("Drive effort changed during the native-position readback.")
    positions=[(r["output_raw"]-run.output_zero)%4096 for r in (last,left,right)]
    dt=delta(right["tick"],left["tick"])
    proof=dict(segment=label,released_tick=last["tick"],register_native=native,canonical=positions,raw=[r["output_raw"] for r in (left,right)],
               before_tick=left["tick"],after_tick=right["tick"],elapsed_ticks=dt)
    run.metrics["last_released_frame_check"]=proof
    clocks=("tick","motor_tick","output_tick")
    if (any(delta(left[k],last[k])<=0 or delta(right[k],left[k])<=0 for k in clocks)
            or any(not 0<=delta(r["tick"],r[k])<=60_000 for r in (left,right) for k in ("motor_tick","output_tick"))
            or any((r["pwm_seq"],r["pwm_tick"])!=(last["pwm_seq"],last["pwm_tick"]) for r in (left,right))
            or any(abs(delta(r["rotor"],last["rotor"]))>noise for r in (left,right))
            or max(positions)-min(positions)>1):
        raise UnsettledStart("The encoders did not remain quiet and fresh across the native register read. "
                             f"AS positions {positions}, native {native}, bracket {dt/6000:.1f} ms.")
    if max(abs(native-p) for p in positions[1:])>1 or not run.lo<=native<=run.hi:
        raise RangeRejected(f"Released native position {native} disagrees with the fresh bracket {positions[1:]}, "
                            f"travel [{run.lo}, {run.hi}].")
    from released_condition import resolved_rest_gap
    if (any(delta(left[k],last[k])>600_000 for k in clocks)
            or max(delta(right[k],left[k]) for k in clocks)>180_000 and not resolved_rest_gap(left,right)):
        raise SparseRegisterRead(f"Fresh readings did not bracket the native register closely enough "
                                 f"({dt/6000:.1f} ms across the read, "
                                 f"{delta(left['tick'],last['tick'])/6000:.1f} ms since released observation).")
    proof["verified"]=True
    return proof


def measured_rest(run,label):
    first_problem=None
    previous=None
    for attempt in range(1,7):
        suffix="" if attempt==1 else "-recheck" if attempt==2 else f"-recheck-{attempt-1}"
        rows=encoder_health.rest_frames(run,label+suffix,.16)
        for row in rows:
            check_errors(run,row)
        if not rows:
            raise UnsettledStart("No released encoder observations before PWM.")
        if previous is not None:
            next_row=rows[0]
            if (not 0<delta(next_row["tick"],previous["tick"])<=device.TICK_HZ or
                    any(delta(next_row[key],previous[key])<0 for key in ("motor_tick","output_tick")) or
                    (next_row["pwm_tick"],next_row["pwm_seq"])!=(previous["pwm_tick"],previous["pwm_seq"])):
                raise RangeRejected("The device clock, acquisition time or PWM edge changed epoch during the released retry.")
        end=rows[-1]["tick"]
        tail=[r for r in rows if 0<=delta(end,r["tick"])<=device.TICK_HZ*.080]
        if any(r["applied_pwm"] or (r["pwm_tick"],r["pwm_seq"])!=(tail[-1]["pwm_tick"],tail[-1]["pwm_seq"])
               for r in tail):
            raise RangeRejected("Unexpected drive effort or PWM edge in the released window.")
        try:
            rest=start_evidence(tail,24)
            lower,upper,_=released_position(tail)
            if lower<run.lo or upper>run.hi:
                raise RangeRejected("The released position is outside the approved travel.")
            rest["released_output_counts"]=[lower,upper]
            _,noise=stationary(rows)
            if direct_native_frame(run) or run.metrics.get("drive_range",{}).get("capture_window",{}).get("origin_policy")=="released_native_v2":
                rest["native_bracket"]=confirm_quiet_frame(run,label,rows[-1],start_noise_limit(run.metrics))
                rows[-1]["native_bracket"]=rest["native_bracket"]
            if first_problem is not None:
                guide=getattr(run,"guide",None)
                stage=guide.plan[guide.index] if guide else ("range" if "threshold-" in label else "drive")
                record_recovery(run.metrics,stage,first_problem,
                    f"{label}: a new released window passed both shaft checks in {rest['stationary_ms']:.1f} ms.")
            return rows,rest,noise
        except UnsettledStart as exc:
            if attempt==6:
                raise
            first_problem=str(exc)
            previous=rows[-1]


def in_launch(rest,bounds,previous,noise):
    lower,upper=rest["released_output_counts"]
    if not bounds[0]<=lower<=upper<=bounds[1]:
        return False
    return (previous is None or phase_separation(rest["motor_phase"],previous["start_motor_raw"])
            >=ROTOR_PHASE_SECTOR+noise+previous["noise_counts"])


def nearby_working_preparation(history,stalled,rest,noise):
    """Find observed breakaway near the two released starts that just recoiled."""
    last=stalled[-1]
    phase=rest["motor_phase"]
    radius=min(ROTOR_PHASE_SECTOR//2,
               max(phase_separation(phase,t["start_motor_raw"]) for t in stalled)+max(8,4*noise+4))
    matches=[t for t in history if
             (t["physical_sign"],t["level"],t["width_ms"])==(last["physical_sign"],last["level"],last["width_ms"])
             and t.get("signed_motor_travel",0)>=ROTOR_PHASE_SECTOR+noise
             and t.get("signed_output_travel",0)>0
             and abs(t["released_start_counts"]-rest["native"])<=1
             and t["physical_sign"]*(t["released_end_counts"]-t["released_start_counts"])>0
             and phase_separation(t["start_motor_raw"],phase)<=radius]
    return min(matches,key=lambda t:phase_separation(t["start_motor_raw"],phase),default=None)


def encoder_excursion_bounds(pulse):
    """Bound both directions through powered travel and the complete released coast."""
    try:
        zero=pulse["start_frame"]["zero"]
        stop=pulse["released_stop"]
        ends=(delta(pulse["motor_ticks"],zero["rotor"]),pulse["lease_native"]-zero["native"])
        negative=positive=0.
        for axis,end,scale in zip(("motor","output"),ends,(MOTOR_COUNTS_PER_OUTPUT_COUNT,1)):
            powered=pulse["powered_"+axis]
            coast=stop["peak_coast_"+axis]
            values=(powered["min_counts"],powered["max_counts"],end,coast)
            if (any(not isinstance(v,(int,float)) or not math.isfinite(v) for v in values) or coast<0
                    or not powered["min_counts"]<=0<=powered["max_counts"]):
                return None
            negative=max(negative,-min(0,powered["min_counts"],end-coast)/scale)
            positive=max(positive,max(0,powered["max_counts"],end+coast)/scale)
        return dict(negative=negative,positive=positive)
    except (KeyError,TypeError):
        return None


def encoder_preparation(run,direction,previous_level):
    """Choose one stronger, fully observed signed pulse from this run's encoder check."""
    health=run.metrics.get("encoder_health",{})
    epoch=run.metrics.get("direct_encoder_epoch",{})
    setup=run.measurement_setup
    if (health.get("state")!="ok" or health.get("method")!="timed_direct_pwm"
            or epoch.get("run_id")!=run.id or epoch.get("uid")!=run.uid
            or (epoch.get("generation"),epoch.get("crc32"))!=(setup["generation"],setup["base_crc32"])
            or epoch.get("recovery_tx")!=run.metrics.get("post_flash_encoders",{}).get("tx")
            or epoch.get("errors")!=health.get("baseline_errors")):
        return None
    groups={}
    for p in health.get("pulses",[]):
        level=direction*p["requested_physical_pwm"]
        width=p["width_ms"]
        if p["direction"]==direction and previous_level<level<=min(run.cap,60) and 0<width<=PULSE_MS:
            groups.setdefault((level,width),[]).append(p)
    for (level,width),trials in sorted(groups.items()):
        peak=0
        source=None
        signed=[]
        for p in trials:
            excursion=p.get("peak_excursion_counts")
            actual=p.get("actual_pwm_ms")
            stop=p.get("released_stop",{})
            if (p.get("applied_pwm")!=direction*level or not stop.get("token") or stop.get("sequence")!=1
                    or type(stop.get("stop_tick")) is not int or stop.get("distinct_samples",0)<5 or stop.get("window_ms",0)<150
                    or stop.get("output_span",2)>1 or not (0<=stop.get("motor_span",-1)<=stop.get("motor_rest_limit",-2))
                    or not isinstance(actual,(int,float)) or not width-2<=actual<=width+2
                    or not isinstance(excursion,(int,float)) or not math.isfinite(excursion)
                    or not 0<=excursion<=health["excursion_limit_counts"]):
                break
            peak=max(peak,excursion)
            signed.append(encoder_excursion_bounds(p))
            bound="max_counts" if direction>0 else "min_counts"
            if (direction*p["released_pulse_motor_ticks"]>=MOTOR_COUNTS_PER_OUTPUT_COUNT
                    and direction*p["released_pulse_output_counts"]>=2
                    and all(p.get("powered_"+axis,{}).get("samples",0)>=2 and
                            direction*p["powered_"+axis][bound]>0 for axis in ("motor","output"))):
                source=p
        else:
            if source is not None:
                result=dict(level=level,width_ms=width,physical_sign=direction,
                            source_segment=source["segment"],source_run_id=run.id,source_uid=run.uid,
                            source_crc32=epoch["crc32"],source_generation=epoch["generation"],
                            released_motor_ticks=source["released_pulse_motor_ticks"],
                            released_output_counts=source["released_pulse_output_counts"],
                            peak_excursion_counts=peak,observed_pulses=len(trials))
                if all(value is not None for value in signed):
                    result["directional_excursion_counts"]={side:max(value[side] for value in signed)
                                                            for side in ("negative","positive")}
                return result
    return None


def prepare_launch(run,bounds,label,*,previous=None,initial=None,phase_level=None,required_bounds=None):
    """Use the achieved released pose, then bounded, independently recorded direct pulses only if needed."""
    low,high=bounds
    allowed=required_bounds if required_bounds is not None else bounds
    if not run.lo<=allowed[0]<=low<=high<=allowed[1]<=run.hi:
        raise RangeRejected("The released launch interval lies outside the approved working arc.")
    launch_deadline=time.monotonic()+12
    rows,rest,noise=initial or measured_rest(run,label+"-rest")
    attempts=run.metrics.setdefault("pwm_preparation",[])
    probes=run.metrics["drive_range"]["probes"]
    slow_phase_pulses=0
    reverse_phase=False
    preferred_direction=0
    stationary_approaches=0
    free_phase=bool(run.metrics["drive_range"].get("threshold_window"))
    # During motor identification the sweep requires its full clearance.
    # Both released-frame policies retain the approved local pulse bounds.
    recover_transit=(free_phase and previous is None and required_bounds is not None and
                     run.metrics["drive_range"].get("capture_window",{}).get("origin_policy")
                     in ("released_pose_v1","released_native_v2"))
    range_transit=(direct_native_frame(run) and run.measurement_setup["label"]=="range")
    encoder_form=None
    encoder_form_used=False
    phase_retry_used=False
    shift_used=False
    shift_from=[]
    def check_deadline():
        if (recover_transit or range_transit) and time.monotonic()>=launch_deadline:
            raise PreparationIncomplete(f"Direct preparation reached its 12 s pulse-launch deadline at {rest['native']}. "
                                f"The required clearance interval is {allowed[0]} to {allowed[1]}.")
    def observed_start(rest):
        positions=[*rest["released_output_counts"],rest["native"]]
        frame=rest.get("native_bracket",{})
        if required_bounds is not None and frame.get("verified"):
            positions.extend([frame["register_native"],*frame["canonical"]])
        return dict(rest,released_output_counts=[min(positions),max(positions)])
    for index in range(13):
        arrival=observed_start(rest)
        observed_low,observed_high=arrival["released_output_counts"]
        # An inset is an aiming point. After a preparation, an independently
        # bracketed, quiet pose in the actual safe interval can go back to ARM,
        # where the complete waveform clearance is measured again before PWM.
        accepted=bounds
        if required_bounds is not None and rest.get("native_bracket",{}).get("verified"):
            if index or range_transit or allowed[0]<observed_low<=observed_high<allowed[1]:
                accepted=allowed
        if in_launch(arrival,accepted,previous,noise):
            return rows,noise,rest["native"]
        phase_only=previous is not None and accepted[0]<=observed_low<=observed_high<=accepted[1]
        if phase_only and (slow_phase_pulses>=2 or index==12):
            separation=phase_separation(rest["motor_phase"],previous["start_motor_raw"])
            raise PhaseUnavailable(f"The released positions are {separation} motor counts apart; "
                                   f"the independent phase requires {ROTOR_PHASE_SECTOR+noise+previous['noise_counts']:.0f}.")
        if index==12:
            raise PreparationIncomplete(f"Direct preparation stopped after 12 pulses at {rest['native']}; "
                                f"the required launch interval {allowed[0]} to {allowed[1]} or independent rotor phase was not reached.")
        check_deadline()
        pos=rest["native"]
        # Favor a movement into the middle. If only phase separation is needed,
        # use the side with available native room. The phase is measured again afterwards.
        if observed_low<low and observed_high<=high:
            direction=1
        elif observed_high>high and observed_low>=low:
            direction=-1
        else:
            direction=1 if pos<(low+high)/2 else -1
        shifting=bool(shift_from)
        if shifting:
            direction=-direction
        if phase_only and free_phase:
            # Move away from the previous measured MT phase. If both phases
            # coincide use the side with more room, then try the opposite
            # measured direction once if the released rotor springs back.
            offset=encoder_health.difference(rest["motor_phase"],previous["start_motor_raw"],MOTOR_CPR)
            if offset:
                direction=1 if offset>0 else -1
            if reverse_phase:
                direction=-preferred_direction
            elif not slow_phase_pulses:
                preferred_direction=direction
            if not any(p["working"] and p["physical_sign"]==direction and
                       p.get("displacement_motor_counts",0)>0 for p in probes):
                if reverse_phase:
                    raise PhaseUnavailable("Neither measured preparation direction provided an independent rotor phase.")
                direction=-direction
                preferred_direction=direction
            # A phase offset has either sign. Avoid a known outward excursion
            # that would create a new positioning task; use an already measured
            # inward pulse and still require the resulting independent MT phase.
            def phase_room(sign):
                known=[p for p in probes if p["working"] and p["physical_sign"]==sign
                       and p.get("displacement_motor_counts",0)>0]
                if not known:
                    return -math.inf
                level=phase_level if any(p["level"]==phase_level for p in known) else min(p["level"] for p in known)
                excursion=max(p["start_excursion_counts"] for p in known if p["level"]==level)
                room=allowed[1]-observed_high if sign>0 else observed_low-allowed[0]
                return room-1-excursion
            if not reverse_phase and phase_room(direction)<0<=phase_room(-direction):
                direction=-direction
                preferred_direction=direction
        # Within an approved interval a separately verified motor displacement can
        # shift rotor phase even below one output count. Reserve space on both sides.
        # For output repositioning require measured output motion in the intended direction.
        choices=[p for p in probes if p["working"] and p["physical_sign"]==direction
                 and p.get("displacement_motor_counts",0)>0
                 and (p.get("signed_output_travel_counts",0)>0 or phase_only)]
        if shifting:
            choices=[p for p in choices if p["level"] in run.metrics["drive_range"].get("levels",[])]
        if not choices and phase_only:
            raise PhaseUnavailable("No measured direct pulse in this direction can establish the independent rotor phase.")
        if not choices:
            raise PreparationIncomplete(f"No measured direct pulse in direction {direction:+d} has demonstrated both "
                                f"motor and output travel for preparation from {pos} into {low} to {high}.")
        strongest=max(p["level"] for p in choices)
        # A phase change needs only a fraction of a motor turn. For a larger transit,
        # use the strongest recorded working pulse; within the interval use the smallest.
        level=min(p["level"] for p in choices) if phase_only or shifting else strongest
        if phase_only and any(p["level"]==phase_level for p in choices):
            # Use the current candidate, already sustained in this direction.
            level=phase_level
        if encoder_form:
            if phase_only or encoder_form["physical_sign"]!=direction:
                raise RangeRejected("The released pose changed the required encoder preparation direction.")
            level=encoder_form["level"]
            excursion=encoder_form["peak_excursion_counts"]
        else:
            excursion=max(p["start_excursion_counts"] for p in choices if p["level"]==level)
        earlier=[a["released_excursion_counts"] for a in attempts if a.get("physical_sign")==direction
                 and a.get("level")==level and "released_excursion_counts" in a]
        excursion=max([excursion,*earlier])
        reserve=2+2*excursion
        if encoder_form:
            reserve=math.ceil(reserve)
        directional=encoder_form.get("directional_excursion_counts") if encoder_form else None
        if not directional:
            completed=[a for a in attempts if a.get("physical_sign")==direction and a.get("level")==level
                       and a.get("width_ms")==PULSE_MS and a.get("directional_excursion_counts")]
            if completed:
                directional={side:max(a["directional_excursion_counts"][side] for a in completed)
                             for side in ("negative","positive")}
        if directional:
            reserve=max(reserve,math.ceil(2+2*directional["positive" if direction>0 else "negative"]))
        # Preserve the established full forward allowance. A complete signed
        # coast record can independently bound the opposite side instead of
        # charging the same forward travel against both boundaries.
        reverse_reserve=(math.ceil(2+2*directional["negative" if direction>0 else "positive"])
                         if directional else reserve if phase_only or shifting or encoder_form else 0)
        margins=(reverse_reserve,reserve) if direction>0 else (reserve,reverse_reserve)
        room=run.hi-observed_high if direction>0 else observed_low-run.lo
        if encoder_form:
            bracket=rest["native_bracket"]
            positions=[observed_low,observed_high,bracket["register_native"],*bracket["canonical"]]
            observed_low,observed_high=min(positions),max(positions)
        rooms=(observed_low-run.lo,run.hi-observed_high)
        limiting=min(range(2),key=lambda side:rooms[side]-margins[side])
        room=rooms[limiting]
        if room<margins[limiting]:
            raise PreparationIncomplete(f"Only {room} counts of approved travel from {pos} for preparation; "
                                f"the measured direct pulse needs {margins[0]:g} below and {margins[1]:g} above.")
        target_distance=max(1,abs((low+high)/2-pos))
        width=max(20,min(PULSE_MS,math.ceil(PULSE_MS*min(1.,target_distance/max(1,excursion)))))
        if phase_only or stationary_approaches or shifting:
            width=PULSE_MS
        if encoder_form:
            width=encoder_form["width_ms"]
        trial=dict(series=label,attempt=index+1,level=level,physical_sign=direction,width_ms=width,
                   released_start_counts=pos,start_motor_raw=rest["motor_phase"],accepted_interval_counts=list(allowed),
                   preferred_interval_counts=list(bounds),observed_start_range=[observed_low,observed_high],
                   required_preparation_room_counts=reserve)
        trial["required_directional_room_counts"]=list(margins)
        if shifting:
            trial["purpose"]="change_released_rotor_phase"
        if encoder_form:
            trial.update(purpose="encoder_measured_preparation",encoder_pulse=encoder_form)
        attempts.append(trial)
        def before(guard,zero):
            check_deadline()
            if direct_native_frame(run):
                origins=checked_direct_start(run,guard,rows,zero,noise,pulse_label)
            else:
                check_errors(run,guard.errors)
                if ((zero["pwm_seq"],zero["pwm_tick"])!=(rows[-1]["pwm_seq"],rows[-1]["pwm_tick"])
                        or abs(delta(zero["rotor"],rows[-1]["rotor"]))>max(8,4*noise+4)
                        or abs(zero["native"]-pos)>1 or abs(guard.origin-pos)>1):
                    raise RangeRejected("Shaft moved between the released observation and the direct preparation pulse.")
                origins=[guard.origin,zero["native"]]
            rooms=(min(origins)-run.lo,run.hi-max(origins))
            limiting=min(range(2),key=lambda side:rooms[side]-margins[side])
            available=rooms[limiting]
            if available<margins[limiting]:
                reason=f"New ARM origin {guard.origin} has only {available} counts for direct preparation (needs {reserve})."
                if direct_native_frame(run):
                    run.metrics["last_pwm_start_check"].update(state="rejected",reason=reason)
                raise PreparationIncomplete(reason)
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
            gain=(phase_separation(rest["motor_phase"],previous["start_motor_raw"])-
                  phase_separation(trial["start_motor_raw"],previous["start_motor_raw"]))
            negligible=(gain if free_phase else abs(response["signed_motor_travel"]))*max(1,12-index)<needed
            slow_phase_pulses=slow_phase_pulses+1 if negligible else 0
            if free_phase and slow_phase_pulses>=2 and not reverse_phase:
                reverse_phase=True
                slow_phase_pulses=0
        else:
            slow_phase_pulses=0
        trial.update(released_end_counts=rest["native"],end_motor_raw=rest["motor_phase"],
                     **response,stop_tick=int.from_bytes(status[24:28],"little"),
                     released_excursion_counts=preparation_excursion(samples,rows,guard,zero,direct_native_frame(run)))
        if direct_native_frame(run):
            values=[encoder_health.difference(r["output_raw"],anchor,4096)
                    for r in (*samples,*rows) for anchor in (zero["output_raw"],guard.raw_origin)]
            values.extend(delta(r["rotor"],zero["rotor"])/MOTOR_COUNTS_PER_OUTPUT_COUNT for r in (*samples,*rows))
            trial["directional_excursion_counts"]=dict(negative=max(0,-min(values)),positive=max(0,max(values)))
        if shifting:
            margin=max(8,4*noise+4)
            separated=min(phase_separation(rest["motor_phase"],ref) for ref in shift_from)
            trial["released_phase_separation_counts"]=separated
            if response["signed_motor_travel"]<=margin or separated<=margin:
                raise PreparationIncomplete(f"The phase-change pulse ended at {rest['native']} with {separated} motor counts "
                                    f"of separation (more than {margin} needed); required clearance {allowed[0]} to {allowed[1]}.")
            shift_from=[]
            stationary_approaches=0
            continue
        if free_phase and not phase_only and not in_launch(observed_start(rest),allowed,previous,noise):
            if encoder_form and response["signed_output_travel"]<=0 and response["signed_motor_travel"]<MOTOR_COUNTS_PER_OUTPUT_COUNT:
                raise PreparationIncomplete(f"The measured encoder preparation at {level/10:g}% for {width} ms ended at {rest['native']}. "
                                    f"Retained {response['signed_motor_travel']} signed motor ticks and "
                                    f"{response['signed_output_travel']} output counts; required interval {low} to {high}.")
            encoder_form=None
            pair=attempts[-2:]
            if (range_transit and not encoder_form_used and index>=1 and index<11
                    and all(t["series"]==label and t["physical_sign"]==direction and t["level"]==level and
                            t["width_ms"]==width and "stop_tick" in t and t["signed_output_travel"]==0 and
                            t["recoil_ticks"]>max(8,4*noise+4) and
                            t["powered_motor_peak_ticks"]>max(8,4*noise+4) for t in pair)
                    and sum(max(0,t["signed_motor_travel"]) for t in pair)<MOTOR_COUNTS_PER_OUTPUT_COUNT):
                encoder_form=encoder_preparation(run,direction,level)
                if encoder_form:
                    encoder_form_used=True
                    trial["alternative_preparation"]=dict(source_segment=encoder_form["source_segment"],
                        level=encoder_form["level"],width_ms=encoder_form["width_ms"],
                        after_attempts=[t["attempt"] for t in pair])
                    continue
            negligible=(not response["output_advanced"] and
                        response["signed_motor_travel"]<=max(8,4*noise+4))
            stationary_approaches=stationary_approaches+1 if negligible else 0
            if stationary_approaches>=2:
                stalled=attempts[-2:]
                if recover_transit and index<11:
                    match=nearby_working_preparation(attempts[:-2],stalled,rest,noise)
                    if match and not phase_retry_used and not shift_used:
                        phase_retry_used=True
                        trial["phase_retry_basis"]=dict(series=match["series"],attempt=match["attempt"],
                            start_motor_raw=match["start_motor_raw"],signed_motor_travel=match["signed_motor_travel"],
                            released_start_counts=match["released_start_counts"],signed_output_travel=match["signed_output_travel"])
                        # Keep the last failed probe: one more recoil then triggers a phase change.
                        stationary_approaches=1
                        continue
                    if not shift_used and index<10:
                        shift_used=True
                        shift_from=[t[k] for t in stalled for k in ("start_motor_raw","end_motor_raw")]
                        continue
                raise PreparationIncomplete(f"Direct preparation ended at {rest['native']}; the last {level/10:g}% pulse "
                                    f"moved the motor {response['powered_motor_peak_ticks']} ticks under drive, retained "
                                    f"{response['signed_motor_travel']} ticks and {response['signed_output_travel']} output counts. "
                                    f"The required clearance interval is {allowed[0]} to {allowed[1]}.")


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


def preparation_excursion(samples,released,guard,zero,common):
    def excursion(row):
        arm_delta=(encoder_health.difference(row["output_raw"],guard.raw_origin,4096) if common
                   else row["native"]-guard.origin)
        return max(abs(arm_delta),abs(encoder_health.difference(row["output_raw"],zero["output_raw"],4096)),
                   math.ceil(abs(delta(row["rotor"],zero["rotor"]))/MOTOR_COUNTS_PER_OUTPUT_COUNT))
    return max(excursion(row) for row in (*samples,*released))


@contextmanager
def threshold_window_at_rest(run,label):
    report=run.metrics["drive_range"]
    window=report.get("threshold_window")
    if not window:
        yield None
        return
    original=run.lo,run.hi
    if original!=(window["low"],window["high"]):
        raise RangeRejected("The original threshold travel changed between probes.")
    try:
        # Passive DS2 and register reads stay within the approved travel. For
        # local operation this is the unchanged original arc, including every
        # preparation and test PULSE; full-turn approval permits a shifted arc.
        run.lo,run.hi=window["allowed_low"],window["allowed_high"]
        initial=measured_rest(run,label+"-rest")
        _,rest,_=initial
        if not rest.get("native_bracket",{}).get("verified"):
            raise RangeRejected("Threshold start needs a verified released native position.")
        position=(rest["output_raw"]-run.output_zero)%4096
        run.lo,run.hi=local_window(window,position)
        report.setdefault("probe_windows",{})[label]=dict(low=run.lo,high=run.hi,observed=position,
            released_motor_phase=rest["motor_phase"],native_bracket=rest["native_bracket"])
        yield initial
    finally:
        run.lo,run.hi=original


def threshold_clearance(run,sign):
    """Reserve the measured pulse envelope and one output code at each boundary."""
    probes=run.metrics["drive_range"]["probes"]
    budget=run.metrics.get("encoder_health",{}).get("excursion_limit_counts",0)
    forward=max(1+max((p["start_excursion_counts"] for p in probes),default=0),budget)
    opposite="negative" if sign>0 else "positive"
    # A legacy absolute excursion cannot prove that the opposite side stayed
    # still. Retain that full reserve until signed measurements are available.
    backward=max(1+max((p.get("output_excursion_counts",{}).get(opposite,p["start_excursion_counts"])
                        for p in probes if p["physical_sign"]==sign),default=0),budget)
    return (backward,forward) if sign>0 else (forward,backward)


def threshold_start(run,level,sign,repeat,label,initial=None):
    report=run.metrics["drive_range"]
    probes=report["probes"]
    if initial is None:
        initial=measured_rest(run,label+"-rest")
    clearance=1+max((p["start_excursion_counts"] for p in probes),default=0)
    if report.get("threshold_window"):
        low_margin,high_margin=threshold_clearance(run,sign)
        bounds=run.lo+low_margin,run.hi-high_margin
    else:
        anchor=report.setdefault("threshold_anchor_counts",initial[1]["native"])
        half_turn=math.ceil(MOTOR_CPR/(2*MOTOR_COUNTS_PER_OUTPUT_COUNT))
        bounds=max(run.lo+clearance,anchor-half_turn),min(run.hi-clearance,anchor+half_turn)
    previous=None
    if repeat==4:
        previous=next((p for p in reversed(probes) if (p["level"],p["physical_sign"],p["repeat"])==(level,sign,3)),None)
        if previous is None:
            raise RangeRejected("The first offset rotor phase is missing for this direction.")
    # Leave a code on each side for adjacent AS5600 values between the passive
    # window and ARM. The final pre-PWM check still enforces the original bounds.
    inset=1 if bounds[1]-bounds[0]>=2 else 0
    preparation=bounds[0]+inset,bounds[1]-inset
    # The inset is useful for a pulse that really needs repositioning, but a
    # verified released pose already inside the waveform's safe interval is a
    # usable start. ARM independently checks all native/raw origins again.
    required=bounds if report.get("threshold_window") else None
    report.setdefault("threshold_launch_intervals",{})[label]=dict(
        physical_sign=sign,approved_travel=[run.lo,run.hi],required=list(bounds),preferred=list(preparation))
    rows,noise,achieved=prepare_launch(run,preparation,"pwm-prepare-"+label,
                                     previous=previous,initial=initial,phase_level=level,required_bounds=required)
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
        try:
            end=guard.read(0xa5,32)
            torque=guard.read(40,1)
        except device.STSReadError as exc:
            from acquisition_recovery import AcquisitionInterrupted,delta as unsigned_delta,status_alarm
            interrupted=status_alarm(guard,exc)
            if interrupted is not None:
                raise interrupted from exc
            if (exc.node==guard.node and (exc.address,exc.length)==(40,1) and exc.data_reply and exc.status==2):
                try:
                    guard.sample(label,'',0)
                except AcquisitionInterrupted as failure:
                    if unsigned_delta(failure.after['output_errors'],failure.before['output_errors'])==1:
                        raise failure from exc
            raise
        if (len(end)!=32 or end[:4]!=b"SM\1\0" or struct.unpack_from("<IH",end,4)!=(guard.token,guard.seq)
                or end[10:12]!=bytes((4,2)) or int.from_bytes(end[16:20],"little")!=deadline
                or not 0<=delta(int.from_bytes(end[24:28],"little"),deadline)<=12_000
                or torque!=b"\0"):
            raise RangeRejected("The servo did not confirm the expected timed release of this direct pulse.")
    return guard,zero,samples,end


def probe(run,level,sign,repeat,attempt=1):
    label=f"threshold-{level}-{sign:+d}-{repeat}-attempt-{attempt}"
    with threshold_window_at_rest(run,label) as initial:
        return measure_probe(run,level,sign,repeat,label,initial)


def measure_probe(run,level,sign,repeat,label,initial):
    rest,noise,start_goal,bounds,previous=threshold_start(run,level,sign,repeat,label,initial)
    def before(guard,check):
        if direct_native_frame(run):
            origins=checked_direct_start(run,guard,rest,check,noise,label)
        else:
            check_errors(run,guard.errors)
            if ((check["pwm_seq"],check["pwm_tick"])!=(rest[-1]["pwm_seq"],rest[-1]["pwm_tick"])
                    or abs(delta(check["rotor"],rest[-1]["rotor"]))>max(8,4*noise+4)):
                raise RangeRejected("The released rotor moved before the threshold pulse.")
            origins=[guard.origin,check["native"]]
        if not bounds[0]<=min(origins)<=max(origins)<=bounds[1]:
            reason=f"Released output readings {origins} exceed the threshold launch interval {bounds} before PWM."
            if direct_native_frame(run):
                run.metrics["last_pwm_start_check"].update(state="rejected",reason=reason)
            raise LaunchPositionMiss(reason)
        if previous and phase_separation(check["motor_raw"],previous["start_motor_raw"])<ROTOR_PHASE_SECTOR+noise+previous["noise_counts"]:
            reason="The final rotor acquisition did not confirm the independent phase before PWM."
            if direct_native_frame(run):
                run.metrics["last_pwm_start_check"].update(state="rejected",reason=reason)
            raise PhaseUnavailable(reason)
    guard,check,samples,_=released_pulse(run,level,sign,PULSE_MS,label,before=before)
    pulse_io=guard.pulse_io
    result=assess(rest,samples,level,sign)
    # Measure the output excursion from the released origin, including the
    # sampled coast after the 50 ms pulse. Reserve against both launch anchors;
    # only motion after the last pre-command sample can establish polarity.
    if direct_native_frame(run):
        excursions=[encoder_health.difference(r["output_raw"],anchor,4096)
                    for r in samples for anchor in (check["output_raw"],guard.raw_origin)]
        result["signed_output_travel_counts"]=sign*encoder_health.difference(samples[-1]["output_raw"],check["output_raw"],4096)
    else:
        excursions=[row["native"]-guard.origin for row in samples]
        result["signed_output_travel_counts"]=sign*(samples[-1]["native"]-guard.origin)
    result["start_excursion_counts"]=max(abs(value) for value in excursions)
    result["output_excursion_counts"]=dict(negative=max(0,-min(excursions)),positive=max(0,max(excursions)))
    result["repeat"]=repeat
    result["released_start_counts"]=start_goal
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
    windows=run.metrics["drive_range"].get("probe_windows")
    if windows:
        last=windows[next(reversed(windows))]
        raw=run.check_drive_release(last["low"],last["high"])
    else:
        raw=run.check_drive_release(run.lo,run.hi)
    _,errors=device.decode_snapshot(raw)
    check_errors(run,errors)
    status=run.arm().read(0xa0,40)
    if len(status)!=40 or status[:3]!=b"DF\1" or status[9]:
        raise RangeRejected("The released controller must confirm a clear fault register before testing another PWM level.")


def measure(run,save):
    cap=min(60,run.cap)
    steps=sorted({*range(10,cap+1,5),cap})
    # A ceiling between grid points may leave fewer than six levels above
    # the next coarse candidate even when a usable working interval exists.
    if cap-5>=10 and cap-5 not in steps:
        steps=sorted([*steps,cap-5])
    directions={1:"positive",-1:"negative"}
    onset={v:None for v in directions.values()}
    sustained=dict(onset)
    report=dict(state="measuring",start_method="released_direct_pwm_v1",speed_timebase="motor_midpoints_v1",pwm_ceiling=cap,pulse_ms=PULSE_MS,max_probes=4*len(steps),motor_threshold_pwm=onset,
                working_threshold_pwm=sustained,working_pwm=None,levels=[],probes=[],reason="")
    setup=getattr(run,"measurement_setup",None)
    if isinstance(setup,dict) and setup.get("label")=="range" and setup.get("direct_pwm_only") is True:
        cleared=run.full_turn_bare() is True
        low,high=run.native_limits if cleared else (run.lo,run.hi)
        if not 0<=low<=run.lo<run.hi<=high<=4095 or not 24<=run.hi-run.lo<=200:
            raise RangeRejected("The native limits do not contain the verified local threshold travel.")
        report["threshold_window"]=dict(origin_policy="released_native_v2" if cleared else "released_pose_v1",low=run.lo,high=run.hi,
                                         allowed_low=low,allowed_high=high)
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
                    discarded=None
                    for attempt in (1,2):
                        try:
                            measured=probe(run,level,sign,repeat,attempt)
                            if discarded is not None:
                                record_recovery(run.metrics,"range",discarded,
                                    f"A fresh {level/10:g}% PWM {directions[sign]} probe provided all three motor "
                                    f"observation windows for repeat {repeat}.")
                            break
                        except PhaseUnavailable as exc:
                            if repeat!=4 or level==cap:
                                raise
                            confirm_range_release(run)
                            reason=str(exc)
                            break
                        except (SparseProbe, PulseExpired, LaunchPositionMiss, AcquisitionInterrupted) as exc:
                            discarded=str(exc)
                            report.setdefault("discarded_probes",[]).append(
                                dict(level=level,sign=sign,repeat=repeat,attempt=attempt,reason=str(exc)))
                            save(report)
                            if attempt==2:
                                raise
                            if isinstance(exc,AcquisitionInterrupted):
                                from acquisition_recovery import recover
                                recover(run,exc,f'range-{level}-{sign}-{repeat}-attempt-{attempt}')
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
                if len(passed[sign])<2:
                    continue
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
        if isinstance(error,AcquisitionIncomplete):
            report["acquisition_outcome"]=error.receipt("range",level=report["current_pwm"],
                physical_sign=report["physical_sign"],repeat=report["repeat"])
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
    fastest=[]
    for probe in report["probes"]:
        if probe["level"]!=largest or not probe["working"]:
            continue
        rate=max(probe["late_increments_motor_counts"])/14
        if report.get("speed_timebase")=="motor_midpoints_v1":
            points=probe.get("motor_midpoints_ms_counts",[])
            if (len(points)!=3 or any(not isinstance(p,(list,tuple)) or len(p)!=2 or
                     not all(isinstance(x,(int,float)) and math.isfinite(x) for x in p) for p in points)
                    or not all(low<=p[0]<high for p,(low,high) in zip(points,((9,23),(23,37),(37,50.01))))):
                return None
            # Preserve the earlier reserve as a floor, including when the observed
            # MT interval is longer. Old completed archives retain their original geometry.
            rate=max(rate,*((b[1]-a[1])/(b[0]-a[0]) for a,b in zip(points,points[1:])))
        fastest.append(rate)
    if len(fastest)!=4 or any(not math.isfinite(v) or v<=0 for v in fastest):
        return None
    return 2*max(fastest)/MOTOR_COUNTS_PER_OUTPUT_COUNT*(plateau_ms+60)+3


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
    from released_condition import resolved_rest_gap
    positions=[r["native"] for r in rows]
    ticks=[delta(r["output_tick"],rows[0]["output_tick"]) for r in rows]
    if (any(not 0<=delta(r["tick"],r["output_tick"])<=60_000 for r in rows)
            or any(b<a or b-a>90_000 and not resolved_rest_gap(prev,row)
                   for a,b,prev,row in zip(ticks,ticks[1:],rows,rows[1:]))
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
        record=dict(observed=observed,released_native=rest["native"],
            motor_phase=rest["motor_phase"],motor_tick=rows[-1]["motor_tick"],output_tick=rows[-1]["output_tick"],
            low=run.lo,high=run.hi)
        if "native_bracket" in rest:
            record["native_bracket"]=rest["native_bracket"]
        run.metrics.setdefault("drive_capture_attempt_windows",{}).setdefault(label,[]).append(record)
        run.metrics.setdefault("drive_capture_windows",{})[label]=record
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
