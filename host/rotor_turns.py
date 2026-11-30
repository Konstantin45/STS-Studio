"""Offline whole-revolution diagnostic for an isolated rotor disturbance capture."""
import csv
import hashlib
import itertools
import json
from collections import Counter

import numpy as np

from calibration.analysis import ROTOR_MIN_SAMPLES, ROTOR_PWM_TIMING, motor_phase_matches, phase_pwm, rotor_coverage, rotor_travel_pass
from rotor_coverage_replay import verified_series


CPR=16384
TICKS_PER_COUNT=1380
CLOCK=6_000_000
WORD=2**32
SIGNS=("decreasing","increasing")


def _sampling(chosen,speeds):
    intervals,phase_steps,accelerations=[],[],[]
    for _,rows in chosen:
        tick=np.asarray([int(r["motor_tick"]) for r in rows],dtype=np.int64)
        rotor=np.asarray([int(r["rotor"]) for r in rows],dtype=np.int64)
        native=np.asarray([int(r["native"]) for r in rows],dtype=np.int64)
        d=int(np.sign(native[-1]-native[0]))
        dt=np.diff(tick)%WORD
        if len(dt)<3 or np.any(dt>=WORD//2):
            continue
        angle=np.r_[0,np.cumsum((np.diff(rotor)+WORD//2)%WORD-WORD//2)]*360/CPR
        clock=np.r_[0,np.cumsum(dt)]
        center=(d*(native-native[0])>3)&(d*(native[-1]-native)>3)
        usable=center[:-1]&center[1:]&(dt>0)&(d*np.diff(angle)>0)
        intervals.extend(dt[usable]/6000)
        phase_steps.extend(abs(np.diff(angle)[usable]))
        # Speed on two adjacent >=20 ms windows is less sensitive to single
        # encoder-code differences. Never bridge a gap or a change of leg.
        invalid=np.r_[0,np.cumsum((dt<=0)|(dt>60_000)|~(center[:-1]&center[1:]))]
        mid=np.flatnonzero((clock-clock[0]>=120_000)&(clock[-1]-clock>=120_000)&center)
        left=np.searchsorted(clock,clock[mid]-120_000,side="right")-1
        right=np.searchsorted(clock,clock[mid]+120_000)
        valid=invalid[right]==invalid[left]
        left,mid,right=left[valid],mid[valid],right[valid]
        v0=(angle[mid]-angle[left])*CLOCK/(clock[mid]-clock[left])
        v1=(angle[right]-angle[mid])*CLOCK/(clock[right]-clock[mid])
        accelerations.extend(abs(v1-v0)*2*CLOCK/(clock[right]-clock[left]))
    def stats(values):
        if not values:
            return {}
        p50,p95,peak=np.percentile(values,[50,95,100])
        return dict(median=float(p50),p95=float(p95),maximum=float(peak))
    return dict(central_forward_pairs=len(intervals),motor_interval_ms=stats(intervals),
                phase_step_deg=stats(phase_steps),gaps_over_10_ms=sum(bool(dt>10) for dt in intervals),
                phase_steps_over_one_bin=sum(bool(dt<=10 and phase>22.5) for dt,phase in zip(intervals,phase_steps)),
                rotor_abs_acceleration_deg_s2=stats(accelerations),
                nominal_motor_rpm=[s*345*60/4096 for s in speeds],
                acceleration_window_ms=20,phase_bin_deg=22.5,
                limits="PWM is matched at motor acquisition. Mechanical torque and the delay from PWM to torque were not measured.")


def _turn(rows,speed,cap):
    """One central revolution per independently executed leg. No local speed cut."""
    # Resolve edges on consecutive original packets, before discarding an incoherent angle.
    timing=[phase_pwm(rows[i-1] if i else None,row) for i,row in enumerate(rows)]
    valid=[i for i,row in enumerate(rows) if motor_phase_matches(row)]
    mismatches=len(rows)-len(valid)
    if len(valid)<3:
        return dict(reason="too few coherent motor phase samples",phase_mismatch_rows=mismatches),[]
    rows=[rows[i] for i in valid]
    timing=[timing[i] for i in valid]
    effort=np.array([value for value,_ in timing],dtype=float)
    def col(name):
        return np.array([int(row[name]) for row in rows],dtype=np.int64)
    tick,motor_tick,output_tick=col("tick"),col("motor_tick"),col("output_tick")
    rotor,phase,native,pwm=col("rotor"),col("motor_raw"),col("native"),col("applied_pwm")
    if (any(np.any((v<0)|(v>=WORD)) for v in (tick,motor_tick,output_tick)) or np.any(phase<0)
            or np.any(phase>=CPR) or np.any((tick-motor_tick)%WORD>60_000)
            or np.any((tick-output_tick)%WORD>60_000)):
        raise ValueError("Invalid shaft phase or stale device-time angle.")
    elapsed=np.diff(motor_tick)%WORD
    if np.any(elapsed>=WORD//2) or np.any(np.diff(tick)%WORD>=WORD//2):
        raise ValueError("Device time restarted during a leg.")
    dt=np.r_[0,np.cumsum(elapsed)]
    direction=int(np.sign(native[-1]-native[0]))
    position=direction*np.r_[0,np.cumsum((np.diff(rotor)+WORD//2)%WORD-WORD//2)]
    mid=position[-1]/2
    boundaries=[]
    for level in (mid-CPR/2,mid,mid+CPR/2):
        crossings=np.flatnonzero((position[:-1]<level)&(position[1:]>=level))
        if not len(crossings):
            return {"reason":"less than one central revolution"},[]
        k=int(crossings[0])
        boundaries.append(dt[k]+elapsed[k]*(level-position[k])/(position[k+1]-position[k]))
    halves=np.diff(boundaries)
    if min(halves)<=0:
        return {"reason":"ambiguous revolution"},[]
    speed_mean=(CLOCK*CPR/TICKS_PER_COUNT)/sum(halves)
    half_speeds=(CLOCK*CPR/(2*TICKS_PER_COUNT))/halves
    indices=np.flatnonzero((dt>=boundaries[0])&(dt<=boundaries[-1]))
    if len(indices)<3 or indices[0]==0 or indices[-1]+1>=len(rows):
        return {"reason":"incomplete revolution"},[]
    remaining=direction*(native[-1]-native[indices])
    margin=direction*(native[indices]-native[0])
    stats=dict(direction=direction,speed_counts_s=float(speed_mean),half_speeds_counts_s=half_speeds.tolist(),
               leg_phase_mismatch_rows=mismatches,
               pwm_timing=dict(Counter(timing[i][1] for i in indices)))
    # Include the bracketing intervals so a missed acquisition cannot hide at a boundary.
    if np.any(elapsed[indices[0]-1:indices[-1]+1]>60_000):
        return dict(stats,reason="motor sample gap over 10 ms"),[]
    if min(remaining.min(),margin.min())<=3:
        return dict(stats,reason="turn overlaps a start or endpoint"),[]
    if abs(speed_mean/speed-1)>.2 or np.max(abs(half_speeds/speed_mean-1))>.2:
        return dict(stats,reason="mean or half-turn speed outside 20%"),[]
    # Keep directional, nonsaturated PWM observations from the qualified turn.
    # The interval ending at the first boundary sample may start before the
    # interpolated crossing; it is subject to the same timing and position limits.
    j=indices
    j=j[(elapsed[j-1]>0)&(position[j]>position[j-1])&(direction*(native[-1]-native[j-1])>3)
        &(np.maximum(abs(pwm[j]),abs(pwm[j-1]))<cap)&(abs(effort[j])<cap)]
    if not len(j):
        return dict(stats,reason="no usable directional PWM samples"),[]
    return dict(stats,reason="qualified"),[dict(motor_raw=int(phase[i]),motor_tick=int(rows[i]["motor_tick"]),
        rotor=int(rotor[i]),direction=direction,effort=int(effort[i])) for i in j]


def analyze(chosen,speeds,old,ceiling,qualified_pwm=None):
    """Compare four disjoint captures against the installed map without creating a device candidate."""
    from rotor_acquisition import held_out
    if len(speeds)!=4 or len(chosen)!=32 or len({name for name,_ in chosen})!=32:
        raise ValueError("Four speed conditions with eight distinct legs each are required.")
    passes,turns,stats=[],[],[]
    previous_end=None
    for i,speed in enumerate(speeds):
        accepted=Counter()
        repeats={-1:set(),1:set()}
        measurements=[]
        for leg,(name,rows) in enumerate(chosen[8*i:8*i+8]):
            if len(rows)<3:
                raise ValueError("A rotor leg is incomplete.")
            first=int(rows[0]["tick"])
            if previous_end is not None and not 0<(first-previous_end)%WORD<WORD//2:
                raise ValueError("Rotor legs must have independent ordered device times.")
            previous_end=int(rows[-1]["tick"])
            turn,points=_turn(rows[1:],speed,ceiling)
            turn["leg"]=name
            turns.append(turn)
            if points:
                measurements.extend(points)
                accepted[turn["direction"]]+=1
                repeats[turn["direction"]].add(leg//4)
        stats.append(dict(fold=i+1,speed_counts_s=speed,
                          turns={s:accepted[d] for s,d in zip(SIGNS,(-1,1))},
                          distinct_sweeps={s:len(repeats[d]) for s,d in zip(SIGNS,(-1,1))},samples=len(measurements)))
        passes.append(measurements)
    report=dict(schema=3,pwm_timing=ROTOR_PWM_TIMING,state="insufficient",mode="Diagnostic only",folds=stats,turns=turns,
                measured="Applied PWM in native counts. Shaft torque was not measured.",
                qualified_turns=sum(t["reason"]=="qualified" for t in turns),
                reason="Each speed and direction needs two independent qualified revolutions.")
    if any(min(s["distinct_sweeps"].values())<2 for s in stats):
        return report
    coverage=rotor_coverage(passes,speeds)
    report["whole_turn_coverage"]=coverage
    if qualified_pwm is not None and len(qualified_pwm)==2 and 0<qualified_pwm[0]<=qualified_pwm[1]<=ceiling:
        within=[]
        for group in passes:
            within.append([p for p in group if qualified_pwm[0]<=abs(p["effort"])<=qualified_pwm[1]])
        domain=rotor_coverage(within,speeds)
        report["inertia_model_domain"]=dict(qualified_pwm=list(qualified_pwm),samples=sum(map(len,within)),
            all_samples=sum(map(len,passes)),coverage=domain)
    if not coverage["passed"]:
        report["reason"]="The independent turns did not cover all phase bins in both directions."
        return report
    for i,validation in enumerate(passes):
        training=passes[:i]+passes[i+1:]
        fold=held_out(training,validation,old)
        stat=stats[i]
        stat.update(min_per_held_out_bin=fold["min_validation_samples_per_directional_bin"],
                    diagnostic_table_sha256=hashlib.sha256(np.asarray(fold["knots"],dtype=np.int8).tobytes()).hexdigest(),
                    incumbent_pwm_rmse={s:fold["active_pwm_rmse"][d] for s,d in zip(SIGNS,(-1,1))},
                    diagnostic_pwm_rmse={s:fold["candidate_pwm_rmse"][d] for s,d in zip(SIGNS,(-1,1))},
                    improves_both=fold["improves_both"])
    if any(s["min_per_held_out_bin"]<ROTOR_MIN_SAMPLES for s in stats):
        report["reason"]="The independent turns did not cover all phase bins in both directions."
        return report
    wins=sum(s["improves_both"] for s in stats)
    report.update(state="measured",folds_improving_both=wins,
        reason=f"Full turns covered every phase. The diagnostic map reduced applied-PWM error in both directions in {wins} of 4 conditions. Motor acceleration also contributes to PWM.")
    return report


def chart(report):
    central=report.get("central_travel_check",{})
    if report.get("state")!="measured" and central.get("folds"):
        folds=central["folds"]
        series=[dict(name=f"{label} · {side}",x=[f["fold"] for f in folds],y=[f[key][side] for f in folds])
                for key,label in (("incumbent","Installed"),("candidate","Candidate")) for side in SIGNS]
        return dict(title="Rotor fit · central travel",x_unit="held-out condition",y_unit="RMSE (PWM counts)",
                    series=series,note=central["reason"])
    if report.get("state")!="measured":
        return None
    folds=report["folds"]
    series=[dict(name=f"{label} · {side}",x=[f["fold"] for f in folds],
                 y=[f[key][side] for f in folds])
            for key,label in (("incumbent_pwm_rmse","Installed map"),("diagnostic_pwm_rmse","Diagnostic fit")) for side in SIGNS]
    speeds=", ".join(str(f["speed_counts_s"]) for f in folds)
    timing=report.get("pwm_timing","Legacy packet-time PWM")
    return dict(title="Rotor fit · whole-turn drive error",x_unit="held-out condition",
                y_unit="RMSE (PWM counts)",series=series,
                note=f"{timing}. Commanded speeds: {speeds} output counts/s. Each point compares predictions with measured drive over independent motor revolutions.")


def replay(result,experiment,active,parts):
    capture=verified_series(result,experiment,active,parts)
    if capture is None:
        return None
    prefix,old,speeds,ceiling,chosen=capture
    acq=result["metrics"]["rotor_acquisition"]
    # This separate benchmark always compares the original two sweeps per speed.
    # Supplemental legs remain in the strict phase-coverage replay and map fit.
    chosen=[leg for leg in chosen if "-supplement-" not in leg[0]]
    band=acq.get("gain_trial",{}).get("qualified_pwm")
    report=analyze(chosen,speeds,old,ceiling,band)
    if acq.get("supplemental_sweeps"):
        report["recordings"]="The original 32 legs only. Supplemental sweeps are included in the rotor map coverage."
    report["sampling"]=_sampling(chosen,speeds)
    # These archives have the goal, requested rate and actual movement, but no
    # intermediate reference telemetry. Compare map fits without authorizing a write.
    if acq.get("sample_selection") is None:
        from rotor_acquisition import held_out
        central=[]
        for i in range(4):
            central.append([point for _,rows in chosen[8*i:8*i+8] for point in
                rotor_travel_pass(rows[1:],int(rows[0]["native"]),int(rows[0]["goal"]),ceiling)])
        coverage=rotor_coverage(central,speeds)
        diagnostic=dict(samples=sum(map(len,central)),coverage=coverage,folds=[],
                        reason="The recording has no intermediate planner reference. This comparison uses central measured travel.")
        if coverage["passed"]:
            for i,group in enumerate(central):
                f=held_out(central[:i]+central[i+1:],group,old)
                diagnostic["folds"].append(dict(fold=i+1,improves_both=f["improves_both"],
                    incumbent={s:f["active_pwm_rmse"][d] for s,d in zip(SIGNS,(-1,1))},
                    candidate={s:f["candidate_pwm_rmse"][d] for s,d in zip(SIGNS,(-1,1))}))
            wins=sum(f["improves_both"] for f in diagnostic["folds"])
            diagnostic["reason"]+=f" Both directions covered all 16 phase bins. The candidate reduced PWM error in both directions in {wins} of 4 independent conditions."
        report["central_travel_check"]=diagnostic
        report["reason"]+=" "+diagnostic["reason"]
    report.update(uid=result["uid"],run_id=result["run_id"],recording_prefix=prefix,source="read-only recording analysis")
    return report


def finish(run):
    """Record the diagnostic after controller restoration, separate from acceptance."""
    try:
        if run.stream is None or not hasattr(run,"directory"):
            return
        run.stream.flush()
        prefix=run.metrics["rotor_acquisition"]["fit_recording_prefix"]
        with (run.directory/"samples.csv").open(encoding="utf-8-sig",newline="") as stream:
            parts=[(label,list(rows)) for label,rows in itertools.groupby(csv.DictReader(stream),key=lambda r:r["stage"])
                   if label.startswith(prefix+"-")]
        result=dict(uid=run.uid,id=run.node,run_id=run.id,metrics=run.metrics)
        experiment=json.loads((run.directory/"experiment.json").read_bytes())
        report=replay(result,experiment,run.active,parts)
        if report:
            report["source"]="live capture analysis"
    except Exception as exc:
        # Read-only secondary reporting must never redirect or interrupt the physical workflow.
        report=dict(state="unavailable",reason=str(exc))
    if report:
        run.metrics["rotor_turn_diagnostic"]=report
