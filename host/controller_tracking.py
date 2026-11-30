"""Compare both controllers against the measured native planner at identical positions."""
from bisect import bisect_left, bisect_right
import math
from dataclasses import asdict, dataclass, field
from typing import Literal
import time
import zlib

import device
from calibration_motion import POSITION_KEEPALIVE_S

BRACKET_METHOD="r67_common_positions_v1"
SNAPSHOT_METHOD="r67_snapshot_positions_v1"


def coordinate_frame(zero,table=None):
    if table is None:
        return dict(zero_counts=zero,output_map_crc32=None,quantum_counts=1.)
    knots=[int.from_bytes(table[i:i+1],"little",signed=True) for i in range(128)]
    # Q2 knot spacing is 32 codes. Include fixed-point interpolation truncation at both bin edges.
    slope=max(abs(b-a) for a,b in zip(knots,knots[1:]+knots[:1]))/128
    return dict(zero_counts=zero,output_map_crc32=zlib.crc32(table),quantum_counts=1.+slope+(.125 if slope else 0.))


class Reference:
    def __init__(self,guard):
        self.guard=guard
        self.reads=[]
        self.first=True
        self.pending=None
        self.method=None

    def observe(self,row):
        if self.first:  # Motion.move calls this once before issuing MOVE.
            self.first=False
            return
        tick=row["tick"]
        method=SNAPSHOT_METHOD if "planner_position" in row else BRACKET_METHOD
        if self.method is not None and self.method!=method:
            raise ValueError("The planner snapshot format changed during the measured return.")
        self.method=method
        if method==SNAPSHOT_METHOD:
            value=row["planner_position"]
            if type(value) is not int or not 0<=value<=4095:
                raise ValueError("Invalid published planner position in DS3.")
            # This is the published R67 value at the DS3 assembly tick, not
            # an assertion about the fractional PID planner update instant.
            self.reads.append([tick,value,tick])
            return
        if self.pending is not None:
            before,value=self.pending
            self.reads.append([before,value,tick])
            self.pending=None
        # Poll every DS2 during travel. Two consecutive r67 observations bound
        # one crossing; leaving an idle interval before each renewal blinded
        # every matched return even with timely shaft samples.
        if (self.reads and self.reads[-1][1]==self.guard.run.center and
                ((tick-self.reads[-1][0])&device.MASK)<100*6000):
            return
        if time.monotonic()-self.guard.last_renewal>=POSITION_KEEPALIVE_S:
            return
        raw=self.guard.read(67,2)
        if len(raw)!=2 or int.from_bytes(raw,"little")>4095:
            raise ValueError("Invalid native trajectory reference at register 67.")
        self.pending=(tick,int.from_bytes(raw,"little"))


def _effort(rows,origin,first,last):
    ticks=[(r["tick"]-origin)&device.MASK for r in rows]
    squared=[r["applied_pwm"]**2 for r in rows]
    area=[0.]
    for a,b,p,q in zip(ticks,ticks[1:],squared,squared[1:]):
        if not 0<b-a<=180000:
            raise ValueError("The applied PWM record has a gap over 30 ms or the servo clock did not advance.")
        area.append(area[-1]+(b-a)*(p+q)/2)
    def integral(t):
        i=bisect_right(ticks,t)-1
        if i<0 or t>ticks[-1]:
            raise ValueError("The applied PWM samples do not cover the measured reference window.")
        if t==ticks[i]:
            return area[i]
        dt=t-ticks[i]
        return area[i]+dt*(squared[i]+.5*(squared[i+1]-squared[i])*dt/(ticks[i+1]-ticks[i]))
    if last[0]<=first[1]:
        raise ValueError("The timing brackets overlap across the complete common motion section.")
    lower=math.sqrt(max(0,integral(last[0])-integral(first[1]))/(last[1]-first[0]))
    upper=math.sqrt(max(0,integral(last[1])-integral(first[0]))/(last[0]-first[1]))
    hold=math.sqrt(max(0,area[-1]-integral(ticks[-1]-1200000))/1200000)
    return dict(lower=lower,upper=min(upper,math.sqrt(max(squared))),hold=hold)


def tracking(reads,rows,angles,goal,departure,frame=None,*,method=BRACKET_METHOD):
    """Bound AS5600 error when r67 crosses each count in the final half of travel."""
    sign=1 if departure>goal else -1
    markers=list(range(abs(departure-goal)//2,0,-1))
    if not markers or not rows:
        raise ValueError("No common trajectory section for the controller comparison.")
    if method not in (BRACKET_METHOD,SNAPSHOT_METHOD):
        raise ValueError("Unknown planner observation method.")
    if method==SNAPSHOT_METHOD:
        if (any(type(r.get("planner_position")) is not int or not 0<=r["planner_position"]<=4095 for r in rows)
                or reads!=[[r["tick"],r["planner_position"],r["tick"]] for r in rows]):
            raise ValueError("Published planner references do not match the recorded DS3 samples.")
    origin=rows[0]["output_tick"]
    times=[(r["output_tick"]-origin)&device.MASK for r in rows]
    refs=[((a-origin)&device.MASK,sign*(p-goal),(b-origin)&device.MASK) for a,p,b in reads]
    if (not refs or refs[0][1]<=markers[0] or refs[-1][1]!=0 or
        any(not 0<=lo<=hi<1<<31 for lo,_,hi in refs) or
        any(b[1]>a[1] or b[0]<a[2] for a,b in zip(refs,refs[1:]))):
        raise ValueError("The measured planner did not traverse the common section monotonically to the target.")
    knots=[]
    first_window=None
    for d in markers:
        left=next(i for i in range(len(refs)-1) if refs[i][1]>d>=refs[i+1][1])
        early,late=refs[left][0],refs[left+1][2]
        i,j=bisect_right(times,early)-1,bisect_left(times,late)
        target=goal+sign*d
        if i<0 or j>=len(times):
            missing="before" if i<0 else "after"
            raise ValueError(f"At planner count {target}, the output encoder has no device-time sample "
                             f"{missing} the reference bracket ({(late-early)/6000:.1f} ms).")
        if late-early>300000 or times[j]-times[i]>420000:
            raise ValueError(f"At planner count {target}, the reference time bracket spans "
                             f"{(late-early)/6000:.1f} ms (limit 50 ms). Surrounding output "
                             f"samples span {(times[j]-times[i])/6000:.1f} ms (limit 70 ms).")
        if first_window is None:
            first_window=(early,late)
        # Both bins are integer encoder counts. The planner code is known at its
        # crossing; the shaft may be anywhere in the observed bins (half-count each side).
        observed=angles[i:j+1]
        half_quantum=(frame or {}).get("quantum_counts",1.)/2
        low,high=min(observed)-half_quantum,max(observed)+half_quantum
        knots.append(dict(planned=target,lower=max(0.,low-target,target-high),
                          upper=max(abs(low-target),abs(high-target)),bracket_ms=(late-early)/6000,
                          shaft_span_counts=max(observed)-min(observed),
                          elapsed_min_ms=max(0,early-first_window[1])/6000,elapsed_max_ms=(late-first_window[0])/6000))
    endpoint_start=((rows[-1]["tick"]-origin)&device.MASK)-1200000
    if next(hi for _,d,hi in refs if d==0)>endpoint_start:
        raise ValueError("The planner did not hold the return goal for the full 200 ms effort window.")
    effort=_effort(rows,origin,first_window,(early,late))
    # The controller-only caller always supplies raw AS5600 angles on its single saved zero.
    frame=frame if frame is not None else dict(source="controller_native_zero")
    return dict(method=method,from_counts=departure,to_counts=goal,frame=frame,
                start_counts=angles[0],start_error=abs(angles[0]-departure),
                outside_section=sign*(angles[0]-goal)>markers[0],points=knots,reference=reads,effort=effort,
                lower=sum(k["lower"] for k in knots)/len(knots),upper=sum(k["upper"] for k in knots)/len(knots))


@dataclass(frozen=True)
class ComparisonAssessment:
    outcome: Literal['accepted','rejected','inconclusive','no_benefit']
    reason: str = ''
    retry_eligible: bool = False
    effort_issues: list = field(default_factory=list)

    def record(self):
        return asdict(self)


def complete_comparison_batches(receipt):
    """The four-pair receipt must retain the exact two ABBA batches that produced it."""
    assessment=receipt.get('assessment',{})
    batches=receipt.get('comparison_batches',[])
    comparisons=receipt.get('comparisons',{})
    return (assessment.get('batch_count')==2 and assessment.get('repeat_requested') is True and
            isinstance(batches,list) and len(batches)==2 and
            all(isinstance(b,dict) for b in batches) and
            batches[0].get('assessment',{}).get('retry_eligible') is True and
            all(batch.get('batch')==i and batch.get('order')==['active','candidate','candidate','active'] and
                all(isinstance(batch.get('comparisons',{}).get(name),list) and
                    len(batch['comparisons'][name])==2 for name in ('active','candidate'))
                for i,batch in enumerate(batches,1)) and
            all(comparisons.get(name)==[p for batch in batches for p in batch['comparisons'][name]]
                for name in ('active','candidate')))


def workload_issue(runs,center):
    count=len(runs.get('active',[]))
    if count not in (2,4) or len(runs.get('candidate',[]))!=count:
        return 'The matched comparison needs one or two complete ABBA batches.'
    for index in range(count):
        for side in ("above","below"):
            a,b=(runs[name][index][side].get("tracking",{}) for name in ("active","candidate"))
            if (a.get("method") not in (BRACKET_METHOD,SNAPSHOT_METHOD) or a["method"]!=b.get("method") or
                not isinstance(a.get("frame"),dict) or a["frame"]!=b.get("frame") or
                a["from_counts"]!=b["from_counts"] or a["to_counts"]!=b["to_counts"] or a["to_counts"]!=center or
                not a["points"] or [k["planned"] for k in a["points"]]!=[k["planned"] for k in b["points"]]):
                return "The controller trial lacks a matching measured trajectory reference."
            first=runs['active'][0][side]['tracking']
            if any(t.get(k)!=first.get(k) for t in (a,b) for k in ('method','frame','from_counts','to_counts')) or any(
                    [k['planned'] for k in t['points']]!=[k['planned'] for k in first['points']] for t in (a,b)):
                return 'The repeated comparison changed its coordinate frame or test geometry.'
            if not a["outside_section"] or not b["outside_section"]:
                return f"The {side} start was already inside the common test section. Tracking is inconclusive."
            for x,y in zip(a["points"],b["points"]):
                if max(x["elapsed_min_ms"],y["elapsed_min_ms"])>min(x["elapsed_max_ms"],y["elapsed_max_ms"]):
                    return f"The measured planner timing differed between profiles on return from {side}."
    return ""


def verified_rotor_benefit(metrics):
    folds=metrics.get("rotor",{}).get("folds",[])
    if metrics.get("rotor_coverage",{}).get("passed") is not True or len(folds)!=4:
        return False
    for f in folds:
        if not all(f.get(flag) for flag in ("improves_both","all_validation_bins_repeated","direction_consistent")):
            return False
        active,trial=(f.get(k,{}) for k in ("active_pwm_rmse","candidate_pwm_rmse"))
        for sign in (-1,1):
            a,b=(v.get(sign,v.get(str(sign))) for v in (active,trial))
            if not all(type(x) in (int,float) and math.isfinite(x) for x in (a,b)) or not 0<=b<a:
                return False
    return True


def assess_comparison(runs,center,health,*,independent_benefit=False,map_effort_warnings=None,require_common_limit=False):
    rejected=lambda reason:ComparisonAssessment('rejected',reason)
    problem=workload_issue(runs,center)
    if problem:
        return rejected(problem)
    benefits=[]
    effort_issues=[]
    common_limit=None
    # A/B/B/A records two independent incumbent passes at each approach direction.
    # Use those A observations to establish repeatability before judging either B.
    # A single noisier B is inconclusive; it is not evidence of repeatable regression.
    effort_bounds={}
    for side in ("above","below"):
        observed=[pair[side]["tracking"].get("effort",{}) for pair in runs["active"]]
        trials=[pair[side]["tracking"].get("effort",{}) for pair in runs["candidate"]]
        if any(not all(type(v.get(k)) in (int,float) and math.isfinite(v[k]) for k in ("hold","lower","upper"))
               or v["hold"]<0 or not 0<=v["lower"]<=v["upper"] for v in observed+trials):
            return rejected(f"The {side} comparison lacks valid RMS drive evidence.")
        if map_effort_warnings is not None or require_common_limit:
            for pair in (*runs["active"],*runs["candidate"]):
                for leg in ("departure","return"):
                    effort=pair[side]["terminal_effort"][leg]
                    if common_limit is None:
                        common_limit=effort["limit_pwm"]
                    elif effort["limit_pwm"]!=common_limit:
                        return rejected("The comparison did not use the same PWM ceiling on every departure and return.")
                    if all(w["at_limit"]*2>=w["samples"] for w in effort["windows"]):
                        return rejected(f"On approach from {side}, the drive reached its ceiling in both terminal windows of the {leg}.")
                e=pair[side]["tracking"]["effort"]
                if max(e["hold"],e["upper"])>pair[side]["terminal_effort"]["return"]["limit_pwm"]+1e-8:
                    return rejected(f"The {side} RMS drive evidence exceeds the verified PWM ceiling.")
        bounds=dict(moving_low=min(v["lower"] for v in observed),
                    moving_high=max(v["upper"] for v in observed),
                    hold_low=min(v["hold"] for v in observed),
                    hold_high=max(v["hold"] for v in observed))
        effort_bounds[side]=bounds
        for key,ceiling,label in (("lower",bounds["moving_high"],"moving RMS drive"),
                                   ("hold",bounds["hold_high"],"holding RMS drive")):
            outside=sum(value[key]>ceiling+1 for value in trials)
            if outside:
                if independent_benefit and map_effort_warnings is not None:
                    # Use conservative bounds while moving. Only compare the trial's
                    # lower bound against the incumbent's upper bound on the same section.
                    baseline_key="upper" if key=="lower" else key
                    baseline=[v[baseline_key] for v in observed]
                    candidate=[v[key] for v in trials]
                    limit=runs["candidate"][0][side]["terminal_effort"]["return"]["limit_pwm"]
                    metric="moving_rms" if key=="lower" else "holding_rms"
                    phase="During motion" if key=="lower" else "During holding"
                    units=" (upper bounds vs lower bounds)" if key=="lower" else ""
                    format_pwm=lambda pair:" / ".join(f"{x/10:.2f}%" for x in pair)
                    reason=(f"{phase} after approach from {side}, {outside} of {len(trials)} returns exceeded "
                            f"the baseline RMS PWM range. Baseline {format_pwm(baseline)}, "
                            f"trial {format_pwm(candidate)}{units}. Drive limit {limit/10:g}%.")
                    map_effort_warnings.append(dict(side=side,metric=metric,target_counts=center,
                        severity='note' if outside==1 else 'warning',
                        baseline_pwm=baseline,candidate_pwm=candidate,envelope_upper_pwm=ceiling,
                        allowance_pwm=1,limit_pwm=limit,reason=reason))
                    continue
                count=("Both returns" if len(trials)==2 else "All returns") if outside==len(trials) else f"{outside} of {len(trials)} returns"
                if outside==1: count='One return'
                result="increased" if outside==len(trials) else "is inconclusive"
                reason=(f"{count} from {side}: {label} {result} beyond the observed spread in {len(observed)} incumbent "
                        f"returns (upper {ceiling:g} native PWM, allowance 1)." +
                        ("" if outside==len(trials) else " The effort comparison remains inconclusive."))
                effort_issues.append(dict(side=side,metric='moving_rms' if key=='lower' else 'holding_rms',
                    outside=outside,total=len(trials),envelope_upper_pwm=ceiling,allowance_pwm=1,reason=reason))
    # An effort outlier must never conceal a tracking, start-position or endpoint failure.
    for index in range(len(runs['active'])):
        improved=set()
        for side in ("above","below"):
            active,trial=(runs[profile][index][side] for profile in ("active","candidate"))
            a,b=active.get("tracking",{}),trial.get("tracking",{})
            if not all(type(t.get(k)) in (int,float) and math.isfinite(t[k]) for t in (a,b)
                       for k in ("lower","upper","start_error")) or any(not 0<=t["lower"]<=t["upper"] for t in (a,b)):
                return rejected(f"The {side} comparison lacks valid planner tracking error bounds.")
            if b["start_error"]>2:
                return rejected(f"Proposed controller missed the {side} starting position by {b['start_error']:g} counts (limit 2).")
            if b["lower"]>a["upper"]:
                return rejected(f"On return from {side}, tracking error against the measured planner increased.")
            if b["upper"]>=a["lower"] and any(k.get("shaft_span_counts",0)>2 for obs in (a,b) for k in obs["points"]):
                return rejected(f"On return from {side}, the shaft crossed more than two encoder counts during a planner read bracket; the tracking comparison is unresolved.")
            eb=b["effort"]
            old,new=(abs(v["final_counts"]-center) for v in (active,trial))
            quantum=a["frame"].get("quantum_counts",1.)
            if new>old+quantum:
                return rejected(f"On return from {side}, final-window position error increased beyond the encoder resolution.")
            if b["upper"]<a["lower"]: improved.add((side,"tracking"))
            if new+quantum<old: improved.add((side,"endpoint"))
            bounds=effort_bounds[side]
            if eb["upper"]+1<=bounds["moving_low"]: improved.add((side,"moving effort"))
            if eb["hold"]+1<=bounds["hold_low"]: improved.add((side,"holding effort"))
        if any(issue["pair"]==index+1 and issue["state"]=="hunting" for issue in health["active"]["issues"]):
            improved.add(("both","stable effort"))
        benefits.append(improved)
    repeated=bool(set.intersection(*benefits))
    if effort_issues:
        regression=any(issue['outside']==issue['total'] for issue in effort_issues)
        retry=(not regression and len(runs['active'])==2 and len(effort_issues)==1 and
               effort_issues[0]['outside']==1 and repeated and
               all(health.get(name,{}).get('state')=='clear' for name in ('active','candidate')))
        return ComparisonAssessment('rejected' if regression else 'inconclusive',
            ' '.join(issue['reason'] for issue in effort_issues),retry,effort_issues)
    if not independent_benefit and not repeated:
        return ComparisonAssessment('no_benefit','No resolved improvement repeated in all controller comparisons.')
    return ComparisonAssessment('accepted')


def rejection(runs,center,health,**kwargs):
    """Compatibility interface for callers that only need the retained-profile reason."""
    return assess_comparison(runs,center,health,**kwargs).reason
