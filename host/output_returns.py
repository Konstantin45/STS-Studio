"""Check for repeatable local degradation after full-turn output-map validation."""
import math
from calibration_handoff import released_shafts
from calibration_models import _waypoints
from calibration_motion import Motion
from drive_range import delta, MOTOR_COUNTS_PER_OUTPUT_COUNT


def settling_evidence(runs):
    """One or two complete ABBA batches, including each departure and return."""
    result=dict(time_basis='fixed_duration',required_quiet_ms=150,reason='')
    count=len(runs.get('active',[]))
    for name in ('active','candidate'):
        pairs=runs.get(name,[])
        if count not in (2,4) or len(pairs)!=count or any(set(pair)!= {'above','below'} for pair in pairs):
            raise ValueError('The matched comparison needs one or two complete ABBA batches per profile.')
        durations=[]
        issues=[]
        confirmed=0
        for number,pair in enumerate(pairs,1):
            for side in ('above','below'):
                obs=pair[side]
                quiet=obs.get('quiet_ms')
                known=(type(obs.get('settled')) is bool and type(quiet) in (int,float) and math.isfinite(quiet)
                       and quiet>=0 and obs['settled']==(quiet>=result['required_quiet_ms']))
                if known:
                    durations.append(quiet)
                if known and obs['settled']:
                    confirmed+=1
                    continue
                issues.append(dict(pair=number,side=side,quiet_ms=quiet if known else None))
                if not result['reason'] and (name=='candidate' or not known):
                    detail=(f'{quiet:.1f} ms quiet, 150 ms required' if known else 'settling evidence unavailable')
                    legs=obs.get('settling_legs',{})
                    if known and all(type(legs.get(k,{}).get('settled')) is bool for k in ('departure','return_to_target')):
                        details=[]
                        for key,title in (('departure','approach to the starting point'),('return_to_target','return to target')):
                            entry=legs[key]
                            if type(entry.get('quiet_ms')) in (int,float):
                                details.append(f"{title} {entry['quiet_ms']:.1f} ms ({'passed' if entry['settled'] else 'below 150 ms'})")
                        if details: detail=', '.join(details)
                    result['reason']=f'{name.title()} pair {number} from {side} at the fixed deadline ({detail}).'
        result[name]=dict(settled=confirmed,total=2*count,minimum_quiet_ms=min(durations,default=None),issues=issues)
    return result


def feedback_goal(runs,target,settling=None):
    """A candidate outside the requested tolerance must improve the incumbent's worst pair."""
    gaps={}
    for name in ("active","candidate"):
        gaps[name]=max(abs((r["below"]["final_counts"]-r["above"]["final_counts"]+2048)%4096-2048)
                       for r in runs[name])*360/4096
    settling=settling_evidence(runs) if settling is None else settling
    baseline_settled=settling['active']['settled']==settling['active']['total']
    return dict(target_deg=target,active_deg=gaps["active"],candidate_deg=gaps["candidate"],
                baseline_settled=baseline_settled,qualified=not settling['reason'] and
                (gaps["candidate"]<=target or (baseline_settled and gaps["candidate"]<gaps["active"])))


def local_regression(runs, center, settling=None, *, effort_warnings=None):
    """Two independent candidate results must both exceed both baseline repeats."""
    settling=settling_evidence(runs) if settling is None else settling
    if settling['reason']:
        return settling['reason']
    from controller_evidence import assess
    from holding_evidence import only_holding
    healths={name:assess(runs[name]) for name in ('active','candidate')}
    limits=set()
    for name in ("active","candidate"):
        health=healths[name]
        if health["state"]!="clear" and not (name=='active' and only_holding(health) and healths['candidate']['state']=='clear'):
            return f"{name.title()} profile. {health['reason']}"
        for pair in runs[name]:
            for side,endpoint in pair.items():
                for leg in ("departure","return"):
                    effort=endpoint["terminal_effort"][leg]
                    limits.add(effort["limit_pwm"])
                    if all(w["at_limit"]*2>=w["samples"] for w in effort["windows"]):
                        return (f"{name.title()} profile from {side}: the drive reached its ceiling in "
                                f"both terminal windows of the {leg}.")
                peak=endpoint.get("peak_pwm")
                if type(peak) is not int or not 0<=peak<=endpoint["terminal_effort"]["return"]["limit_pwm"]:
                    return f"{name.title()} return from {side} lacks a measured peak within the drive limit."
    if len(limits)!=1:
        return "The two profiles were tested at different drive limits."
    limit=limits.pop()
    for side in ("above", "below"):
        for field, quantum, description in (("final_counts", 1, "final-window position error"),
                                           ("mean_abs_counts", 1, "tracking error"),
                                           ("rms_pwm", 1, "RMS drive")):
            values=[pair[side].get(field) for pair in (*runs["active"],*runs["candidate"])]
            if any(type(v) not in (float,int) or not math.isfinite(v) for v in values):
                return f"Missing {description} evidence on the return from {side}."
            if field=="final_counts":
                values=[abs(v-center) for v in values]
            elif min(values)<0 or (field=="rms_pwm" and max(values)>limit+1e-8):
                return f"Invalid {description} on the return from {side}."
            active,candidate=values[:2],values[2:]
            if min(candidate) > max(active) + quantum:
                if field=="rms_pwm" and effort_warnings is not None:
                    def percent(pair):
                        return " and ".join(f"{v/10:.2f}%" for v in pair)
                    effort_warnings.append(dict(side=side,metric="return_rms",target_counts=center,
                        baseline_pwm=active,candidate_pwm=candidate,limit_pwm=limit,
                        envelope_upper_pwm=max(active),allowance_pwm=quantum,
                        reason=(f"At {center*360/4096:.2f}°, returns from {side} used {percent(candidate)} RMS PWM "
                                f"with the map and {percent(active)} with the active profile. The limit was {limit/10:g}%.")))
                    continue
                return f"Both returns from {side} increased {description} beyond the baseline range."
    return ""


class ReturnPositioning(Motion):
    """Place the released shaft inside the next measurement's usable start area."""
    def settled(self,rows,goal):
        end=rows[-1]["tick"]
        tail=[r for r in rows if 0<=delta(end,r["tick"])<=1_200_000]
        for axis in ("motor_tick","output_tick"):
            ticks=[r[axis] for r in tail]
            gaps=[delta(b,a) for a,b in zip(ticks,ticks[1:])]
            if len(set(ticks))<3 or delta(ticks[-1],ticks[0])<900_000 or min(gaps)<0 or max(gaps)>180_000:
                self.settle_failure="Positioning needs 150 ms of fresh readings from both shafts."
                return False
        lo,hi=self.next_start
        positions=[r["native"] for r in tail]
        travel=[delta(r["rotor"],tail[0]["rotor"]) for r in tail]
        if (min(positions)<lo or max(positions)>hi or max(positions)-min(positions)>1
                or max(travel)-min(travel)>MOTOR_COUNTS_PER_OUTPUT_COUNT):
            self.settle_failure=f"Both shafts must settle inside the next start area ({lo} to {hi} counts)."
            return False
        native=self.read(56,13)
        if len(native)!=13 or native[9]:
            raise ValueError("Missing positioning readback or servo alarm.")
        actual=int.from_bytes(native[:2],"little")
        planner=int.from_bytes(native[11:13],"little")
        self.settle_failure=f"Native planner at {planner}, target {goal}, output {actual}, next start area {lo} to {hi}."
        return planner==goal and lo<=actual<=hi


def released_position(run, label, area, guard=None):
    detail = dict(label=label, accepted_counts=list(run.native_limits if area is None else area))
    run.metrics.setdefault("return_positioning", []).append(detail)
    released_shafts(run, label, detail, area=area, positioning=guard)
    return detail


def prepare_retry(run):
    """Re-establish the permitted starting area after a released position lease."""
    margin = min(12, run.amplitude) - 1
    area = (max(run.lo, run.center-margin), min(run.hi, run.center+margin))
    if margin < 0 or not area[0] <= run.center <= area[1]:
        raise ValueError("Return retry needs a usable starting area inside the prepared travel.")
    guard = ReturnPositioning(run, run.stream)
    if guard.port is not run.start_port:
        raise ValueError("Return retry lost its prepared connection.")

    released_position(run, "return-retry-before", (run.lo, run.hi))
    with guard:
        guard.check_stop_owner = True
        guard.next_start = area
        guard.move(run.center, 32, "return-retry-position")
    released_position(run, "return-retry-position", area, guard)


def visit(run, target):
    # A previous trial can finish anywhere within the approved full-turn range.
    # Only plan waypoints after the unpowered shafts have settled at a measured position.
    start_evidence=released_position(run, f"output-return-before-{target}", None)
    position=start_evidence["rest_windows"][-1]["register_native"]
    if position == target:
        margin=min(12,run.amplitude)-1
        low,high=start_evidence["observed_counts"]
        if not max(0,target-margin)<=low<=high<=min(4095,target+margin):
            raise ValueError("The released shaft is outside the next comparison area.")
    for start, goal in _waypoints(position, target):
        run.lo, run.hi = max(0, min(start, goal)-16), min(4095, max(start, goal)+16)
        # Adjacent 224-count segments overlap by 16 counts on each side.
        # At the comparison center, leave room for both +/- amplitude starts.
        margin=min(12,run.amplitude)-1 if goal==target else 16
        if margin<0:
            raise ValueError("Local comparisons need travel on both sides of the target.")
        with ReturnPositioning(run, run.stream) as guard:
            guard.check_stop_owner = True
            guard.next_start=max(0,goal-margin),min(4095,goal+margin)
            guard.move(goal, 80, f"output-return-position-{goal}", settling_extension_s=2)
        released_position(run, f"output-return-position-{goal}", guard.next_start, guard)


def compare_positions(run):
    from calibration_workflow import _save

    unloaded=(run.fixture=="constant_torque" and run.metrics.get("loaded_output",{}).get("load_removed") is True)
    if not run.guide or (run.fixture!="bare" and not unloaded) or run.args.get("full_turn_output") is not True:
        raise ValueError("Four-position testing requires verified full-turn clearance.")
    fit=run.metrics["output_correction"]
    scores=fit.get("scores",{})
    def improved(side):
        before,after=(scores.get(side,{}).get(k) for k in ("active_deg","candidate_deg"))
        return all(type(v) in (float,int) and math.isfinite(v) for v in (before,after)) and 0<=after<before
    if fit.get("travel_improves_both") is not True or not all(improved(side) for side in ("ascending","descending")):
        run.metrics["profile_decision"]="No independently measured full-turn improvement in both directions."
        return False
    center, lo, hi = run.center, run.lo, run.hi
    targets = [min(4095-run.radius, max(run.radius, (center + offset) % 4096))
               for offset in (0, 1024, 2048, 3072)]
    results = run.metrics["output_return_positions"] = []
    warnings=run.metrics.setdefault("map_effort_warnings",{})["output_map"]=[]
    local = run.metrics["output_correction"]["local_returns"] = dict(state="incomplete", targets=targets)
    try:
        for index, target in enumerate(targets):
            visit(run, target)
            run.center, run.lo, run.hi = target, target-run.radius, target+run.radius
            runs = run.matched_returns(f"output-{target}", index*4, 16)
            settling=settling_evidence(runs)
            target_warnings=[]
            reason=local_regression(runs,target,settling,effort_warnings=target_warnings)
            gap=None
            if run.args.get("return_gap_target_deg") is not None:
                gap=feedback_goal(runs,run.args["return_gap_target_deg"],settling)
                if not reason and not gap["qualified"]:
                    reason=(f"The proposed return gap of {gap['candidate_deg']:.4f}° exceeded the requested "
                            f"{gap['target_deg']:g}° without improving the active profile's gap.")
            warnings.extend(target_warnings)
            results.append(dict(center_counts=target, comparison=runs, settling=settling, accepted=not reason,
                                reason=reason, effort_warnings=target_warnings))
            if gap is not None:
                results[-1]["feedback_goal"]=gap
            _save(run.directory / "output-return-positions.json", results)
        visit(run, center)
    finally:
        run.center, run.lo, run.hi = center, lo, hi
    worst = {name:max(abs(pair[side]["final_counts"]-entry["center_counts"])
                     for entry in results for pair in entry["comparison"][name] for side in ("above","below"))
             for name in ("active","candidate")}
    failure = next((entry for entry in results if not entry["accepted"]), None)
    decision = (f"At {failure['center_counts']*360/4096:.2f}°, {failure['reason']}" if failure else
                "Both full-turn directions improved. Matched returns at all four targets settled without a repeatable accuracy loss.")
    all_settled=all(entry['settling'][name]['settled']==4 for entry in results for name in ('active','candidate'))
    local.update(state="rejected" if failure else "passed", reason=decision, peak_fixed_time_error_counts=worst,
                 all_returns_settled=all_settled)
    if all_settled:
        local['peak_settled_error_counts']=worst
    run.metrics["profile_decision"] = decision
    return failure is None
