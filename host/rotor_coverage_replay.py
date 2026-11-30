"""Rebuild coverage only from the complete capture selected for this rotor fit."""
import zlib

from calibration.analysis import PLANNER_VELOCITY_BUILDS, ROTOR_MIN_SAMPLES, ROTOR_PWM_TIMING, ROTOR_PLANNER_BUILDS, ROTOR_PLANNER_SELECTION, ROTOR_SPEED_SELECTION, rotor_coverage, rotor_pass, rotor_phase_counts, rotor_selected_windows
import profile_transactions as profiles


def sweep_labels(acquisition,prefix,*,allow_planned=False):
    speeds=acquisition.get("sweep_speeds",[24,32,40,24])
    if prefix not in ("rotor","rotor-trial") or len(speeds)!=4:
        raise ValueError("Invalid rotor capture prefix or speed conditions.")
    extras=acquisition.get("supplemental_sweeps",[])
    if (not isinstance(extras,list) or len(extras)>4 or
            extras and acquisition.get("coverage_supplement_enabled") is not True):
        raise ValueError("Invalid rotor coverage supplement budget.")
    by_fold={}
    for item in extras:
        fold=item["fold"]
        if (type(fold) is not int or not 1<=fold<=4 or fold<=max(by_fold,default=0)
                or item["speed"]!=speeds[fold-1] or item["label"]!=f"{prefix}-{fold}-supplement"
                or item["state"] not in (("planned","captured") if allow_planned else ("captured",))):
            raise ValueError("Invalid or incomplete rotor coverage supplement.")
        for when in (("before","after") if item["state"]=="captured" else ("before",)):
            counts=[item.get(side+"_"+when) for side in ("decreasing","increasing")]
            if any(not isinstance(c,list) or len(c)!=16 or any(type(v) is not int or v<0 for v in c) for c in counts):
                raise ValueError("Missing directional phase counts for rotor coverage supplement.")
            if when=="before" and min(min(c) for c in counts)>=ROTOR_MIN_SAMPLES:
                raise ValueError("Rotor coverage was already sufficient before the extra sweep.")
        by_fold[fold]=item
    return [(i,speed,name) for i,speed in enumerate(speeds,1)
            for name in ([f"{prefix}-{i}",f"{prefix}-{i}-repeat"]+
                         ([by_fold[i]["label"]] if i in by_fold else []))]


def verify_independent_legs(chosen):
    """New full-turn captures have continuous per-sensor counters and separate owned leases."""
    fields=("tick","motor_tick","output_tick","motor_sample_count","output_sample_count")
    previous=None
    for label,rows in chosen:
        first=None
        for row in rows:
            reading=tuple(int(row[k]) for k in fields)
            if any(not 0<=x<2**32 for x in reading):
                raise ValueError("Invalid independent rotor clock or counter.")
            if previous:
                delta=[(b-a)&0xffffffff for a,b in zip(previous,reading)]
                if (any(x>=2**31 for x in delta) or not delta[0] or
                        (first is None and not all(delta)) or
                        bool(delta[1])!=bool(delta[3]) or bool(delta[2])!=bool(delta[4])):
                    raise ValueError(f"Rotor recording {label} has repeated or reversed acquisition time or counters.")
            if first is None:
                first=reading[0]
            if ((reading[0]-first)&0xffffffff)>12*6_000_000:
                raise ValueError("Rotor recording exceeds its single-lease duration.")
            previous=reading


def verify_supplement_geometry(acquisition, experiment):
    """Extra sweeps reuse the recorded travel; they never authorize a wider arc."""
    geometry=acquisition["recording_geometry"]
    if (not acquisition.get("motor_only_qualification") or acquisition.get("sample_selection")!=ROTOR_PLANNER_SELECTION
            or not experiment["native_limits"][0]<=geometry["low"]<geometry["center"]<geometry["high"]<=experiment["native_limits"][1]):
        raise ValueError("Supplemented rotor coverage requires verified motor-only travel and planner evidence.")
    if geometry.get("full_turn_bare") is True:
        if experiment.get("full_turn_bare") is not True or (geometry.get("shifted") and not geometry.get("handoff_verified")):
            raise ValueError("The full-turn rotor geometry or released handoff did not verify.")
    elif (acquisition.get("coverage_supplement_scope")!="verified_local_or_full_turn_v1"
            or geometry.get("full_turn_bare") is not False or geometry.get("shifted") is not False
            or geometry["center"]!=geometry["original_center"] or geometry["center"]!=experiment["center"]
            or type(geometry["amplitude"]) is not int or not 0<geometry["amplitude"]<=48
            or (geometry["low"],geometry["high"])!=(geometry["center"]-geometry["amplitude"]-6,
                                                    geometry["center"]+geometry["amplitude"]+6)):
        raise ValueError("The local rotor supplement must keep its original center and bounded travel.")
    return geometry


def verified_series(result, experiment, active, parts):
    acquisition = result.get("metrics", {}).get("rotor_acquisition", {})
    if acquisition.get("sample_selection") not in (None,"native_planner_central_travel_v1",ROTOR_SPEED_SELECTION,ROTOR_PLANNER_SELECTION):
        raise ValueError("Unsupported rotor sample selection.")
    if acquisition.get("sample_selection")==ROTOR_PLANNER_SELECTION:
        ident=result["metrics"].get("rotor_firmware_identity",{})
        if (acquisition.get("reference_build") not in ROTOR_PLANNER_BUILDS or ident.get("build_id")!=acquisition["reference_build"]
                or not ident.get("run_id") or ident["run_id"]!=result.get("run_id")
                or ident.get("uid")!=result.get("uid") or ident.get("id")!=result.get("id")
                or [ident.get(k) for k in ("board","motor","output","timed","clock")]!=[1,1,2,2,6_000_000]):
            raise ValueError("The recorded firmware identity does not qualify native trajectory measurements.")
    prefix = acquisition.get("fit_recording_prefix")
    if not prefix:
        return None
    attempts = [a for a in acquisition.get("attempts", []) if a.get("prefix") == prefix and a.get("state") == "captured"]
    if (prefix not in ("rotor", "rotor-trial") or len(attempts) != 1 or attempts[0]["verified_segments"] != 8
            or acquisition["verified_segments"] != 8 or not acquisition.get("profile_restored")
            or result["uid"] != experiment["uid"] or result["uid"] != active["uid"]
            or result["id"] != experiment["id"] or result["id"] != active["id"]
            or (experiment["motor_cpr"],experiment["output_cpr"],experiment["gear_ratio"],experiment["clock_hz"])
            != (16384,4096,345,6_000_000)):
        raise ValueError("The recording did not verify one complete rotor series for this unit")
    old = bytes.fromhex(active["payload_hex"])
    captured = bytearray(old)
    captured[2:5] = bytes(attempts[0]["gains"])
    captured[6] = 0
    if acquisition.get("sample_selection"):
        planner=acquisition.get("planner_velocity_enabled") is True
        if planner and (acquisition.get("planner_velocity_readback") is not True or
                acquisition.get("sample_selection")!=ROTOR_PLANNER_SELECTION or
                acquisition.get("reference_build") not in PLANNER_VELOCITY_BUILDS or
                not active.get("planner_velocity") or active.get("max_profile_schema",0)<4 or
                not active.get("precision_mask",0)&128):
            raise ValueError("The saved servo identity and support do not qualify the planner-velocity capture.")
        flags=129 if planner else 1
        if (acquisition.get("capture_flags")!=flags or acquisition.get("lease_opcode")!=6
                or attempts[0].get("capture_flags")!=flags or attempts[0].get("rotor_percent")!=0):
            raise ValueError("The rotor recording did not isolate the motor-position controller.")
        captured[7]=1
        if planner:
            captured=profiles.with_planner_velocity(captured)
    if (active["generation"] != acquisition["incumbent_generation"] or zlib.crc32(old) != acquisition["incumbent_crc32"]
            or zlib.crc32(captured) != attempts[0]["capture_crc32"]
            or zlib.crc32(captured) != acquisition["capture_crc32"]):
        raise ValueError("The original or capture profile does not match the archived identity")
    # 0.3.1 archives predating explicit speed metadata used this four-condition sequence.
    speeds = acquisition.get("sweep_speeds", [24,32,40,24])
    if len(speeds) != 4 or any(type(s) is not int or not 1 <= s <= 80 for s in speeds):
        raise ValueError("Invalid rotor speed conditions")
    ceiling = acquisition["analysis_pwm_ceiling"]
    if ceiling != min(experiment["pwm_ceiling"], 10 * old[5]) or not 1 <= ceiling <= 120:
        raise ValueError("The archived effective PWM ceiling does not match the capture profile")
    if acquisition.get("coverage_supplement_enabled"):
        verify_supplement_geometry(acquisition,experiment)
    labels = [f"{sweep}-{leg}" for _,_,sweep in sweep_labels(acquisition,prefix) for leg in (1,2,3,4)]
    recordings={}
    recaptures=attempts[0].get("leg_recaptures",[])
    limits=attempts[0].get("recapture_limits")
    if ((limits is not None and limits!={"per_series":6,"per_move":2})
            or len(recaptures)>(6 if limits else 2) or any(r.get("leg") not in labels for r in recaptures)):
        raise ValueError("The rotor recapture budget or independent leg order is invalid.")
    parts=list(parts)
    part_labels=[label for label,_ in parts]
    for label in labels:
        ref=acquisition.get("reference",{}).get(label,{})
        recording=ref.get("recording",label)
        history=[r for r in recaptures if r["leg"]==label]
        previous=label
        if len(history)>2:
            raise ValueError("The rotor recapture budget for an individual leg was exceeded.")
        for number,event in enumerate(history,1):
            replacement=label+("-recapture" if number==1 else "-recapture-2")
            if (event.get("interrupted_recording",label)!=previous or event.get("recording")!=replacement
                    or event.get("state")!=("captured" if number==len(history) else "interrupted")
                    or (number>1 and (type(event.get("start")) is not int or event["start"]!=history[0].get("start")))
                    or event.get("evidence",{}).get("released_stop",{}).get("window_ms",0)<150
                    or part_labels.count(previous)!=1 or part_labels.count(replacement)!=1
                    or part_labels.index(previous)>=part_labels.index(replacement)):
                raise ValueError("The repeated rotor recording lacks its verified release and complete replacement.")
            previous=replacement
        if recording!=previous or (history and ref.get("state")!="captured"):
            raise ValueError("The repeated rotor recording lacks its verified release and complete replacement.")
        recordings[recording]=label
    chosen = [(recordings[label],rows) for label,rows in parts if label in recordings]
    if [label for label,_ in chosen] != labels or any(len(rows)<2 for _,rows in chosen):
        raise ValueError("Coverage needs all 32 distinct legs and every declared supplemental leg in their original order")
    if acquisition.get("coverage_supplement_enabled"):
        geometry=acquisition["recording_geometry"]
        verify_independent_legs(chosen)
        for (fold,speed,sweep),start in zip(sweep_labels(acquisition,prefix),range(0,len(chosen),4)):
            length=geometry["lengths_by_speed"][str(speed)] if geometry["full_turn_bare"] else geometry["amplitude"]
            direction=(-1 if fold%2==0 else 1)*(-1 if sweep.endswith("-supplement") else 1)
            if not 0<length<=min(geometry["amplitude"],(11-1.5)*speed-7):
                raise ValueError("The rotor sweep geometry exceeds its capture range or motion lease.")
            for (_,rows),offset in zip(chosen[start:start+4],(direction*length,0,-direction*length,0)):
                if int(rows[0]["goal"])!=geometry["center"]+offset:
                    raise ValueError("The measured rotor goals do not match their declared independent sweep.")
    return prefix,old,speeds,ceiling,chosen


def replay(result, experiment, active, parts):
    capture=verified_series(result,experiment,active,parts)
    if capture is None:
        return None
    prefix,_,speeds,ceiling,chosen=capture
    passes, timing_counts = [[] for _ in speeds], {}
    acquisition=result["metrics"]["rotor_acquisition"]
    supplements={x["fold"]:x for x in acquisition.get("supplemental_sweeps",[])}
    for i,(fold,speed,name) in enumerate(sweep_labels(acquisition,prefix)):
        # Motion.move wrote the pre-command snapshot to CSV but returned only post-command rows for fitting.
        series=chosen[4*i:4*i+4]
        legs = [rows[1:] for _,rows in series]
        if acquisition.get("sample_selection"):
            references=[]
            for label,rows in series:
                ref=acquisition["reference"][label]
                first=int(rows[0]["tick"])
                span=(int(rows[-1]["tick"])-first)&0xffffffff
                if (span>=2**31 or ref["speed"]!=speed or ref["origin"]!=int(rows[0]["native"]) or
                    ref["goal"]!=int(rows[0]["goal"]) or any(not 0<=((a-first)&0xffffffff)<=
                    ((b-first)&0xffffffff)<=span for a,b in ref["windows"])):
                    raise ValueError("Archived planner windows disagree with the recorded leg.")
                if acquisition["sample_selection"] in (ROTOR_SPEED_SELECTION,ROTOR_PLANNER_SELECTION):
                    clock=[int(row["tick"]) for row in rows]
                    consecutive=set(zip(clock,clock[1:]))
                    method=acquisition["sample_selection"]
                    obs=ref["observations"]
                    if any((before,after) not in consecutive for before,_,after in obs):
                        raise ValueError("The controller speed reads do not match their two shaft snapshots.")
                    if method==ROTOR_PLANNER_SELECTION:
                        planner=ref.get("planner_observations")
                        if (ref.get("state")!="captured" or not isinstance(planner,list)
                                or any((before,after) not in consecutive or type(pos) is not int or not 0<=pos<=4095
                                       for before,pos,after in planner)):
                            raise ValueError("The native planner reads do not match their shaft snapshots.")
                    command,expected,_=rotor_selected_windows(ref,rows[1:],method)
                    if method==ROTOR_PLANNER_SELECTION and command!=ref.get("command_windows"):
                        raise ValueError("The native planner intervals disagree with the recorded trajectory.")
                    if expected!=ref["windows"]:
                        raise ValueError("The stored rotor windows disagree with the measured command and shaft speeds.")
                references.append(ref)
            points=rotor_pass(legs,speed,ceiling,timing_counts,references)
        else:
            points=rotor_pass(legs,speed,ceiling,timing_counts)
        group=passes[fold-1]
        group.extend(points)
        if acquisition.get("coverage_supplement_enabled") and name.endswith(("-repeat","-supplement")):
            counts=rotor_phase_counts(group)
            item=supplements.get(fold)
            when="before" if name.endswith("-repeat") else "after"
            if when=="before" and bool(item)!=(min(min(c) for c in counts)<ROTOR_MIN_SAMPLES):
                raise ValueError("Rotor coverage supplement differs from the measured phase deficit.")
            if item and counts!=[item["decreasing_"+when],item["increasing_"+when]]:
                raise ValueError("Archived supplemental phase counts disagree with independent raw encoder measurements.")
    coverage = rotor_coverage(passes, speeds)
    coverage.update(source="replayed CSV",pwm_timing=ROTOR_PWM_TIMING,pwm_samples=timing_counts,recording_prefix=prefix,
                    sample_selection=acquisition.get("sample_selection"),reference_build=acquisition.get("reference_build"))
    return coverage
