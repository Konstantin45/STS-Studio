"""Rebuild coverage only from the complete capture selected for this rotor fit."""
import zlib

from calibration.analysis import PLANNER_VELOCITY_BUILDS, ROTOR_PWM_TIMING, ROTOR_PLANNER_BUILDS, ROTOR_PLANNER_SELECTION, ROTOR_SPEED_SELECTION, rotor_coverage, rotor_pass, rotor_selected_windows
import profile_transactions as profiles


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
    labels = [f"{prefix}-{i}{repeat}-{leg}" for i in range(1,5) for repeat in ("","-repeat") for leg in (1,2,3,4)]
    recordings={}
    recaptures=attempts[0].get("leg_recaptures",[])
    if len(recaptures)>2 or len({r.get("leg") for r in recaptures})!=len(recaptures):
        raise ValueError("The rotor recapture budget or independent leg order is invalid.")
    parts=list(parts)
    part_labels=[label for label,_ in parts]
    for label in labels:
        ref=acquisition.get("reference",{}).get(label,{})
        recording=ref.get("recording",label)
        if recording!=label:
            recovered=[r for r in recaptures if r.get("leg")==label and r.get("state")=="captured"
                       and r.get("recording")==recording and r.get("evidence",{}).get("released_stop",{}).get("window_ms",0)>=150]
            if (recording!=label+"-recapture" or len(recovered)!=1 or ref.get("state")!="captured"
                    or part_labels.count(label)!=1 or part_labels.count(recording)!=1
                    or part_labels.index(label)>=part_labels.index(recording)):
                raise ValueError("The repeated rotor recording lacks its verified release and complete replacement.")
        recordings[recording]=label
    chosen = [(recordings[label],rows) for label,rows in parts if label in recordings]
    if [label for label,_ in chosen] != labels or any(len(rows)<2 for _,rows in chosen):
        raise ValueError("Coverage needs all 32 distinct legs of the selected series in their original order")
    return prefix,old,speeds,ceiling,chosen


def replay(result, experiment, active, parts):
    capture=verified_series(result,experiment,active,parts)
    if capture is None:
        return None
    prefix,_,speeds,ceiling,chosen=capture
    passes, timing_counts = [], {}
    for i,speed in enumerate(speeds):
        # Motion.move wrote the pre-command snapshot to CSV but returned only post-command rows for fitting.
        series=chosen[8*i:8*i+8]
        legs = [rows[1:] for _,rows in series]
        acquisition=result["metrics"]["rotor_acquisition"]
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
            passes.append(rotor_pass(legs,speed,ceiling,timing_counts,references))
        else:
            passes.append(rotor_pass(legs,speed,ceiling,timing_counts))
    coverage = rotor_coverage(passes, speeds)
    coverage.update(source="replayed CSV",pwm_timing=ROTOR_PWM_TIMING,pwm_samples=timing_counts,recording_prefix=prefix,
                    sample_selection=acquisition.get("sample_selection"),reference_build=acquisition.get("reference_build"))
    return coverage
