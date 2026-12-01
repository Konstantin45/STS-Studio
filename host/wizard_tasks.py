"""Recorded observations for the individual operations inside a calibration stage."""
from math import isfinite


def measured(value):
    return type(value) in (int, float) and isfinite(value)


def return_pairs(report):
    return [p for p in report.get("pairs", []) if isinstance(p, dict) and type(p.get("pair")) is int
            and 1 <= p["pair"] <= 3 and measured(p.get("signed_deg"))]


def scored_rotor_fold(fold):
    for name in ("active_pwm_rmse", "candidate_pwm_rmse"):
        scores=fold.get(name,{})
        if not all(measured(scores.get(sign,scores.get(str(sign)))) for sign in (-1,1)):
            return False
    return True


def precision_holdout(key, validation, proposed):
    """Show a completed independent check only when its measured scores survived."""
    if key=="backlash":
        rows=validation.get("comparisons",[])
        dimensions=("ascending","descending")
        groups={(float(r["load_nm"]),r.get("direction")) for r in rows if isinstance(r.get("load_nm"),(int,float))
                and not isinstance(r["load_nm"],bool) and isfinite(r["load_nm"]) and r["load_nm"]>0}
        loads={load for load,_ in groups}
        complete=len(loads)>=2 and groups=={(load,side) for load in loads for side in dimensions}
        reference,candidate="elastic_only_rmse","clearance_model_rmse"
        force=validation.get("holdout_force") or {}
        sign_verified=(type(force.get("decisions")) is int and force["decisions"]>0 and force.get("incorrect")==0)
    else:
        rows=validation.get("bands",[])
        groups={(r["low"],r["high"],r.get("direction")) for r in rows if measured(r.get("low")) and measured(r.get("high"))}
        bands={(lo,hi) for lo,hi,_ in groups}
        complete=len(bands)==3 and groups=={(lo,hi,sign) for lo,hi in bands for sign in (-1,1)}
        complete=complete and all(type(r.get("windows")) is int and r["windows"]>0 for r in rows)
        reference,candidate="baseline_rmse","candidate_rmse"
        sign_verified=True
    if not rows:
        return "not_run","No independent comparison scores were recorded."
    if not complete or not all(measured(r.get(k)) for r in rows for k in (reference,candidate)):
        return "partial","The independent comparison is missing directional scores."
    if not proposed:
        return "retained",""
    if not sign_verified or not all(r[candidate]<r[reference] for r in rows):
        return "inconclusive","The recorded comparisons do not confirm the proposed correction."
    return "verified",""


def fixed_tasks(report, ceiling=None):
    tasks = {}
    if all(measured(report.get(key)) for key in ("baseline_motor_span_counts", "baseline_output_span_counts")):
        tasks["rest"] = ["completed", "Both shaft spans recorded with torque released."]
    levels = (10, 20, 30, 40)
    if measured(ceiling):
        for pwm in levels:
            if pwm > ceiling:
                tasks[str(pwm)] = ["skipped", "Above the recorded drive ceiling."]
    for level in report.get("levels", []):
        if not isinstance(level, dict) or level.get("pwm") not in levels:
            continue
        pairs = level.get("pairs_motor_counts", [])
        count = sum(measured(value) for value in pairs)
        if count:
            state = "completed" if count == len(pairs) == 3 else "partial"
            tasks[str(level["pwm"])] = [state, f"{count}/3 pairs"]
    return tasks


def observations(metrics):
    rows = {}

    def put(stage, task, state, detail=""):
        rows.setdefault(stage, {})[task] = [state, str(detail)]

    for key in ("identity", "range", "guard"):
        detail = metrics.get("preflight_checks", {}).get(key)
        if isinstance(detail, str) and detail.strip():
            put("preflight", key, "verified", detail)
    sensors = metrics.get("encoder_health", {}).get("sensors", {})
    for axis, sensor in sensors.items():
        rest = sensor.get("rest_check", sensor)
        state = {"ok":"verified", "fault":"failed", "warning":"warning", "inconclusive":"inconclusive"}.get(rest.get("state"))
        if state and "stationary_span_counts" in sensor:
            put("encoders", axis, state, rest.get("reason", ""))
    if metrics.get("encoder_health", {}).get("moves"):
        moves = metrics["encoder_health"]["moves"]
        observed = [m for m in moves if m.get("direction") in (-1, 1) and
                    all(measured(m.get(key)) for key in ("motor_counts", "output_counts"))]
        both = {m["direction"] for m in observed} == {-1, 1}
        state = "completed" if both else "partial"
        if any(m["direction"] * m[key] <= 0 for m in observed for key in ("motor_counts", "output_counts")):
            state = "failed"
        put("encoders", "moves", state, f"{len(observed)} recorded moves")
    filt = metrics.get("as5600", {})
    if type(filt.get("baseline_conf")) is int:
        put("output_filter", "baseline", "completed", hex(filt["baseline_conf"]))
    elif filt.get("state")=="verified" and type(filt.get("active_conf")) is int:
        put("output_filter","baseline","verified","Read back sensor configuration "+hex(filt["active_conf"]))
    if filt.get("state")=="verified" and type(filt.get("active_conf")) is int and not filt.get("runs"):
        put("output_filter","trial","skipped","Current settings kept; no comparison trial was requested.")
    if filt.get("runs"):
        runs = filt["runs"]
        expected = {(mode, repeat, direction) for mode in ("baseline", "trial") for repeat in (1, 2)
                    for direction in (-1, 0, 1)}
        observed = {(r.get("mode"), r.get("repeat"), r.get("direction")) for r in runs
                    if r.get("usable") is True and r.get("kind") == ("rest" if r.get("direction") == 0 else "reverse")}
        put("output_filter", "trial", "completed" if observed == expected else "partial",
            f"{len(expected & observed)}/12 usable windows")
    if filt.get("state") in ("applied","retained","inconclusive","fault","skipped","restored","qualified","verified"):
        status = {"applied":"verified","fault":"failed","qualified":"candidate","restored":"retained"}.get(filt["state"],filt["state"])
        put("output_filter","decision",status,filt.get("reason",""))
    rng = metrics.get("drive_range",{})
    for name in ("positive","negative"):
        level = (rng.get("working_threshold_pwm") or {}).get(name)
        if level is not None:
            put("range",name,"verified",f"{level/10:g}% PWM")
    if rng.get("state") in ("qualified","rejected"):
        put("range","interval","verified" if rng["state"]=="qualified" else "rejected",rng.get("reason",""))
    model = metrics.get("motor_model",{})
    blocks=metrics.get("drive_blocks",{})
    total,done=blocks.get("planned"),blocks.get("completed")
    if type(total) is int and type(done) is int and 0<=done<=total and total>0:
        status="completed" if done==total else "partial" if done else "not_run"
        put("drive","record",status,f"{done}/{total} PWM blocks recorded.")
        if done<total and not model:
            put("drive","fit","not_run","The motor recording was incomplete.")
            put("drive","holdout","not_run","A fitted model is required.")
    elif model.get("series"):
        put("drive","record","completed",f"{len(model['series'])} duty levels")
    fitted = model.get("status") == "fitted" or (model.get("stable") is True and bool(model.get("series")))
    if fitted:
        put("drive","fit","completed","Motor response fitted from the first pass.")
    elif model.get("status")=="rejected" and (model.get("fit_attempted") is False or model.get("recorded_levels")==0):
        put("drive","fit","not_run","No motor recording reached the fit.")
    elif model.get("status") == "rejected":
        put("drive","fit","rejected",model.get("reason",""))
    if "qualified_for_control" in model and (fitted or model.get("validation_bands")):
        put("drive","holdout","verified" if model["qualified_for_control"] else "rejected",model.get("reason",""))
    elif model.get("status") == "rejected":
        put("drive","holdout","not_run","Model fitting stopped before independent validation.")
    from guided_calibration import PRECISION_STAGES
    for key in PRECISION_STAGES:
        result=metrics.get(key,{})
        if key=="backlash":
            for confirmation in result.get("confirmations",[]):
                if confirmation.get("phase") in ("positive","negative","remove"):
                    put(key,confirmation["phase"],"completed","Operator confirmed setup.")
        if key in ("observer","trajectory_feedforward") and result.get("fit_state")=="trial_only":
            put(key,"fit","completed","Quantized candidate from the independently qualified motor model.")
            put(key,"holdout","inconclusive",result.get("fit_reason","Native-rate prediction could not be resolved."))
        elif result.get("fit_state") in ("retained","proposed"):
            fitted=result["fit_state"]=="proposed" and bool(result.get("parameters"))
            put(key,"fit","completed" if fitted else "retained")
            state,detail=precision_holdout(key,result.get("validation") or {},fitted)
            put(key,"holdout",state,detail or result.get("fit_reason",""))
        event=metrics.get("commissioning",{}).get(key,{})
        if event.get("observations"):
            put(key,"compare","verified" if event["accepted"] else "retained",event.get("reason",""))
        if type(event.get("accepted")) is bool and type(event.get("generation")) is int:
            put(key,"stored","verified" if event["accepted"] else "retained",f"Readback generation {event['generation']}.")
    tuning = metrics.get("controller_tuning",{})
    if tuning.get("candidate_gains"):
        put("controller","candidate","completed")
    for key in ("controller","rotor"):
        event=metrics.get("commissioning",{}).get(key,{})
        if type(event.get("accepted")) is bool and type(event.get("generation")) is int:
            put(key,"compare","verified" if event["accepted"] else "retained",event.get("reason",""))
            # A checkpoint is recorded only after its own profile commit/readback.
            # Later stages may change the final generation or fail before final readback.
            if (key=='rotor' and type(event.get('base_generation')) is int and
                    event['generation']==event['base_generation']+int(event['accepted'])):
                put(key,'stored','verified' if event['accepted'] else 'retained',
                    f"Readback generation {event['generation']}.")
    if tuning.get("stored_gains") and tuning.get("state") in ("verified", "retained"):
        put("controller","stored",tuning["state"])
    standing=metrics.get("controller_standing",{})
    if standing.get("state")=="verified":
        put("controller","candidate","completed",tuning.get("reason","Installed gains selected by the model."))
        put("controller","compare","verified","Four matched return pairs passed with the same installed gains.")
        put("controller","stored","verified",f"Unchanged profile read back at generation {standing['generation']}.")
    capture=metrics.get("rotor_acquisition",{})
    for a in capture.get("attempts",[]):
        trial=a.get("prefix")=="rotor-trial"
        count=a.get("verified_segments")
        state={"captured":"completed" if count == 8 else "partial","incomplete":"stopped",
               "blocked_before_staging":"rejected",None:"running","running":"running"}.get(a.get("state"),"partial")
        put("rotor","trial" if trial else "capture",state,
            (f"{count}/8 verified" if type(count) is int else "Verified segment count unavailable")+
            (" · gains "+" / ".join(map(str,a["gains"])) if a.get("gains") else ""))
    coverage=metrics.get("rotor_coverage",{})
    if type(coverage.get("passed")) is bool and coverage.get("source")!="replayed CSV":
        put("rotor","coverage","verified" if coverage["passed"] else "rejected",coverage.get("reason",""))
    elif folds:=metrics.get("rotor",{}).get("folds"):
        count=sum(scored_rotor_fold(fold) for fold in folds)
        state="completed" if len(folds)==count==4 else "partial"
        put("rotor","coverage",state,f"{count}/4 held-out folds have scores in both directions.")
    elif capture and "phase bin" in (metrics.get("profile_decision") or "").lower():
        put("rotor","coverage","rejected",metrics["profile_decision"])
    result=metrics.get("device_readback",{})
    final=result.get("purpose") in (None,"final")
    for key, expected in (("torque",0),("lock",1),("alarm",0)):
        if final and type(result.get(key)) is int:
            put("verify",key,"verified" if result[key]==expected else "warning",result[key])
    if type(result.get("generation")) is int:
        strength=result.get("map_percent")
        detail=f"Generation {result['generation']}"
        if type(strength) is int:
            detail+=f" · rotor {strength}%"
        if final: put("verify","profile","verified",detail)
        if (capture.get("profile_restored") is True and capture.get("incumbent_generation")==result["generation"]
                and type(strength) is int and capture.get("incumbent_map_percent")==strength):
            put("rotor","stored","retained",f"Original map verified · generation {result['generation']} · {result['map_percent']}%")
    output=metrics.get("output_correction",{})
    load=metrics.get("loaded_output",{})
    for conf in load.get("confirmations",[]):
        if isinstance(conf,dict) and conf.get("phase") in ("positive","negative","remove"):
            put("output_map",conf["phase"],"completed","Operator confirmed setup.")
    scores=output.get("scores") or {}
    def both_directions(scores):
        return all(isinstance(scores.get(side),dict) and
                   all(measured(scores[side].get(key)) for key in ("active_deg","candidate_deg"))
                   for side in ("ascending","descending"))
    if scores or load.get("scores"):
        checks=[both_directions(scores)]
        if load:
            preload=load.get("scores",{})
            checks=[both_directions(preload.get(sign,preload.get(str(sign),{}))) for sign in (-1,1)]
        done=all(checks)
        put("output_map","travel","completed" if done else "partial",
            "Held-out sweeps recorded." if done else "Some directional sweep scores are missing.")
    local=output.get("local_returns",{})
    if local.get("state") in ("passed","rejected","incomplete"):
        put("output_map","returns",{"passed":"verified","rejected":"rejected","incomplete":"partial"}[local["state"]],local.get("reason",""))
    if output.get("state") in ("verified","retained","inconclusive","skipped","candidate"):
        put("output_map","decision",output["state"],output.get("reason",""))
    ret=metrics.get("returns",{})
    from holding_evidence import observations as holding_observations
    holds=holding_observations(metrics)
    for stage in {h.get('stage') for h in holds}:
        evidence=[h for h in holds if h.get('stage')==stage]
        event=metrics.get('commissioning',{}).get('output' if stage=='output_map' else stage,{})
        chosen=('candidate' if event['accepted'] else 'active') if type(event.get('accepted')) is bool else None
        selected=[h for h in evidence if chosen is None or h.get('profile')==chosen]
        status='verified' if selected and all(h['state']=='clear' for h in selected) else 'warning'
        detail=' '.join(f"{h.get('profile','installed').title()}: {h['reason']}" for h in evidence)
        durations=', '.join(f"{h['duration_ms']/1000:g} s" for h in selected)
        put(stage,'holding',status,detail+f' Observed duration: {durations}. This does not guarantee stability at every operating point.')
    for pair in return_pairs(ret):
        put("returns",str(pair["pair"]),"completed",f"{pair['signed_deg']:+.5f}°")
    if type(ret.get("feedback_goal_met")) is bool and measured(ret.get("target_deg")):
        put("returns","decision","verified" if ret["feedback_goal_met"] else "rejected",f"≤ {ret['target_deg']}°")
    fixed=fixed_tasks(metrics.get("fixed_output",{}), metrics.get("fixed_pwm_ceiling"))
    if fixed:
        rows["fixed_output"]=fixed
    return rows
