"""Small stage-specific observations from live measurements or verified run archives."""
from guided_calibration import STAGES


BENEFITS = {
    "preflight":"Establishes the address, angle frame and allowed travel.",
    "encoders":"Checks whether both shafts can provide usable feedback.",
    "output_filter":"Tests angle jitter against sensitivity to small reversals.",
    "range":"Finds the drive interval that moves this servo repeatably.",
    "drive":"Predicts shaft speed from applied motor drive.",
    "controller":"Tests whether new loop gains improve tracking on the real servo.",
    "rotor":"Corrects periodic motor torque and directional friction.",
    "output_map":"Corrects periodic disagreement between the two encoders.",
    "returns":"Quantifies the directional return gap at a single target.",
    "verify":"Confirms the profile that the servo will use after restart.",
}


def comparison_rows(runs):
    rows=[]
    for i,(before,after) in enumerate(zip(runs.get("active",[]),runs.get("candidate",[])),1):
        for side in ("below","above"):
            a,b=before.get(side,{}),after.get(side,{})
            if not all(k in obs for obs in (a,b) for k in ("mean_abs_counts","rms_pwm")): continue
            rows.append([f"{side.title()} · {i}",
                         f"{a['mean_abs_counts']:.3f} → {b['mean_abs_counts']:.3f} counts MAE · "
                         f"{a['rms_pwm']:.1f} → {b['rms_pwm']:.1f} PWM RMS"])
    return rows


def attach(steps, metrics, archived=False):
    rows={s.get("id"):dict(s) for s in steps}
    # Old runs grouped measured range and matched controller trials into other stages.
    for key,data in (("range",metrics.get("drive_range",{})),
                     ("controller",metrics.get("commissioning",{}).get("controller",{}))):
        if not archived or key in rows or not data: continue
        if key=="controller" and "accepted" in data:
            state="verified" if data["accepted"] else "retained"
        elif key=="range" and data.get("state") in ("qualified","rejected"):
            state="completed" if data["state"]=="qualified" else "rejected"
        else: continue
        rows[key]=dict(id=key,label=STAGES[key][1],state=state,detail=data.get("reason",""))
    facts={k:[] for k in rows}
    charts={}
    def chart(k,title,axis,unit,x,curves):
        series=[dict(name=name,x=x,y=y) for name,y in curves if x and len(y)==len(x) and all(v is not None for v in y)]
        if k in rows and series: charts.setdefault(k,[]).append(dict(title=title,x_unit=axis,y_unit=unit,series=series))
    def add(k,label,value):
        if k in facts and value is not None: facts[k].append([label,str(value)])
    for name,sensor in metrics.get("encoder_health",{}).get("sensors",{}).items():
        if "stationary_span_counts" in sensor:
            add("encoders",sensor.get("name",name),f"Rest span {sensor['stationary_span_counts']:g} counts · {sensor.get('errors_delta',0)} read errors")
    moves=metrics.get("encoder_health",{}).get("moves",[])
    for axis in ("motor","output"):
        chart("encoders",f"{axis.title()} encoder travel","move",axis+" counts",list(range(1,len(moves)+1)),
              [(axis.title(),[m.get(axis+"_counts") for m in moves])])
    rng=metrics.get("drive_range",{})
    if rng.get("working_pwm"): add("range","Working interval","–".join(map(str,rng["working_pwm"]))+" PWM")
    if metrics.get("resumed_drive"): add("range","Source","Verified motor recording")
    probes=rng.get("probes",[])
    for sign,name in ((1,"positive"),(-1,"negative")):
        samples=[p for p in probes if p.get("physical_sign")==sign]
        chart("range","PWM probes · "+name,"PWM","motor counts",[p["level"] for p in samples],
              [("Measured travel",[p.get("displacement_motor_counts") for p in samples])])
    series=metrics.get("motor_model",{}).get("series",[])
    chart("drive","Held-out speed error","PWM","output counts/s",[v["level"] for v in series],
          [(label,[v.get(key) for v in series]) for key,label in (("model_rmse","Model"),("sign_mean_rmse","Baseline"))])
    compared=[v for v in series if v.get("model_rmse") is not None and v.get("sign_mean_rmse") is not None]
    if compared:
        missed=sorted(v["level"] for v in compared if v["model_rmse"] >= v["sign_mean_rmse"])
        add("drive","Lower error than baseline",f"{len(compared)-len(missed)} of {len(compared)} duty levels")
        if missed:
            add("drive","At or above baseline",", ".join(f"{d/10:g}%" for d in missed))
    for b in metrics.get("motor_model",{}).get("validation_bands",[]):
        if b.get("pwm") and "relative_rmse" in b:
            add("drive","PWM "+"–".join(map(str,b["pwm"])),f"{b['relative_rmse']:.3f} × baseline RMS (target < 1)")
    tuning=metrics.get("controller_tuning",{})
    for field,label in (("baseline_gains","Active P / speed P / I"),("candidate_gains","Candidate P / speed P / I"),
                        ("stored_gains","Stored P / speed P / I")):
        if tuning.get(field): add("controller",label," / ".join(str(tuning[field].get(k,"—")) for k in ("position_gain","velocity_kp","velocity_ki")))
    for k in ("controller","rotor"):
        event=metrics.get("commissioning",{}).get(k,{})
        if k in facts: facts[k].extend(event.get("observations",[]))
        if k in rows and event.get("tracking_plot"): charts.setdefault(k,[]).append(event["tracking_plot"])
    folds=metrics.get("rotor",{}).get("folds",[])
    acquisition=metrics.get("rotor_acquisition",{})
    if acquisition:
        add("rotor","Slow output correction","Paused during capture" if acquisition["outer_bias_suspended"] else "Normal position control")
        add("rotor","Rotor map during capture",f"{acquisition['capture_map_percent']}%")
        if acquisition.get("profile_restored"): add("rotor","After capture","Original profile verified")
    # Python uses signed integer keys in a live run; JSON archives use strings.
    def rms(fold,key,direction):
        values=fold.get(key,{})
        return values.get(direction,values.get(str(direction)))
    for i,f in enumerate(folds,1):
        if all(rms(f,key,d) is not None for key in ("active_pwm_rmse","candidate_pwm_rmse") for d in (-1,1)):
            add("rotor",f"Fold {i} · PWM RMS"," · ".join(
                f"{d:+d} {rms(f,'active_pwm_rmse',d):.2f} → {rms(f,'candidate_pwm_rmse',d):.2f}" for d in (-1,1)))
    chart("rotor","Held-out rotor effort","fold","PWM RMS",list(range(1,len(folds)+1)),
          [(f"{label} · {d:+d}",[rms(f,key,d) for f in folds])
           for key,label in (("active_pwm_rmse","Active"),("candidate_pwm_rmse","Candidate")) for d in (-1,1)])
    for p in metrics.get("returns",{}).get("pairs",[]):
        add("returns",f"Pair {p['pair']}",f"{p['signed_deg']:+.5f}°")
    pairs=metrics.get("returns",{}).get("pairs",[])
    chart("returns","Feedback return gap","pair","degrees",[p["pair"] for p in pairs],
          [("Below minus above",[p["signed_deg"] for p in pairs])])
    readback=metrics.get("as5600",{})
    if "reason" in readback: add("output_filter","Decision",readback["reason"])
    output=metrics.get("output_correction",{})
    load=metrics.get("loaded_output",{})
    if load and "output_map" in rows:
        rows["output_map"]["criterion"]="Improve independent agreement in both travel directions under each preload, then check unloaded returns."
        if "nominal_torque_nm" in load:
            add("output_map","Opposing preload",f"±{load['nominal_torque_nm']:.4f} N·m")
    for side,score in output.get("scores",{}).items():
        add("output_map",side.title()+" · RMS",f"{score['active_deg']:.4f}° → {score['candidate_deg']:.4f}°")
        if "candidate_peak_deg" in score:
            add("output_map",side.title()+" · peak",f"{score['active_peak_deg']:.4f}° → {score['candidate_peak_deg']:.4f}° · {score['improved_sectors']}/{score['total_sectors']} sectors improved")
    if output.get("local_returns"): add("output_map","Local returns",output["local_returns"].get("reason"))
    if "returns" in rows:
        add("returns","Mechanical target","±0.05 mm at 111 mm · external measurement required")
        ret=metrics.get("returns",{})
        if "feedback_goal_met" in ret:
            add("returns","Requested encoder gap",f"≤ {ret['target_deg']:g}° · "+("met" if ret["feedback_goal_met"] else "exceeded"))
    device=metrics.get("device_readback",{})
    for key,label in (("generation","Stored generation"),("map_percent","Rotor map (%)"),("alarm","Alarm flags")):
        add("verify",label,device.get(key))
    enriched=[]
    for key in [*STAGES,*(k for k in rows if k not in STAGES)]:
        if key not in rows: continue
        step=rows[key]
        if key in STAGES:
            step.setdefault("short",STAGES[key][0])
            if not archived or "criterion" in step or key in ("range","drive","controller","preflight"):
                step.setdefault("criterion",STAGES[key][3])
            elif key=="output_map":
                step["criterion"]="Improve held-out agreement in both directions and test a local return at the recorded target."
            else:
                step["criterion"]="This archive did not record a numeric threshold."
            step["benefit"]=BENEFITS[key]
        if facts[key]: step["facts"]=facts[key]
        if key in charts: step["plots"]=charts[key]
        enriched.append(step)
    return enriched


def tracking_plot(runs):
    curves=[]
    for name,repeats in runs.items():
        for side in ("above","below"):
            values=[r.get(side,{}).get("mean_abs_counts") for r in repeats]
            if values and all(v is not None for v in values):
                curves.append(dict(name=name.title()+" · "+side,x=list(range(1,len(values)+1)),y=values))
    return dict(title="Matched tracking error",x_unit="repeat",y_unit="output counts MAE",series=curves) if curves else None
