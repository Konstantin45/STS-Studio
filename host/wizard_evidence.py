"""Small stage-specific observations from live measurements or verified run archives."""
from guided_calibration import STAGES, PRECISION_STAGES, description, stage_warnings, classify_recovery, measurement_note
from wizard_tasks import measured, observations, return_pairs
from wizard_trials import stage_report


BENEFITS = {
    "preflight":"Establishes the address, angle frame and allowed travel.",
    "encoders":"Checks whether both shafts can provide usable feedback.",
    "output_filter":"Tests angle jitter against sensitivity to small reversals.",
    "range":"Finds the drive interval that moves this servo repeatably.",
    "drive":"Predicts shaft speed from applied motor drive.",
    "controller":"Tests whether new loop gains improve tracking on the real servo.",
    "observer":"Estimates speed and disturbances between motor encoder samples.",
    "trajectory_feedforward":"Helps the shaft follow changes in commanded speed.",
    "backlash":"Takes up measured clearance as the load reverses.",
    "rotor":"Corrects periodic motor torque and directional friction.",
    "output_map":"Corrects periodic disagreement between the two encoders.",
    "fixed_output":"Measures motor travel under opposing drive with the output clamped.",
    "returns":"Quantifies the directional return gap at a single target.",
    "verify":"Confirms the profile that the servo will use after restart.",
}


def comparison_rows(runs):
    rows=[]
    for i,(before,after) in enumerate(zip(runs.get("active",[]),runs.get("candidate",[])),1):
        for side in ("below","above"):
            a,b=before.get(side,{}),after.get(side,{})
            if not all(k in obs for obs in (a,b) for k in ("mean_abs_counts","rms_pwm")): continue
            detail=(f"{a['mean_abs_counts']:.3f} → {b['mean_abs_counts']:.3f} counts MAE · "
                    f"{a['rms_pwm']/10:.2f}% → {b['rms_pwm']/10:.2f}% PWM RMS")
            if a.get("tracking") and b.get("tracking"):
                def interval(obs):
                    return f"{obs['tracking']['lower']:.2f}–{obs['tracking']['upper']:.2f}"
                detail=f"Planner tracking error {interval(a)} → {interval(b)} counts"
                if a["tracking"].get("effort") and b["tracking"].get("effort"):
                    ea,eb=a["tracking"]["effort"],b["tracking"]["effort"]
                    detail+=(f" · Moving RMS drive {ea['lower']/10:.2f}–{ea['upper']/10:.2f}% → "
                             f"{eb['lower']/10:.2f}–{eb['upper']/10:.2f}% · Holding RMS drive "
                             f"{ea['hold']/10:.2f}% → {eb['hold']/10:.2f}%")
                if a.get("model_pwm_samples") and b.get("model_pwm_samples"):
                    da,db=a["model_pwm_samples"],b["model_pwm_samples"]
                    lo,hi=da["interval"]
                    detail+=(f" · Within the model's {lo/10:g}–{hi/10:g}% PWM interval: "
                             f"{da['inside']}/{da['total']} → {db['inside']}/{db['total']} samples")
            if all(type(obs.get("settled")) is bool and measured(obs.get("quiet_ms")) for obs in (a,b)):
                def endpoint(obs):
                    return f"{obs['quiet_ms']:.1f} ms ({'settled' if obs['settled'] else 'below 150 ms'})"
                detail+=f" · Shorter of approach and return: {endpoint(a)} → {endpoint(b)}"
            rows.append([f"{side.title()} · {i}",detail])
            for key,title in (("departure","Approach to starting point"),("return_to_target","Return to target")):
                active,trial=[obs.get("settling_legs",{}).get(key,{}) for obs in (a,b)]
                fields=("output_quiet_ms","motor_quiet_ms","output_span_counts","motor_span_ticks","motor_span_output_counts")
                if not all(measured(obs.get(k)) for obs in (active,trial) for k in fields):
                    continue
                rows.append([f"{side.title()} · {i} · {title}",
                             f"AS5600 {active['output_quiet_ms']:.1f} → {trial['output_quiet_ms']:.1f} ms in range, "
                             f"span {active['output_span_counts']:g} → {trial['output_span_counts']:g} counts. "
                             f"MT6701 {active['motor_quiet_ms']:.1f} → {trial['motor_quiet_ms']:.1f} ms in range, "
                             f"span {active['motor_span_ticks']:g} → {trial['motor_span_ticks']:g} ticks "
                             f"({active['motor_span_output_counts']:.2f} → {trial['motor_span_output_counts']:.2f} output counts)."])
    return rows


def attach(steps, metrics, archived=False, *, expand_legacy=True):
    rows={s.get("id"):dict(s) for s in steps}
    # Old runs grouped measured range and matched controller trials into other stages.
    for key,data in (("range",metrics.get("drive_range",{})),
                     ("controller",metrics.get("commissioning",{}).get("controller",{}))):
        if not (archived and expand_legacy) or key in rows or not data: continue
        if key=="controller" and type(data.get("accepted")) is bool and type(data.get("generation")) is int:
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
    from holding_evidence import observations as holding_observations
    hold_plots={}
    for hold in holding_observations(metrics):
        stage=hold.get('stage')
        label=hold.get('profile','installed').title()
        case=hold.get('workload',{}).get('id','')
        if case: label+=' · '+case
        add(stage,label+' holding',f"{hold['duration_ms']/1000:.2f} s · MT span {hold['motor_span_ticks']:g} ticks · "
            f"repeated travel {hold['repeated_travel_ticks']:g} ticks. {hold['reason']}")
        points=hold.get('trace',[])
        if stage in rows and points:
            key=(stage,hold['goal_counts'],case)
            hold_plots.setdefault(key,[]).append(dict(name=label,x=[p[0] for p in points],y=[p[1] for p in points]))
    for (stage,goal,case),series in hold_plots.items():
        charts.setdefault(stage,[]).append(dict(title=f"Extended holding at {goal*360/4096:.2f}°"+(f" · {case}" if case else ''),
            x_unit='s',y_unit='MT motion (output counts)',series=series))
    for key,entries in metrics.get('map_effort_warnings',{}).items():
        for entry in entries:
            if measurement_note(entry): add(key,'Measurement note',entry.get('reason'))
    def conditions(item):
        if all(measured(item.get(k)) for k in ("supply_v","temperature_c","position_counts")):
            return f"{item['supply_v']:.1f} V · {item['temperature_c']} °C · output {item['position_counts'] * 360 / 4096:.2f}°"
    add("preflight","Starting conditions",conditions(metrics.get("start_conditions",{})))
    limits=metrics.get("effort_limits",{})
    if limits:
        for key,label in (("wizard","Wizard ceiling"),("native_max","STS maximum torque setting"),
                          ("native_runtime","STS runtime torque setting"),("dual","Saved dual-feedback limit"),
                          ("guarded","Motion guard limit"),("direct_pulse","Direct-pulse limit")):
            if measured(limits.get(key)):
                add("preflight",label,f"{limits[key]/10:g}% PWM")
    for stage,profiles in metrics.get("measurement_profiles",{}).items():
        key="controller" if stage in ("controller-active","controller-candidate") else stage
        for profile in profiles:
            initial=conditions(profile)
            if initial:
                label={"controller-active":"Installed gains","controller-candidate":"Trial gains"}.get(stage,"Before motion")
                if metrics.get("controller_standing",{}).get("state")=="verified" and stage.startswith("controller-"):
                    label="Installed gains · "+("A" if stage=="controller-active" else "B")
                add(key,label,initial)
    encoders=metrics.get("encoder_health",{})
    if encoders.get("method")=="timed_direct_pwm":
        pulses=[p for p in encoders.get("pulses",[]) if measured(p.get("applied_pwm"))]
        if pulses:
            levels=sorted({abs(p["applied_pwm"])/10 for p in pulses})
            add("encoders","Direct drive",f"{len(pulses)} measured pulses at "+", ".join(f"{v:g}%" for v in levels)+" PWM")
            stops=[p.get("released_stop",{}) for p in pulses]
            verified=[s["window_ms"] for s in stops if measured(s.get("stop_to_rest_ms")) and measured(s.get("window_ms"))]
            if len(verified)!=len(pulses):
                add("encoders","Pulses with verified rest",f"{len(verified)} of {len(pulses)}")
            if verified:
                add("encoders","Shortest verified rest",f"{min(verified):.0f} ms with torque released")
    for name,sensor in encoders.get("sensors",{}).items():
        if measured(sensor.get("stationary_span_counts")):
            detail=f"Rest span {sensor['stationary_span_counts']:g} counts"
            if type(sensor.get("errors_delta")) is int:
                detail+=f" · {sensor['errors_delta']} read errors"
            add("encoders",sensor.get("name",name),detail)
    moves=metrics.get("encoder_health",{}).get("moves",[])
    for axis in ("motor","output"):
        chart("encoders",f"{axis.title()} encoder travel","move",axis+" counts",list(range(1,len(moves)+1)),
              [(axis.title(),[m.get(axis+"_counts") for m in moves])])
    rng=metrics.get("drive_range",{})
    if rng.get("working_pwm"):
        add("range","Working interval","–".join(f"{v/10:g}" for v in rng["working_pwm"])+"% PWM")
        if "range" in rows:
            low,high=rng["working_pwm"]
            for action in ("Both directions qualified","Restored validated recording"):
                if rows["range"].get("detail")==f"{action} at {low}–{high} PWM.":
                    rows["range"]["detail"]=f"{action} at {low/10:g}–{high/10:g}% PWM."
    if metrics.get("resumed_drive"): add("range","Source","Verified motor recording")
    probes=rng.get("probes",[])
    for sign,name in ((1,"positive"),(-1,"negative")):
        samples=[p for p in probes if p.get("physical_sign")==sign]
        chart("range","PWM probes · "+name,"PWM (%)","motor counts",[p["level"]/10 for p in samples],
              [("Measured travel",[p.get("displacement_motor_counts") for p in samples])])
        variable=sorted({p["level"] for p in samples if p.get("working") is True}
                        & {p["level"] for p in samples if p.get("working") is False})
        if variable:
            add("range","Inconsistent starts · "+name,", ".join(f"{v/10:g}%" for v in variable)+" PWM")
    series=metrics.get("motor_model",{}).get("series",[])
    starts=metrics.get("motor_start_conditions",{})
    confirmed=[s for s in starts.values() if s.get("qualified") and measured(s.get("first_edge_delay_ms"))]
    if confirmed:
        add("drive","Verified starts",f"{len(confirmed)} blocks started from measured rest")
        delays=[s["first_edge_delay_ms"] for s in confirmed]
        add("drive","Rest sample to first PWM edge",f"{min(delays):.1f}–{max(delays):.1f} ms on the servo clock")
    timing=metrics.get("acquisition_timing",{})
    for key,label in (("interval_ms","Snapshot interval"),("host_read_ms","Host read round trip"),
                      ("motor_age_ms","Motor sample age"),("output_age_ms","Output sample age")):
        if timing.get(key):
            item=timing[key]
            add("drive",label,f"{item['median']:.2f} ms median · {item['p95']:.2f} ms at 95% · {item['max']:.2f} ms max")
    chart("drive","Held-out speed error","PWM (%)","output counts/s",[v["level"]/10 for v in series],
          [(label,[v.get(key) for v in series]) for key,label in (("model_rmse","Model"),("sign_mean_rmse","Baseline"))])
    compared=[v for v in series if v.get("model_rmse") is not None and v.get("sign_mean_rmse") is not None]
    if compared:
        missed=sorted(v["level"] for v in compared if v["model_rmse"] >= v["sign_mean_rmse"])
        add("drive","Lower error than baseline",f"{len(compared)-len(missed)} of {len(compared)} duty levels")
        if missed:
            add("drive","At or above baseline",", ".join(f"{d/10:g}%" for d in missed))
    for b in metrics.get("motor_model",{}).get("validation_bands",[]):
        if b.get("pwm") and "relative_rmse" in b:
            add("drive","–".join(f"{v/10:g}" for v in b["pwm"])+"% PWM",f"{b['relative_rmse']:.3f} × baseline RMS (target < 1)")
    tuning=metrics.get("controller_tuning",{})
    standing=metrics.get("controller_standing",{})
    if standing.get("state")=="verified":
        add("controller","Gain selection",tuning.get("reason"))
        add("controller","Verified installed gains"," / ".join(str(standing["gains"][k]) for k in ("position_gain","velocity_kp","velocity_ki")))
    first_dual=tuning.get("baseline_mode")=="Native"
    if first_dual: add("controller","Control comparison","Native versus Dual feedback with motor position")
    drive_compensation=metrics.get("drive_compensation",{})
    add("controller","Drive correction",drive_compensation.get("reason"))
    common_map=metrics.get("controller_rotor_map",{})
    if measured(common_map.get("percent")):
        add("controller","Rotor map on both settings",f"{common_map['percent']}% · {common_map['source']}")
    planner=metrics.get("controller_planner_velocity",{})
    if planner:
        add("controller","Planner velocity in the speed target"," · ".join(
            f"{label} {'on' if planner[field] else 'off'}" for field,label in
            (("active","A"),("candidate","B"),("stored","Saved")) if field in planner))
    for field,label in (("baseline_gains","Active P / speed P / I"),("candidate_gains","Candidate P / speed P / I"),
                        ("stored_gains","Stored P / speed P / I")):
        if tuning.get(field): add("controller","Initial Dual P / speed P / I" if first_dual and field=="baseline_gains" else label," / ".join(str(tuning[field].get(k,"—")) for k in ("position_gain","velocity_kp","velocity_ki")))
    for k in PRECISION_STAGES:
        report=metrics.get(k,{})
        add(k,"Result",report.get("reason"))
        sources=report.get("source_runs",[])
        if sources: add(k,"Source runs",", ".join(sources))
        validation=report.get("validation",{})
        cadence=(validation.get("capture") or {}).get("median_interval_ms")
        sparse=k=="observer" and validation.get("native_prediction")=="unverified" and measured(cadence)
        if sparse:
            add(k,"Native-rate prediction",f"Unverified. Median interval between recorded motor positions: {cadence:.2f} ms.")
        for direction,label in ((1,"Increasing"),(-1,"Decreasing")):
            bands=[b for b in validation.get("bands",[]) if b.get("direction")==direction]
            unit="output counts" if k=="observer" else "PWM counts"
            if bands:
                reference="Constant-speed prediction" if k=="observer" else "Speed-only PWM estimate"
                candidate="Observer prediction" if k=="observer" else "Inverse-dynamics PWM estimate"
                title=(f"{label} drive · recorded prediction error ({cadence:.2f} ms)" if sparse else
                       label+" drive · held-out prediction error")
                chart(k,title,"PWM (%)",unit,
                      [(b["low"]+b["high"])/20 for b in bands],
                      [(name,[b.get(field) for b in bands]) for name,field in ((reference,"baseline_rmse"),(candidate,"candidate_rmse"))])
        geometry=validation.get("calibrated_loads_nm",[])
        if geometry: add(k,"Measured load magnitudes",", ".join(f"{m:.4g} N·m" for m in geometry))
        p=report.get("parameters") or {}
        if "slack_q8" in p: add(k,"Gear clearance",f"{p['slack_q8']*360/(256*4096):.4f}°")
        if "speed_limit_counts_s" in p: add(k,"Identified speed limit",f"{p['speed_limit_counts_s']*360/4096:.2f}°/s")
        if "feedforward_limit_pwm" in p: add(k,"Feedforward limit",f"{p['feedforward_limit_pwm']/10:g}% PWM")
        for direction,pairs in report.get("directional_comparisons",{}).items():
            for label,detail in comparison_rows(pairs): add(k,direction.title()+" load · "+label,detail)
    for k in ("controller","rotor",*PRECISION_STAGES):
        event=metrics.get("commissioning",{}).get(k,{})
        if k=="controller" and not event:
            event=standing
        workload_rows=precision_comparison_rows(metrics.get(k,{})) if k in ('observer','trajectory_feedforward') else []
        if k in facts: facts[k].extend(workload_rows or event.get("observations",[]))
        workload_plots=precision_tracking_plots(metrics.get(k,{})) if k in ('observer','trajectory_feedforward') else []
        if k in rows and workload_plots:
            charts.setdefault(k,[]).extend(workload_plots)
        elif k in rows and event.get("tracking_plot"):
            charts.setdefault(k,[]).append(event["tracking_plot"])
    folds=metrics.get("rotor",{}).get("folds",[])
    turned=metrics.get("rotor_turn_diagnostic",{})
    if turned and "rotor" in rows:
        from rotor_turns import chart as turn_chart
        add("rotor","Whole-turn check",turned.get("reason"))
        add("rotor","Whole-turn PWM timing",turned.get("pwm_timing","Legacy packet-time PWM"))
        domain=turned.get("inertia_model_domain",{})
        if domain and not domain["coverage"]["passed"]:
            add("rotor","Torque observability",f"Only {domain['samples']} of {domain['all_samples']} samples fall in the identified motor-model PWM range. Some phases have no usable data to separate inertia from torque.")
        graph=turn_chart(turned)
        if graph: charts.setdefault("rotor",[]).append(graph)
    acquisition=metrics.get("rotor_acquisition",{})
    if acquisition:
        if acquisition.get("gain_source"):
            add("rotor","Measurement controller",acquisition["gain_source"])
        if acquisition.get("acquisition_gains"):
            add("rotor","Temporary position P / speed P / I"," / ".join(str(v) for v in acquisition["acquisition_gains"]))
        if acquisition.get("planner_velocity_enabled"):
            label="Measurement controller readback" if acquisition.get("planner_velocity_readback") else "Requested measurement controller"
            add("rotor",label,"Planner velocity plus motor-position correction")
        if "outer_bias_suspended" in acquisition:
            add("rotor","Slow output correction","Paused during capture" if acquisition["outer_bias_suspended"] else "Normal position control")
        if "capture_map_percent" in acquisition: add("rotor","Rotor map during capture",f"{acquisition['capture_map_percent']}%")
        if acquisition.get("profile_restored"): add("rotor","After capture","Original profile verified")
    coverage=metrics.get("rotor_coverage",{})
    if (archived and "rotor" in rows and coverage.get("planner_timing") and
            rows["rotor"].get("state") in ("rejected","failed") and
            rows["rotor"].get("detail")==coverage.get("phase_coverage_reason") and coverage.get("reason")):
        rows["rotor"]["detail"]=coverage["reason"]
    phase=coverage.get("phase_deg",[])
    if phase:
        add("rotor","Phase coverage",coverage.get("reason"))
        source=coverage.get("source","")
        timing=coverage.get("pwm_timing","Legacy packet-time PWM")
        add("rotor","Coverage source",f"{source} · {timing}" if source else timing)
        counts=coverage.get("pwm_samples",{})
        if counts:
            kept=counts.get("current",0)+counts.get("previous",0)
            add("rotor","Phase-matched PWM",
                f"{kept} usable, including {counts.get('previous',0)} reconstructed from the previous duty. "
                f"{sum(counts.values())-kept} excluded.")
        minimum=coverage.get("minimum_per_bin",3)
        for key,label in (("increasing","Increasing"),("decreasing","Decreasing")):
            counts=coverage.get("pooled",{}).get(key,[])
            if len(counts)==len(phase):
                missing=", ".join(f"{angle:g}°" for angle,count in zip(phase,counts) if count==0)
                add("rotor",label+" · empty bins",missing or "None")
        chart("rotor","Rotor phase coverage · all passes","motor phase (°)","samples",phase,
              [(s.title(),coverage.get("pooled",{}).get(s,[])) for s in ("increasing","decreasing")])
        for fold in coverage.get("folds",[]):
            chart("rotor",f"Rotor phase coverage · fold {fold['fold']}","motor phase (°)","samples",phase,
                  [(kind.title()+" · "+s,fold.get(kind,{}).get(s,[]))
                   for kind in ("training","holdout") for s in ("increasing","decreasing")]+[("Minimum",[minimum]*len(phase))])
    # Python uses signed integer keys in a live run; JSON archives use strings.
    def rms(fold,key,direction):
        values=fold.get(key,{})
        return values.get(direction,values.get(str(direction)))
    for i,f in enumerate(folds,1):
        if all(rms(f,key,d) is not None for key in ("active_pwm_rmse","candidate_pwm_rmse") for d in (-1,1)):
            add("rotor",f"Fold {i} · PWM RMS"," · ".join(
                f"{d:+d} {rms(f,'active_pwm_rmse',d)/10:.2f}% → {rms(f,'candidate_pwm_rmse',d)/10:.2f}%" for d in (-1,1)))
    chart("rotor","Held-out rotor effort","fold","PWM RMS",list(range(1,len(folds)+1)),
          [(f"{label} · {d:+d}",[rms(f,key,d) for f in folds])
           for key,label in (("active_pwm_rmse","Active"),("candidate_pwm_rmse","Candidate")) for d in (-1,1)])
    pairs=return_pairs(metrics.get("returns",{}))
    for p in pairs:
        add("returns",f"Pair {p['pair']}",f"{p['signed_deg']:+.5f}°")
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
        if type(ret.get("feedback_goal_met")) is bool and measured(ret.get("target_deg")):
            add("returns","Requested encoder gap",f"≤ {ret['target_deg']:g}° · "+("met" if ret["feedback_goal_met"] else "exceeded"))
    device=metrics.get("device_readback",{})
    if device.get("purpose") in (None,"final"):
        for key,label in (("generation","Stored generation"),("map_percent","Rotor map (%)"),("alarm","Alarm flags")):
            add("verify",label,device.get(key))
    enriched=[]
    tasks=observations(metrics)
    # Preserve the executed order, including when the modern motor-only rotor capture precedes gains.
    order=rows if len(rows)==len(steps) else [*STAGES,*(k for k in rows if k not in STAGES)]
    for key in order:
        if key not in rows: continue
        step=rows[key]
        step.pop('physical_trial_qualification',None)
        if key in ('observer','trajectory_feedforward'):
            from precision_trial_evidence import displayed_proof
            proof=displayed_proof(key,metrics.get('commissioning',{}).get(key,{}),metrics.get(key,{}))
            if proof and step.get('state') in ('completed','verified'):
                step['physical_trial_qualification']=proof
                add(key,'Qualification','Accepted on matched physical workloads; the offline holdout remains inconclusive.')
        if key=="controller" and standing.get("state")=="verified" and step.get("state") in ("completed","retained","verified"):
            step.update(state="completed",detail=standing["reason"])
        if step.get("warnings"):
            step["warnings"]=[classify_recovery(w) for w in step["warnings"] if not measurement_note(w)]
            if not step['warnings']: step.pop('warnings')
        step.update(description(key))
        if key in STAGES:
            step.setdefault("short",STAGES[key][0])
            if not archived or "criterion" in step or key in ("range","drive","controller","preflight"):
                step.setdefault("criterion",STAGES[key][3])
            elif key=="output_map":
                step["criterion"]="Improve held-out agreement in both directions and test a local return at the recorded target."
            else:
                step["criterion"]="This archive did not record a numeric threshold."
            step["benefit"]=BENEFITS[key]
        if archived and step.get("state")=="running":
            step.update(state="partial",detail="Last saved progress. This stage has no recorded outcome.")
        if step.get("state") in ("pending","not_run","outside"):
            # Other stages may have read the same registers, including emergency cleanup.
            for field in ("facts","plots","plot_artifact","tasks","trial_report","physical_trial_qualification","parameter_table"):
                step.pop(field,None)
        else:
            from wizard_parameters import table as parameter_table
            parameters=parameter_table(key,metrics)
            if parameters:
                step['parameter_table']=parameters
            trial=stage_report(key,metrics)
            if trial:
                step["trial_report"]=trial
                facts[key][:0]=trial.get("trial_findings",[])
            if facts[key]: step["facts"]=facts[key]
            if key in charts: step["plots"]=charts[key]
            source_plots = metrics.get('servoproject_plots') or {}
            if key in source_plots:
                from calibration_plot_artifacts import reference
                step.pop('plots', None)
                artifact = reference(key, source_plots[key])
                if artifact:
                    step['plot_artifact'] = artifact
                else:
                    step.pop('plot_artifact', None)
            if key in tasks: step["tasks"]={**step.get("tasks",{}),**tasks[key]}
            if key=="rotor" and step.get("state") in ("completed","verified","retained","rejected","failed","stopped","inconclusive"):
                step.setdefault("tasks",{}).setdefault("trial",["skipped","A capture retry with temporary gains was not needed."
                    if step["state"] in ("completed","verified","retained") else "No capture retry with temporary gains was performed."])
            if archived and step.get("tasks"):
                step["tasks"]={name:(["partial", detail or "No final outcome recorded."] if state=="running" else [state,detail])
                               for name,(state,detail) in step["tasks"].items()}
        enriched.append(step)
    return enriched


def individual(stage,metrics,*,archived=False):
    """Compact observations for the same stage rail in stand-alone tests and archives."""
    keys={"drive":["range","drive"],"rotor":["rotor"],"returns":["returns"],
          "fixed_output":["fixed_output"],"output_map":["output_map"]}.get(stage,[])
    keys=["preflight",*keys,"verify"]
    evidence={s["id"]:s for s in attach([dict(id=key) for key in keys],metrics,
                                        archived=archived,expand_legacy=False)}
    for key,step in evidence.items():
        warnings=stage_warnings(metrics,key)
        if warnings:
            step["warnings"]=warnings
    data={key:metrics[key] for key in ("device_readback","profile_decision") if key in metrics}
    if metrics.get("drive_range"): data["drive_range"]={"state":metrics["drive_range"].get("state")}
    comparison=metrics.get("comparison") or {}
    if all(comparison.get(name) for name in ("active","candidate")): data["comparison"]=True
    if metrics.get("rotor_acquisition"):
        data["rotor_acquisition"]={"attempts":[{key:a[key] for key in ("prefix","gains","verified_segments","reason","state") if key in a}
                                              for a in metrics["rotor_acquisition"].get("attempts",[])]}
    return dict(individual_evidence=evidence,individual_metrics=data)


def precision_workload_label(case):
    speed=case['speed_counts_s']*360/4096
    travel=case['amplitude_counts']*360/4096
    return f"{speed:.2f}°/s · {travel:.2f}° travel"


def precision_comparison_rows(report):
    """Keep numeric tracking and effort evidence attached to its actual workload."""
    rows=[]
    for result in (report.get('workload_matrix') or {}).get('results',[]):
        label=precision_workload_label(result['case'])
        rows.extend([f"{label} · {name}",detail]
                    for name,detail in comparison_rows(result.get('comparisons',{})))
    return rows


def precision_tracking_plots(report):
    """Show every recorded workload rather than only the legacy short comparison."""
    plots=[]
    for result in (report.get('workload_matrix') or {}).get('results',[]):
        graph=tracking_plot(result.get('comparisons',{}))
        if graph:
            graph['title']=precision_workload_label(result['case'])+' · Tracking'
            plots.append(graph)
    return plots


def tracking_plot(runs):
    curves=[]
    planner=any(r.get("above",{}).get("tracking") for r in runs.get("active",[]))
    for name,repeats in runs.items():
        for side in ("above","below"):
            values=([r.get(side,{}).get("tracking",{}).get("upper") for r in repeats] if planner else
                    [r.get(side,{}).get("mean_abs_counts") for r in repeats])
            if values and all(v is not None for v in values):
                curves.append(dict(name=name.title()+" · "+side,x=list(range(1,len(values)+1)),y=values))
    if planner and curves:
        return dict(title="Tracking against the measured planner",x_unit="repeat",y_unit="upper error bound (counts)",series=curves)
    return dict(title="Matched tracking error",x_unit="repeat",y_unit="output counts MAE",series=curves) if curves else None
