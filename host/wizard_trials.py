"""Compact measurements for the selected stage, preserving the recorded decision."""
import math


def _number(n):
    return type(n) in (int,float) and math.isfinite(n)


def _profile_label(stage,hex_payload):
    try:
        p=bytes.fromhex(hex_payload)
        if stage=="controller":
            if len(p)<5:
                return ""
            return " / ".join(str(n) for n in p[2:5]) if p[1] else "Native mode"
        if stage=="rotor":
            return f"{p[6]}% rotor map"
        labels={"observer":("Observer",16),"trajectory_feedforward":("Feedforward",32),"backlash":("Backlash",64)}
        name,bit=labels[stage]
        if not p[7]&bit:
            return name+" off"
        if len(p)>=446:
            if stage=="trajectory_feedforward":
                return f"Feedforward on · {p[435]/10:g}% PWM limit"
            if stage=="backlash":
                return f"Backlash on · {int.from_bytes(p[430:432],'little')/256:.2f} counts"
        return name+" on"
    except (IndexError,KeyError,TypeError,ValueError):
        return ""


def _direction(pairs,side,center):
    records=[p[side] for p in pairs if isinstance(p,dict) and isinstance(p.get(side),dict)]
    if not records:
        return ["No readings",""]
    quiet=[r["quiet_ms"] for r in records if type(r.get("settled")) is bool and _number(r.get("quiet_ms"))]
    lines=[]
    if len(quiet)==len(records):
        lines.append(f"{sum(r['settled'] for r in records)}/{len(records)} settled")
        legs=[r.get("settling_legs",{}) for r in records]
        if all(_number(entry.get(key,{}).get("quiet_ms")) for entry in legs for key in ("departure","return_to_target")):
            for key,title in (("departure","Approach"),("return_to_target","Return")):
                lines.append(f"{title} {min(entry[key]['quiet_ms'] for entry in legs):.0f} ms minimum")
        else:
            lines.append(f"{min(quiet):.0f} ms minimum")
    error=[abs(r["final_counts"]-center)*360/4096 for r in records if _number(center) and _number(r.get("final_counts"))]
    if len(error)==len(records):
        lines.append(f"{max(error):.2f}° worst final error")
    return [lines[0]," · ".join(lines[1:])] if lines else ["Recorded","No endpoint score recorded"]


def controller_diagnostics(pairs):
    """Summarize four scored returns per setting. Each approach has a separate effort window."""
    summaries={}
    for name in ("active","candidate"):
        group=pairs.get(name,[])
        if not isinstance(group,list) or len(group) not in (2,4) or not all(isinstance(p,dict) and all(isinstance(p.get(s),dict)
                                    for s in ("above","below")) for p in group):
            continue
        returns=[(i,side,p[side]) for i,p in enumerate(group,1) for side in ("above","below")]
        bins=[r.get("model_pwm_samples",{}) for _,_,r in returns]
        if not all(isinstance(b,dict) for b in bins):
            continue
        interval=bins[0].get("interval")
        fields=("below","inside","above")
        if (not isinstance(interval,(list,tuple)) or len(interval)!=2 or
                not all(_number(n) for n in interval) or not 0<=interval[0]<=interval[1] or
                not all(b.get("interval")==interval and all(type(b.get(k)) is int and b[k]>=0 for k in fields)
                        and sum(b[k] for k in fields)==b.get("total") and b["total"]>0 for b in bins)):
            continue
        total=sum(b["total"] for b in bins)
        counts=[sum(b[k] for b in bins) for k in fields]
        domain=f"The speed model covers {interval[0]/10:g}–{interval[1]/10:g}% PWM. Scored returns had "+", ".join(
            f"{n}/{total} samples {label} ({n/total:.1%})" for label,n in zip(("below","within","above"),counts))+"."
        legs=[]
        for i,side,r in returns:
            for key,title,stop in (("departure","approach","departure"),("return","return","return_to_target")):
                legs.append((f"Pair {i} from {side}, {title}",r.get("terminal_effort",{}).get(key,{}),
                             r.get("settling_legs",{}).get(stop,{}),title))
        issues=[leg for leg in legs if leg[1].get("state")=="hunting"]
        missed=[leg for leg in legs if leg[3]=="return" and leg[2].get("settled") is False
                and _number(leg[2].get("quiet_ms"))]
        finding=""
        sample=None
        if issues:
            label,effort,sample,_=issues[0]
            windows=effort.get("windows",[])
            if len(windows)==2 and all(type(x.get("reversals")) is int for x in windows):
                finding=(f" {label} had {windows[0]['reversals']} and {windows[1]['reversals']} observed high PWM reversals "
                         "in successive 100 ms windows.")
        elif missed:
            label,_,sample,_=min(missed,key=lambda leg:leg[2]["quiet_ms"])
            finding=f" {label} stayed within both shaft motion limits for {sample['quiet_ms']:.0f} of the required 150 ms."
        elif all(leg[1].get("state")=="clear" for leg in legs):
            finding=f" All {len(legs)} legs passed the terminal PWM checks."
        if finding and sample and all(_number(sample.get(k)) for k in
                                      ("motor_span_ticks","motor_span_output_counts","output_span_counts")):
            unit="output count" if sample["output_span_counts"]==1 else "output counts"
            finding+=(f" Over the last 200 ms, the AS5600 spanned {sample['output_span_counts']:g} {unit} "
                      f"and the MT6701 spanned {sample['motor_span_ticks']:g} ticks "
                      f"({sample['motor_span_output_counts']:.2f} output counts).")
        summaries[name]=domain+finding
    return summaries


def matched(stage,receipt,center,directional=None):
    if not isinstance(receipt,dict) or type(receipt.get("accepted")) is not bool:
        return None
    expected=receipt.get("proposed" if receipt["accepted"] else "base")
    if not expected or receipt.get("stored")!=expected:
        return None
    labels=[_profile_label(stage,receipt.get(k,"")) for k in ("base","proposed")]
    if not all(labels):
        return None
    groups=(("",receipt.get("comparisons")),)
    matrix=receipt.get('workload_matrix')
    if stage in ('observer','trajectory_feedforward') and isinstance(matrix,dict):
        outcomes={'accepted':'Repeated benefit','no_benefit':'No resolved benefit',
                  'rejected':'Not accepted','inconclusive':'Inconclusive'}
        groups=[(f"{r['case']['speed_counts_s']} counts/s / {r['case']['amplitude_counts']} counts "
                 f"({outcomes.get(r['assessment']['outcome'],'Incomplete')}) · ",r['comparisons'])
                for r in matrix.get('results',[]) if all(len(r.get('comparisons',{}).get(k,[]))==2 for k in ('active','candidate'))]
    if stage=="backlash":
        if not isinstance(directional,dict):
            return None
        groups=[(phase.title()+" load · ",directional.get(phase)) for phase in ("positive","negative")]
    rows=[]
    for load,pairs in groups:
        if not isinstance(pairs,dict) or not all(isinstance(pairs.get(s),list) and pairs[s] for s in ("active","candidate")):
            return None
        for name,label in zip(("active","candidate"),labels):
            status=(("Previous setting" if receipt["accepted"] else "Kept") if name=="active" else
                    ("Saved and verified" if receipt["accepted"] else "Tested · not saved"))
            rows.append([[load+label,status],*[_direction(pairs[name],s,center) for s in ("below","above")]])
    note=("Both the approach to the starting point and the return to target need 150 ms within the motion limits. "
          "AS5600 may span one output count and MT6701 up to 1,380 motor ticks (one output count). "
          "Spans below cover the last 200 ms. Values in the measurements run from installed to trial settings.")
    if stage=="controller":
        note="Gains are position P / speed P / speed I. "+note
    if stage in ('observer','trajectory_feedforward') and isinstance(matrix,dict):
        note=(matrix.get('assessment',{}).get('reason','')+' Each workload uses its own A/B/B/A comparison. '
              'Feature activity is checked on each return lease; the flag proves occurrence, not duration. '+note)
    report=dict(title="Settings compared on the servo",note=note,columns=["Setting","From below","From above"],rows=rows)
    if stage=="controller" and not receipt["accepted"]:
        report["controller_diagnostics"]=controller_diagnostics(receipt["comparisons"])
    return report


def standing(receipt,center,*,installed_profile=True):
    """A and B are repeats of the same installed bytes, not a changed candidate."""
    label=_profile_label("controller",receipt["base"])
    return dict(title="Installed gains qualified on the servo",
                note="Gains are position P / speed P / speed I. A and B used "+
                     ("the same installed profile" if installed_profile else "the installed gains under the same isolated measurement profile")+" in ABBA order. "
                     "No changed candidate was calculated. All four return pairs passed the physical checks; "
                     f"the unchanged profile was read back at generation {receipt['generation']}.",
                columns=["Setting","From below","From above"],
                rows=[[[label,f"Installed {name} · verified"],
                       *[_direction(receipt["comparisons"][key],side,center) for side in ("below","above")]]
                      for key,name in (("active","A"),("candidate","B"))])


def stage_report(key,metrics):
    if key=="range":
        data=metrics.get("drive_range") or {}
        levels={}
        for p in data.get("probes") or []:
            if isinstance(p,dict) and _number(p.get("level")) and p.get("physical_sign") in (-1,1) and type(p.get("working")) is bool:
                levels.setdefault(p["level"],{1:[],-1:[]})[p["physical_sign"]].append(p["working"])
        selected=data.get("working_pwm",[])
        qualified=(isinstance(selected,(list,tuple)) and len(selected)==2 and
                   all(_number(n) for n in selected))
        if not levels or (not qualified and data.get("state") not in ("rejected","inconclusive")):
            return None
        rows=[]
        # A stopped search still has useful measured starts, but no accepted boundaries.
        shown=dict.fromkeys(selected) if qualified else sorted(levels)[-3:]
        for level in shown:
            if level not in levels:
                continue
            label=("Lower limit" if level==selected[0] else "Upper limit") if qualified else "Tested"
            cells=[[f"{level/10:g}% PWM",label]]
            for sign in (-1,1):
                starts=levels[level][sign]
                cells.append([f"{sum(starts)}/{len(starts)} sustained" if starts else "No readings",""])
            rows.append(cells)
        title="Usable drive range" if qualified else "Starts recorded before the search stopped"
        note=("Starts from rest at the selected limits. The graph shows the tested levels." if qualified else
              "Highest tested levels. The count shows how many starts produced sustained motion. No working range was confirmed.")
        return dict(title=title,note=note,
                    columns=["Drive level","Decreasing","Increasing"],rows=rows) if rows else None
    if key=="drive":
        bands=(metrics.get("motor_model") or {}).get("validation_bands") or []
        rows=[]
        for b in bands:
            if not isinstance(b,dict):
                continue
            span,relative=b.get("pwm",[]),b.get("relative_rmse")
            if not isinstance(span,(list,tuple)) or len(span)!=2 or not all(_number(n) for n in span) or not _number(relative) or relative<0:
                continue
            effect=f"{abs(1-relative)*100:.1f}% "+("lower" if relative<1 else "higher") if relative!=1 else "Equal error"
            rows.append([[f"{span[0]/10:g}–{span[1]/10:g}% PWM",""],[effect,""],
                         ["Passed" if b.get("improves_baseline") is True else "Did not pass",""]])
        return dict(title="Speed prediction on the independent pass",note="The measured model must predict speed better than the baseline in every band.",
                    columns=["Drive level","Prediction error","Result"],rows=rows) if rows else None
    event=(metrics.get("commissioning") or {}).get(key) or {}
    latest=event.get("trial_report")
    if key=="controller" and not latest:
        latest=(metrics.get("controller_standing") or {}).get("trial_report")
    if key=="rotor" and not latest:
        from rotor_window_report import summarize, table
        acquisition=metrics.get("rotor_acquisition") or {}
        prefix=acquisition.get("fit_recording_prefix")
        if not prefix and acquisition.get("attempts"):
            prefix=acquisition["attempts"][-1].get("prefix")
        timing=(metrics.get("rotor_coverage") or {}).get("planner_timing") or summarize(acquisition,prefix)
        if timing:
            return table(timing)
    if not latest:
        return None
    first=(metrics.get("controller_first_trial") or {}).get("trial_report") if key=="controller" else None
    if not first:
        return latest
    rows=[]
    for attempt,report in enumerate((first,latest),1):
        for setting,*columns in report["rows"]:
            status="Reference" if attempt==1 and setting[1]=="Kept" else setting[1]
            rows.append([[setting[0],f"Trial {attempt} · {status}"],*columns])
    combined=dict(latest,rows=rows)
    if (event.get("accepted") is False and len(first["rows"])==len(latest["rows"])==2 and rows[1][0][0]!=rows[-1][0][0]
            and first.get("controller_diagnostics") and latest.get("controller_diagnostics")):
        combined["trial_findings"]=[
            [f"Trial {attempt} · {role}",report["controller_diagnostics"][name]]
            for attempt,report in enumerate((first,latest),1)
            for name,role in (("active","Installed gains"),("candidate","Proposed gains"))
            if name in report["controller_diagnostics"]]
        combined["note"]+=" For a free shaft, inspect the last 200 ms of the PWM and both angle traces on the flagged leg. Open Measurement details to see how often each controller used PWM outside the tested model range."
    return combined
