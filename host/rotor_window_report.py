"""Explain how much of the commanded motion was observable for the rotor fit."""
import math

from calibration.analysis import ROTOR_PLANNER_SELECTION
from rotor_coverage_replay import sweep_labels


def summarize(acquisition, prefix):
    speeds=acquisition.get("sweep_speeds")
    refs=acquisition.get("reference")
    if (acquisition.get("sample_selection")!=ROTOR_PLANNER_SELECTION or not prefix or
            not isinstance(refs,dict) or not isinstance(speeds,list) or len(speeds)!=4 or
            any(type(speed) is not int or not 1<=speed<=80 for speed in speeds)):
        return None
    try:
        sweeps=sweep_labels(acquisition,prefix,allow_planned=True)
    except (KeyError, TypeError, ValueError):
        return None
    by_speed={}
    for fold,speed,label in sweeps:
        for leg in range(1,5):
            ref=refs.get(f"{label}-{leg}")
            if not ref or ref.get("state")!="captured":
                continue
            if (ref.get("speed")!=speed or not isinstance(ref.get("command_windows"),list) or
                    not isinstance(ref.get("turns"),list)):
                return None
            spans=[]
            for pair in ref["command_windows"]:
                if not isinstance(pair,(list,tuple)) or len(pair)!=2 or any(type(t) is not int for t in pair):
                    return None
                duration=(pair[1]-pair[0]) & 0xffffffff
                if duration>=1<<31:
                    return None
                spans.append(duration/6e6)
            totals=by_speed.setdefault(speed,dict(speed=speed,legs=0,longest_s=0.,turns=0,qualified=0,
                                        supplemental_legs=0,nominal_pair_s=2*16384/(1380*speed)))
            totals["legs"]+=1
            totals["supplemental_legs"]+=int(label.endswith("-supplement"))
            totals["longest_s"]=max(totals["longest_s"],max(spans,default=0.))
            for turn in ref["turns"]:
                if not isinstance(turn,dict) or type(turn.get("accepted")) is not bool:
                    return None
                totals["turns"]+=1
                totals["qualified"]+=int(turn["accepted"])
    if not by_speed:
        return None
    timing=list(by_speed.values())
    return dict(speeds=timing,legs=sum(t["legs"] for t in timing),expected_legs=4*len(sweeps),
                supplemental_legs=sum(t["supplemental_legs"] for t in timing),turns=sum(t["turns"] for t in timing),
                qualified=sum(t["qualified"] for t in timing))


def annotate(coverage,acquisition,diagnostic=None):
    if not isinstance(coverage,dict) or not isinstance(acquisition,dict):
        return
    report=summarize(acquisition,coverage.get("recording_prefix"))
    if not report:
        return
    coverage["planner_timing"]=report
    if isinstance(diagnostic,dict) and diagnostic.get("recording_prefix")==coverage.get("recording_prefix"):
        prefix=coverage["recording_prefix"]
        names=(f"{prefix}-{fold}{repeat}-{leg}" for fold in range(1,5)
               for repeat in ("","-repeat") for leg in range(1,5))
        legs={name for name in names if acquisition["reference"].get(name,{}).get("state")=="captured"}
        observed={t["leg"] for t in diagnostic.get("turns",[]) if isinstance(t,dict) and t.get("leg") in legs
                  and type(t.get("speed_counts_s")) in (int,float) and math.isfinite(t["speed_counts_s"])
                  and t["speed_counts_s"]>0}
        if observed:
            report["moving_legs"]=len(observed)
            report["diagnostic_legs"]=len(legs)
    if (coverage.get("passed") is not False or report["legs"]!=report["expected_legs"] or
            any(item["state"]=="planned" for item in acquisition.get("supplemental_sweeps",[]))):
        return
    missing=[]
    for fold in coverage.get("folds",[]):
        if (not isinstance(fold,dict) or type(fold.get("fold")) is not int or
                not 1<=fold["fold"]<=4 or fold.get("speed")!=acquisition["sweep_speeds"][fold["fold"]-1] or
                not isinstance(fold.get("holdout"),dict)):
            continue
        for side in ("increasing","decreasing"):
            counts=fold.get("holdout",{}).get(side)
            if isinstance(counts,list) and len(counts)==16 and all(type(v) is int and v==0 for v in counts):
                missing.append(f"pass {fold['fold']} at {fold['speed']} counts/s ({side})")
    if report["turns"]==0 and all(t["longest_s"]<t["nominal_pair_s"]/1.2 for t in report["speeds"]):
        # Even the fastest admissible motor travel (+20%) could not fit two turns.
        reason="Planner readings left no interval long enough to check two consecutive motor turns. Motor steadiness remains undetermined."
    elif report["turns"] and not report["qualified"]:
        reason=f"Measured {report['turns']} complete motor turns inside verified planner intervals. No consecutive pair was verified at the requested speed."
    elif missing:
        reason=("No motor phase had a qualifying measurement on "+", ".join(missing)+". "
                "Those directions lacked two consecutive motor turns with verified speed and usable phase samples.")
    else:
        action="Repeat Rotor with the same clear shaft travel to measure the missing phases."
        if coverage.get("folds") and not coverage["reason"].endswith(action):
            coverage["reason"]+=" "+action
        return
    reason+=" Repeat Rotor with the same clear shaft travel to collect complete measurement windows."
    coverage.setdefault("phase_coverage_reason",coverage.get("reason",""))
    coverage["reason"]=reason


def table(report):
    rows=[]
    for t in report["speeds"]:
        extra=t.get("supplemental_legs",0)
        moves=f"{t['legs']} moves"+(f", including {extra} additional moves" if extra else "")
        rows.append([[f"{t['speed']} counts/s",moves],
                     [f"{t['longest_s']:.2f} s",f"{t['turns']} full motor turns measured across all intervals"],
                     [f"{t['nominal_pair_s']:.2f} s","At the set speed"],
                     [str(t["qualified"]),"Turns in consecutive pairs at the set speed"]])
    note="Set speed uses output encoder counts per second. The expected time assumes steady motion."
    if report.get("moving_legs"):
        count=report.get("diagnostic_legs",report["legs"])
        scope=" base" if report.get("supplemental_legs") else ""
        note+=f" The motor encoder separately recorded a full turn on {report['moving_legs']} of {count}{scope} moves."
    return dict(title="Time to observe two motor turns",note=note,
                columns=["Set speed","Longest verified planner interval","Expected time for two turns","Qualified motor turns"],rows=rows)
