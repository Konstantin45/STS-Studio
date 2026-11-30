"""Run the same commissioning analyzers on user-supplied CSV, without opening a device."""
import csv
import io
import math
from collections import defaultdict
from pathlib import Path
import sys
import threading
from uuid import uuid4

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from calibration import motor_model, optical_map, output_map, repeatability, rotor_map, shaft_report
from calibration.joint import gravity_fit, velocity_fit

COMMANDS=("analysis_import","analysis_demo")
METHODS=("shafts","repeatability","motor","rotor","output","optical","gravity","velocity")


def series(name, x, y):
    if len(x)!=len(y):
        raise ValueError("Plot vectors differ in length")
    stride=max(1,math.ceil(len(x)/1200))
    return dict(name=name,x=list(x[::stride]),y=list(y[::stride]))


def plot(title, x_unit, y_unit, *series):
    return dict(title=title,x_unit=x_unit,y_unit=y_unit,series=list(series))


def analyze(method, files, options):
    rows=[list(csv.DictReader(io.StringIO(content["csv"].lstrip("\ufeff")))) for content in files]
    if any(not r for r in rows):
        raise ValueError("Each CSV must include a header and data")
    geom={k:options[k] for k in ("clock_hz","ratio","motor_cpr","output_cpr") if k in options}
    if method=="shafts" and len(rows)==1:
        r=shaft_report(rows[0],**geom)
        t=r.pop("time_s")
        output=r.pop("output_deg")
        motor=r.pop("motor_displacement_deg")
        residual=r.pop("relative_displacement_deg")
        return r,[plot("Measured shaft displacement","s","deg",series("Output",t,[v-output[0] for v in output]),
                    series("Motor / gear ratio",t,motor)),plot("Relative shaft displacement","s","deg",series("Difference",t,residual))]
    if method=="repeatability" and len(rows)==1:
        for r in rows[0]:
            if not r.get("uncertainty_deg"):
                r.pop("uncertainty_deg",None)
        result=repeatability(rows[0])
        values=[p["signed_deg"] for p in result["pairs"]]
        return result,[plot("Directional return gap","pair","deg",series("Below minus above",list(range(1,len(values)+1)),values))]
    if method=="motor" and len(rows)==1:
        groups=[defaultdict(list),defaultdict(list)]
        for row in rows[0]:
            rep=int(row["repeat"])
            if rep not in (0,1):
                raise ValueError("Motor repeat must be 0 for training or 1 for comparison")
            groups[rep][int(row["level"])].append(row)
        r=motor_model(*groups,**geom)
        plots=[plot(f"Motor speed at PWM {x['level']}","s","output counts/s",
                    series("Measured",x["time_s"],x["observed"]),series("Predicted",x["time_s"],x["predicted"]))
               for x in r.pop("examples")]
        levels=[v["level"] for v in r["validation"]]
        plots.append(plot("Holdout speed error","PWM","output counts/s",series("Model",levels,[v["model_rmse"] for v in r["validation"]]),
                          series("Directional mean",levels,[v["sign_mean_rmse"] for v in r["validation"]])))
        return r,plots
    if method=="gravity" and len(rows)==1:
        r=gravity_fit(rows[0])
        q=r["comparison_pose_deg"]
        return r,[plot("Static support on held-out poses","deg","PWM",
                       series("Measured",q,r["measured_pwm"]),series("Fitted",q,r["predicted_pwm"]),
                       series("Constant",q,[r["constant_pwm"]]*len(q)))]
    if method=="velocity" and len(rows)==1:
        r=velocity_fit(rows[0],active_gains=options.get("active_gains",(0.,0.)))
        return r,[plot("Steady effort, "+sign,"output counts/s","PWM",
                       series("Measured",d["velocity_counts_s"],d["measured_pwm"]),
                       series("Predicted",d["velocity_counts_s"],d["predicted_pwm"]))
                  for sign,d in r["directions"].items()]
    if method=="rotor" and len(rows)>=2:
        r=rotor_map(rows[:-1],rows[-1],active_knots=options.get("active_knots"),motor_cpr=geom.get("motor_cpr",16384))
        knots=r["knots"]
        phase=[i*360/len(knots) for i in range(len(knots))]
        return r,[plot("Rotor compensation","deg","PWM",series("Periodic effort",phase,[k[0] for k in knots]),
                           series("Friction",phase,[k[1] for k in knots]))]
    if method=="output" and len(rows)==2:
        r=output_map(*rows,active_knots=options.get("active_knots"),**geom)
        knots=r["knots_counts"]
        sides=("ascending","descending")
        return r,[plot("Output error correction","deg","counts",
                      series("Candidate",[i*360/len(knots) for i in range(len(knots))],knots)),
                  plot("Direction 1 ascending, 2 descending","direction","deg RMS",
                       series("Active",[1,2],[r["scores"][s]["active_deg"] for s in sides]),
                       series("Candidate",[1,2],[r["scores"][s]["candidate_deg"] for s in sides]))]
    if method=="optical" and len(rows)==2:
        if type(options.get("constant_speed_start")) is not int:
            raise ValueError("Choose the index of the first constant-speed optical sample")
        data=[[[float(row[k]) for k in ("time_s","a","b")] for row in sample] for sample in rows]
        r=optical_map(*data,constant_speed_start=options["constant_speed_start"],active_vectors=options.get("active_vectors"))
        phase=[i*360/len(r["a"]) for i in range(len(r["a"]))]
        return r,[plot("Optical phase tables","deg","ADC counts",series("Channel A",phase,r["a"]),series("Channel B",phase,r["b"]))]
    raise ValueError("Unsupported method or wrong number of independent recordings")


def demo():
    from demo.replay_calibration import replay
    r=replay()
    levels=[p["level"] for p in r["drive_validation"]]
    return dict(return_samples=r["return_samples"],rotor_folds=r["rotor_folds"],output_folds=r["output_folds"]),[
        plot("Held-out motor speed error","PWM","output counts/s",
            series("Model",levels,[p["model_rmse"] for p in r["drive_validation"]]),
            series("Directional mean",levels,[p["sign_mean_rmse"] for p in r["drive_validation"]])),
        plot("Output correction on independent full turns","pass × direction","deg RMS",
            series("Active",[1,2,3,4],[s["active_deg"] for f in r["output_folds"] for s in f["scores"].values()]),
            series("Candidate",[1,2,3,4],[s["candidate_deg"] for f in r["output_folds"] for s in f["scores"].values()]))]


def execute(session, command, args, archive_root=None, *, restoring=False):
    if command not in (*COMMANDS, "archive_open"):
        raise ValueError("Unknown replay operation")
    if getattr(session,"analysis",{}).get("state")=="running":
        raise ValueError("An analysis is already running")
    files=args.get("files",[])
    method="archive" if command=="archive_open" else "demo" if command=="analysis_demo" else args.get("method")
    record=None
    if command=="archive_open":
        from calibration_archive import list_runs, read_run
        selected=session.devices.get(session.selected, {})
        uid=selected.get("uid") if session.selected is not None else args.get("uid")
        record=next((r for r in list_runs(archive_root,session.selected,uid)
                     if r["run_id"]==args.get("run_id")),None)
        if record is None or (args.get("uid") is not None and record["uid"] != args["uid"]):
            raise ValueError("Archived run does not belong to the selected servo or has no saved result.")
    options=args.get("options",{})
    if command=="analysis_import" and (method not in METHODS or not isinstance(options,dict) or
            not isinstance(files,list) or not 1<=len(files)<=16 or
            any(not isinstance(f,dict) or not isinstance(f.get("csv"),str) for f in files) or
            sum(len(f["csv"].encode("utf8")) for f in files)>7*1024*1024):
        raise ValueError("Choose a supported analysis and CSV recordings within the upload limit")
    progress=dict(run_id=uuid4().hex,state="running",method=method,summary={},plots=[])
    if record:
        progress["archive"]=record
        if restoring:
            progress["restoring"]=True
        if hasattr(session, "remember_report"):
            session.remember_report(record, args)
    session.analysis=progress
    def work():
        try:
            if record:
                result=dict(progress,state="completed",**read_run(archive_root,record,args.get("pwm_level"),args.get("segment")))
            else:
                summary,plots=demo() if command=="analysis_demo" else analyze(method,files,options)
                result=dict(progress,state="completed",summary=summary,plots=plots)
        except Exception as error:
            result=dict(progress,state="failed",error=str(error))
        with session.lock:
            # Reset or a new selection supersedes an unfinished read-only replay.
            if session.analysis is progress:
                session.analysis=result
                session.revision+=1
    threading.Thread(target=work,daemon=True).start()
    return progress
