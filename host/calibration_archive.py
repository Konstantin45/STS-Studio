"""Read previously recorded commissioning data for one unit without touching its bus."""
import csv
import json
import math
import re
import struct
import zlib
import wizard_evidence
import wizard_parameters
import calibration_history
from collections import defaultdict
from datetime import datetime, timezone
from itertools import groupby
from statistics import median

from calibration_replay import plot, series
from guided_calibration import STAGES, completion_message, stage_warnings
from profile_transactions import validate
from wizard_tasks import fixed_tasks, measured, return_pairs


def _recorded_readback(result):
    reading=result.get("metrics",{}).get("device_readback",{})
    if not reading or "purpose" in reading:
        return reading
    if result.get("state")=="snapshot" and not any(step.get("id")=="verify" and
            step.get("state") in ("completed","verified") for step in result.get("steps",[])):
        return dict(reading,purpose="checkpoint")
    if result.get("state") in ("failed","stopped") or (result.get("state")=="rejected" and result.get("final_phase")!="verify"):
        return dict(reading,purpose="after_interruption")
    return reading


def _standing_evidence(directory, result):
    """Project older unchanged-controller receipts without rewriting their recorded decision."""
    metrics=result.get("metrics",{})
    if "controller_standing" in metrics or not (directory/"controller-standing.json").is_file():
        return
    try:
        from controller_standing import project
        experiment=json.loads((directory/"experiment.json").read_bytes())
        receipt=json.loads((directory/"controller-standing.json").read_bytes())
        proof=project(receipt,metrics,experiment.get("post_drive_window",experiment).get("center"))
        if proof:
            metrics["controller_standing"]=proof
    except (OSError,ValueError,TypeError,KeyError):
        pass  # Missing evidence must not upgrade an archived outcome.


def _stage_results(result, fixed_ceiling=None):
    """Report recorded outcomes without fitting data or opening motion recordings."""
    rows = {}
    metrics = result.get("metrics")
    if not isinstance(metrics, dict):
        metrics = {}

    def add(key, state, detail=""):
        if key in STAGES and state in ("completed", "verified", "retained", "warning", "rejected",
                                       "inconclusive", "stopped", "failed"):
            rows[key] = dict(state=state, detail=detail[:320] if isinstance(detail, str) else "")
            warnings=stage_warnings(metrics,key)
            if warnings and state in ("completed","verified","retained","warning"):
                rows[key]["warnings"]=list(warnings)

    if result.get("guided"):
        for step in result.get("steps") or []:
            if isinstance(step, dict) and isinstance(step.get("id"), str):
                add(step["id"], step.get("state"), step.get("detail"))
        standing=metrics.get("controller_standing",{})
        if standing.get("state")=="verified" and rows.get("controller",{}).get("state") in ("completed","verified","retained"):
            add("controller","completed",standing["reason"])
        return rows

    readback = _recorded_readback(result)
    if readback.get("purpose") in (None,"final") and type(readback.get("generation")) is int and all(
            type(readback.get(key)) is int for key in ("torque", "lock", "alarm")):
        released = (readback["torque"], readback["lock"], readback["alarm"]) == (0, 1, 0)
        add("verify", "verified" if released else "warning",
            f"Generation {readback['generation']}. Torque {readback['torque']}, settings lock {readback['lock']}, alarm {readback['alarm']}.")
    stage, outcome = result["stage"], result["state"]
    detail = metrics.get("profile_decision") or result.get("message")
    if outcome == "completed":
        if stage == "returns":
            ret=metrics.get("returns",{})
            if ret.get("feedback_goal_met") is False:
                add(stage, "warning", detail)
            elif {p["pair"] for p in return_pairs(ret)} == {1,2,3} and measured(ret.get("worst_gap_deg")):
                add(stage, "completed", detail)
        elif stage == "fixed_output":
            fixed=fixed_tasks(metrics.get("fixed_output",{}),fixed_ceiling)
            required=("rest","10","20","30","40")
            if (fixed.get("10",[None])[0]=="completed" and
                    all(fixed.get(key,[None])[0] in ("completed","skipped") for key in required)):
                add(stage, "completed", detail)
        elif stage == "rotor" and metrics.get("rotor_acquisition", {}).get("profile_restored") and (
                isinstance(detail, str) and "retain" in detail.lower() and rows.get("verify", {}).get("state") == "verified"):
            add(stage, "retained", detail)
    model = metrics.get("motor_model", {})
    if model.get("qualified_for_control") is True:
        add("drive", "verified", model.get("reason"))
    elif (model.get("fit_attempted") is not False and model.get("recorded_levels")!=0 and
            (model.get("qualified_for_control") is False or model.get("status") == "rejected")):
        add("drive", "rejected", model.get("reason"))
    for key, event in metrics.get("commissioning", {}).items():
        if key in ("controller", "rotor", "output") and type(event.get("accepted")) is bool and type(event.get("generation")) is int:
            add("output_map" if key == "output" else key, "verified" if event["accepted"] else "retained", event.get("reason"))
    if outcome in ("failed", "rejected", "stopped"):
        phase = result.get("final_phase")
        if phase == "compare" and stage in ("rotor", "controller", "output_map"):
            phase = stage
        add(phase, outcome, result.get("message"))
    return rows


def _parameter_evidence(directory, metrics):
    def load(name):
        try:
            value=json.loads((directory/name).read_bytes())
            return value if isinstance(value,dict) else {}
        except (OSError,ValueError):
            return {}
    return wizard_parameters.hydrate(metrics,load)


def _recorded_stages(result):
    """Stages belonging to this attempt, excluding inherited calibration receipts."""
    local=result.get('local_stage') or result.get('test_stage') or (result.get('manual_result') or {}).get('id')
    if local:return [local]
    if result['stage']!='sequence':return [result['stage']]
    return list(dict.fromkeys(s['id'] for s in result.get('steps',[]) if s.get('id') and
        not s.get('reused') and s.get('source_run',result['run_id'])==result['run_id'] and
        s.get('state') not in (None,'pending','not_run','outside','unavailable','skipped')))


def list_runs(root, node=None, uid=None, *, include_stage_results=False):
    records = []
    files=list(root.glob("*/*/*/result.json"))
    files.extend(p for p in root.glob("*/*/*/wizard-progress.json") if not p.with_name("result.json").is_file())
    for path in files:
        unit, address, run_id = path.parts[-4:-1]
        if not (re.fullmatch("[a-f0-9]{24}", unit) and re.fullmatch("id-[0-9]{1,3}", address)
                and re.fullmatch("[a-f0-9]{32}", run_id)):
            continue
        bus_id = int(address[3:])
        if (uid is not None and uid != unit) or (uid is None and node is not None):
            continue
        try:
            result = json.loads(path.read_bytes())
            if (result["id"], result["uid"], result["run_id"]) != (bus_id, unit, run_id):
                continue
            completed = datetime.fromtimestamp(path.stat().st_mtime, timezone.utc).isoformat(timespec="milliseconds")
            record = dict(id=bus_id, uid=unit, run_id=run_id, stage=result["stage"],
                          outcome=result["state"], completed_at=completed,recorded_stages=_recorded_stages(result))
            if result.get("chain_id"):
                record["chain_id"]=result["chain_id"]
            if include_stage_results:
                _standing_evidence(path.parent,result)
                try:
                    ceiling=None
                    if result.get("stage")=="fixed_output":
                        experiment=path.with_name("experiment.json")
                        if experiment.is_file():
                            ceiling=json.loads(experiment.read_bytes()).get("pwm_ceiling")
                    stages = _stage_results(result,ceiling)
                except (TypeError, AttributeError,KeyError,ValueError,OSError):
                    # Older or incomplete metrics may still belong to a valid recording.
                    stages = {}
                if stages:
                    record["stage_results"] = stages
                    record["history_context"] = calibration_history.archived_context(path.parent, result)
                if result.get("guided") and (result.get("chain_id") or
                        result.get("stage")=="sequence" and not result.get("test_stage") and
                        result.get("start_stage") in (None,"preflight")):
                    try:
                        record["chain_steps"]=(result.get('steps',[]) if result.get('method')=='servoproject_7a80c914_sts_banks_v1' else
                            wizard_evidence.attach(result.get("steps",[]),
                                _parameter_evidence(path.parent,result.get("metrics",{})),archived=True,expand_legacy=False))
                        record["sequence"]=result.get("sequence",[])
                    except (TypeError,AttributeError,KeyError,ValueError):
                        # Keep a damaged recording browsable without claiming its checks passed.
                        pass
            records.append(record)
        except (OSError, ValueError, TypeError, KeyError):
            continue
    return sorted(records, key=lambda r: (r["completed_at"], r["run_id"]), reverse=True)


def _signed_delta(new, old):
    return (new-old+2**31) % 2**32 - 2**31


def _drive_progress(result, groups, receipt):
    """Recover only returned blocks from an older interrupted sequential capture."""
    if result.get("final_phase")!="drive" or result.get("state") not in ("failed","rejected","stopped"):
        return None
    rng=result.get("metrics",{}).get("drive_range",{})
    levels=list(reversed(rng.get("levels",[])))
    mode=rng.get("capture_window",{}).get("mode")
    if not levels or mode not in ("extended","standard"):
        return None
    from drive_resume import schedule, fingerprint
    plan=list(schedule(levels,set(levels) if mode=="extended" else set()))
    count=result.get("step")
    if result.get("total")!=len(plan) or type(count) is not int or not 0<=count<=len(plan):
        return None
    blocks=receipt.get("blocks",{})
    accepted=0
    for n,(_,level,_,label,_,_) in enumerate(plan):
        # The progress counter advances before the next command. A waveform
        # from the interrupted command alone cannot establish a returned block.
        sample=next((groups[label+suffix] for suffix in ("-attempt-2","-attempt-1","") if groups.get(label+suffix)),None)
        if not sample or not any(abs(int(row.get("applied_pwm") or 0))==level for row in sample):
            break
        if n>=count and (not blocks.get(label) or blocks[label]!=fingerprint(sample)):
            break
        accepted+=1
    return dict(completed=accepted,planned=len(plan),source="Recorded PWM and sequential block progress")


def drive_plots(groups, experiment, model, level):
    pulses = {}
    for label, rows in groups.items():
        match = re.fullmatch(r"drive-(\d+)-(\d+)(?:-block-(\d+))?(?:-attempt-(\d+))?", label)
        if match:
            rep, duty, block, attempt = match.groups()
            key = int(rep), int(duty), int(block or 0)
            attempt = int(attempt or 1)
            if key not in pulses or attempt > pulses[key][0]:
                pulses[key] = attempt, rows
    measured_holdout = model.get("validation_method") == "free_running_pwm" and model.get("stable_on_levels") is True
    validation = model.get("validation") if model.get("status") != "rejected" or measured_holdout else None
    levels = sorted({duty for rep, duty, block in pulses} | {v["level"] for v in validation or []})
    if not levels:
        return [], {}, []
    if level is None:
        rejected = model.get("invalid_poles") or []
        problem = rejected[0].get("pwm") if rejected else None
        if problem is None and measured_holdout and model.get("status") == "rejected":
            recorded = {example["level"] for example in model.get("examples", [])}
            failing = [band["pwm"] for band in model.get("validation_bands", []) if not band["improves_baseline"]]
            choices = [r for r in validation or [] if r["level"] in recorded and r["sign_mean_rmse"] > 0 and
                       any(lo <= r["level"] <= hi for lo, hi in failing)]
            if choices:
                problem = max(choices, key=lambda r: r["model_rmse"] / r["sign_mean_rmse"])["level"]
        level = int(problem) if problem in levels else levels[-1]
    if type(level) is not int or level not in levels:
        raise ValueError("Choose a recorded PWM level.")
    effort, speed = [], []
    for (rep, duty, block), (attempt, rows) in sorted(pulses.items()):
        if duty != level:
            continue
        hz, cpr = experiment["clock_hz"], experiment["motor_cpr"]
        first = int(rows[0]["tick"])
        secs = lambda tick: _signed_delta(int(tick), first)/hz
        et, ey, st, sy = [], [], [], []
        previous = None
        for row in rows:
            if previous is None:
                et.append(0.0)
                ey.append(int(row["applied_pwm"]))
            elif row["pwm_seq"] != previous["pwm_seq"]:
                edge = secs(row["pwm_tick"])
                if edge >= et[-1]:
                    if (int(row["pwm_seq"])-int(previous["pwm_seq"])) % 2**32 != 1:
                        et.extend((None, edge))
                        ey.extend((None, int(row["applied_pwm"])))
                    else:
                        et.extend((edge, edge))
                        ey.extend((ey[-1], int(row["applied_pwm"])))
            if previous is not None:
                dt = _signed_delta(int(row["motor_tick"]), int(previous["motor_tick"]))
                if dt > 0:
                    # Cover gaps explicitly; a velocity joining the two sides would hide lost samples.
                    st.append(secs(row["motor_tick"])-dt/(2*hz))
                    ticks = _signed_delta(int(row["rotor"]), int(previous["rotor"]))
                    sy.append(ticks*60*hz/(dt*cpr) if dt <= hz*.015 else None)
            previous = row
        et.append(secs(rows[-1]["tick"]))
        ey.append(ey[-1])
        name = f"Repeat {rep}" + (f" · block {block}" if block else "") + f" · attempt {attempt}"
        effort.append(series(name, et, ey))
        speed.append(series(name, st, sy))
    summary = dict(recorded_pwm_levels=len(levels), selected_pwm=level)
    if model:
        if model.get("status") == "rejected":
            if measured_holdout and validation:
                summary["model_fit"] = "Fitted"
                summary["independent_validation"] = "Rejected"
            else:
                summary["model_fit"] = "Rejected"
        summary["motor_model"] = model.get("reason") or ("Fitted" if model.get("validation") else model.get("status"))
    plots = []
    if effort:
        plots.extend([plot(f"Applied motor drive · PWM {level}", "device time (s)", "signed PWM", *effort),
                      plot(f"Measured rotor speed · PWM {level}", "device time (s)", "motor rpm", *speed)])
    if validation:
        x = [r["level"] for r in validation]
        plots.append(plot("Holdout motor speed error", "PWM", "output counts/s",
                          series("Model RMSE", x, [r["model_rmse"] for r in validation]),
                          series("Directional mean RMSE", x, [r["sign_mean_rmse"] for r in validation])))
        examples = model.get("examples", [])
        if examples:
            summary["recorded_fit_waveforms_pwm"] = ", ".join(str(n) for n in dict.fromkeys(e["level"] for e in examples))
        matched = [e for e in examples if e["level"] == level]
        if matched:
            curves = []
            for example in matched:
                suffix = f" · block {example['block']}" if len(matched) > 1 else ""
                curves.extend((series("Measured"+suffix, example["time_s"], example["observed"]),
                               series("Model"+suffix, example["time_s"], example["predicted"])))
            plots.append(plot(f"Held-out speed · PWM {level}", "device time (s)", "output counts/s", *curves))
    return levels, summary, plots


def rotor_profile_plots(record, archives, final_generation):
    profiles, errors = [], []
    for label, saved in archives.items():
        if not saved:
            continue
        try:
            payload = bytes.fromhex(saved["payload_hex"])
            validate(payload)
            if saved.get("uid") != record["uid"]:
                raise ValueError("UID mismatch")
            if label == "Candidate":
                if archives["Before"] and saved.get("base_generation") != archives["Before"].get("generation"):
                    raise ValueError("base generation mismatch")
            else:
                if saved.get("id") != record["id"] or zlib.crc32(payload) != saved.get("crc32"):
                    raise ValueError("readback identity or CRC mismatch")
                if label == "Final" and final_generation is not None and saved.get("generation") != final_generation:
                    raise ValueError("readback generation mismatch")
        except (KeyError, TypeError, ValueError) as exc:
            errors.append(f"{label}: {exc}")
            continue
        generation = saved.get("generation")
        if (label == "Final" and profiles and profiles[0] == ("Before", generation, payload)):
            profiles[0] = ("Before = final", generation, payload)
        else:
            profiles.append((label, generation, payload))
    if not profiles:
        return [], errors
    phases = [i*360/128 for i in range(129)]
    plots = []
    for column,title in enumerate(("Periodic rotor correction", "Directional friction correction")):
        curves = []
        for label,generation,payload in profiles:
            mode, percent = payload[1], payload[6]
            gain = percent/100 if mode else 0
            knots = struct.unpack_from("256b",payload,8)[column::2]
            name = label + (f" · g{generation}" if generation is not None else "")
            state = f"{percent}%" if mode and percent else f"off, {percent}% set"
            curves.append(series(f"{name} · {state}", phases, [k*gain for k in (*knots,knots[0])]))
        chart=plot(title, "motor phase (deg)", "scaled PWM", *curves)
        chart["note"]="Archived profile knots. The controller combines periodic and signed friction terms before rounding."
        plots.append(chart)
    output, drive = [], []
    for label, generation, payload in profiles:
        if payload[0] < 3:
            continue
        name = label + (f" · g{generation}" if generation is not None else "")
        output_knots = struct.unpack_from("128b",payload,272)
        drive_knots = struct.unpack_from("17b",payload,400)
        if payload[7] & 4 or any(output_knots):
            state = "on" if payload[7] & 4 else "off"
            output.append(series(f"{name} · {state}", phases, [n/4 for n in (*output_knots,output_knots[0])]))
        low, high = payload[422], payload[417]
        if high > low:
            state = "on" if payload[7] & 8 else "off"
            drive.append(series(f"{name} · {state}", [(low+i*(high-low)/16)/10 for i in range(17)],
                                [n/10 for n in drive_knots]))
    if output:
        plots.append(plot("Stored output encoder correction", "output angle (deg)", "AS5600 counts", *output))
    if drive:
        plots.append(plot("Stored inverse drive correction", "requested PWM (%)", "PWM correction (%)", *drive))
    return plots, errors


def shaft_plot(rows, experiment):
    hz, start = experiment["clock_hz"], int(rows[0]["tick"])
    curves = []
    for label, key, stamp, modulus, scale in [
        ("Output", "output_raw", "output_tick", experiment["output_cpr"], 360/experiment["output_cpr"]),
        (f"Motor / {experiment['gear_ratio']:g}", "rotor", "motor_tick", 2**32,
         360/(experiment["motor_cpr"]*experiment["gear_ratio"]))]:
        x, y, displacement = [], [], 0
        previous = None
        for r in rows:
            tick, value = int(r[stamp]), int(r[key])
            if previous:
                dt = _signed_delta(tick, previous[0])
                if dt == 0:
                    continue
                if dt < 0 or dt > hz*.030:
                    x.append(None); y.append(None)
                displacement += (value-previous[1]+modulus//2) % modulus-modulus//2
            x.append(_signed_delta(tick,start)/hz)
            y.append(displacement*scale)
            previous = tick, value
        # Retain peaks, troughs and gap boundaries when a long segment exceeds the canvas resolution.
        if len(x) > 1200:
            indices = {0,len(x)-1}
            width = (len(x)+499)//500
            for i in range(0,len(x),width):
                valid = [j for j in range(i,min(i+width,len(x))) if y[j] is not None]
                if valid:
                    indices.update((min(valid,key=y.__getitem__), max(valid,key=y.__getitem__)))
                indices.update(j for j in range(i,min(i+width,len(x))) if y[j] is None)
            order=sorted(indices)
            x,y=[x[j] for j in order],[y[j] for j in order]
        curves.append(dict(name=label,x=x,y=y))
    if rows[0]["goal"] != "":
        goal=(int(rows[0]["goal"])-int(rows[0]["native"]))*360/experiment["output_cpr"]
        curves.append(series("Target",[0,_signed_delta(int(rows[-1]["tick"]),start)/hz],[goal,goal]))
    return plot("Shaft displacement", "s", "°", *curves)


def fixed_output_plots(metrics):
    # Partial runs can have a PWM level with no complete pair.
    levels = [level for level in metrics.get("levels",[]) if isinstance(level,dict) and measured(level.get("pwm"))
              and level.get("pairs_motor_counts") and all(measured(v) for v in level["pairs_motor_counts"])]
    if not levels:
        return []
    if not measured(metrics.get("ratio")) or metrics["ratio"]<=0:
        return []
    motor_to_output_deg = 360 / (16384 * metrics["ratio"])
    pairs = defaultdict(list)
    for level in levels:
        for repeat, counts in enumerate(level["pairs_motor_counts"], start=1):
            pairs[repeat].append((level["pwm"] / 10, abs(counts) * motor_to_output_deg))
    curves = [series(f"Pair {repeat}", *zip(*points)) for repeat, points in pairs.items()]
    span = plot("Motor travel referred to output", "PWM duty (%)", "°", *curves)
    span["note"] = ("Each pair spans opposite pulse endpoints, scaled by the gear ratio. "
                    "The span includes gear clearance and elastic deflection.")
    levels=[level for level in levels if measured(level.get("output_span_counts"))]
    if not levels: return [span]
    output = plot("Clamped output encoder span", "PWM duty (%)", "AS5600 counts",
                  series("Output span", [level["pwm"] / 10 for level in levels],
                         [level["output_span_counts"] for level in levels]))
    return [span, output]


def as5600_windows(directory, diagnostic):
    path = directory / "as5600-samples.csv"
    if not path.is_file():
        return []
    samples = defaultdict(list)
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            samples[row["segment"]].append(row)
    windows = defaultdict(list)
    measured = {run["id"]:run for run in diagnostic.get("runs", [])}
    for segment, rows in samples.items():
        run = measured.get(segment)
        if run is None:
            # A stop can flush the observations before the per-window analysis.
            match = re.fullmatch(r"as5600-(baseline|trial)-(\d+)-(rest|positive|negative)", segment)
            if not match:
                continue
            mode, repeat, phase = match.groups()
            run = dict(mode=mode, kind="rest" if phase == "rest" else "reverse",
                       repeat=int(repeat), direction={"rest":0, "positive":1, "negative":-1}[phase])
        key = (run["kind"], run["direction"], run["repeat"])
        windows[key].append((run, rows))
    return list(windows.items())


def as5600_window_label(key):
    kind, direction, repeat = key
    if kind == "rest":
        phase = "At rest"
    else:
        phase = "Positive move" if direction > 0 else "Negative move"
    return f"AS5600 · {phase} · {repeat}"


def as5600_window_plot(windows, hz):
    curves = []
    for run, rows in sorted(windows, key=lambda entry: entry[0]["mode"]):
        label = "Original" if run["mode"] == "baseline" else "HYST 1"
        start = int(rows[0]["tick"])
        for key, field, stamp in (("raw", "RAW ANGLE", "tick"), ("angle", "ANGLE", "angle_tick")):
            x, y = [], []
            origin = previous = None
            ticks = [int(row[stamp]) for row in rows if row.get(stamp) not in ("", None)]
            intervals = [_signed_delta(b, a) for a, b in zip(ticks, ticks[1:])]
            positive = [interval for interval in intervals if interval > 0]
            max_gap = max(hz * .03, 3 * median(positive)) if positive else hz * .03
            for row in rows:
                if row.get(key) in ("", None) or row.get(stamp) in ("", None):
                    x.append(None)
                    y.append(None)
                    continue
                tick = int(row[stamp])
                if previous is not None:
                    dt = _signed_delta(tick, previous)
                    if dt == 0:
                        continue
                    if dt < 0 or dt > max_gap:
                        x.append(None)
                        y.append(None)
                value = int(row[key])
                if origin is None:
                    origin = value
                x.append(_signed_delta(tick, start) / hz)
                y.append((value - origin + 2048) % 4096 - 2048)
                previous = tick
            if origin is not None:
                curves.append(dict(name=f"{label} · {field}", x=x, y=y))
    chart = plot("AS5600 register displacement", "s", "AS5600 counts", *curves)
    chart["note"] = ("Each trace starts at its own first register reading. "
                     "One output count is 0.08789°. Mechanical accuracy requires an external reference.")
    return chart


def replay_output_sectors(directory, before, candidate, scores):
    """Recover phase plots only when this replay reproduces the archived candidate and scores."""
    from calibration import output_map

    baseline = bytes.fromhex(before["payload_hex"])
    proposed = bytes.fromhex(candidate["payload_hex"])
    if len(proposed) < 424 or not proposed[7] & 4:
        raise ValueError("The archived candidate contains no active output table")
    previous = [n/4 for n in struct.unpack_from("128b",baseline,272)] if baseline[7]&4 else None
    captures = {0:[], 1:[]}
    with (directory/"output-map-records.csv").open(newline="",encoding="utf-8-sig") as stream:
        for row in csv.DictReader(stream):
            captures[int(row["repeat"])].append(row)
    fit = output_map(captures[0],captures[1],active_knots=previous,device_table=True)
    if tuple(round(4*n) for n in fit["knots_counts"]) != struct.unpack_from("128b",proposed,272):
        raise ValueError("The replay did not reproduce the archived candidate table")
    for side in ("ascending", "descending"):
        for key in ("active_deg", "candidate_deg"):
            if not math.isclose(fit["scores"][side][key],scores[side][key],abs_tol=1e-10,rel_tol=1e-10):
                raise ValueError("The replay did not reproduce the archived RMS scores")
    return fit


def _replay_controller_stops(pairs,metrics,groups,center):
    """Recover per-axis details only when the selected CSV reproduces every original leg and pair."""
    from calibration_models import corrected_native
    from drive_range import delta
    from feedback_return import terminal_settling
    chosen=metrics.get("accepted_return_recordings",{})
    observations=metrics.get("return_observations",{})
    zero=metrics.get("output_zero_counts")
    if type(zero) is not int or type(center) is not int:
        return False
    counts={"active":0,"candidate":0}
    updates=[]
    try:
        for i,name in enumerate(("active","candidate","candidate","active"),1):
            base=f"compare-controller-{i}-{name}"
            recording=chosen[base]
            if not re.fullmatch(re.escape(base)+r"(?:-fallback)?(?:-attempt-[23])?",recording):
                return False
            pair=pairs[name][counts[name]]
            counts[name]+=1
            order=("above","below") if i<=2 else ("below","above")
            for index,side in enumerate(order):
                legs={}
                for k,title in enumerate(("departure","return_to_target"),1):
                    label=f"{recording}-{index*2+k}"
                    saved=observations[label]
                    data=groups[label]
                    end=int(data[-1]["tick"])
                    tail=[]
                    for sample in reversed(data):
                        if not 0<=delta(end,int(sample["tick"]))<=1_200_000: break
                        tail.append({k:int(sample[k]) for k in ("motor_tick","output_tick","rotor","output_raw","native","goal")})
                    tail.reverse()
                    if (not tail or any(s["goal"]!=saved["target_counts"] for s in tail)
                            or (k==2 and saved["target_counts"]!=center)
                            or (k==1 and (saved["target_counts"]-center)*(1 if side=="above" else -1)<=0)):
                        return False
                    for field in ("motor_tick","output_tick"):
                        times=[s[field] for s in tail]
                        gaps=[delta(b,a) for a,b in zip(times,times[1:])]
                        if len(set(times))<3 or delta(times[-1],times[0])<900_000 or not 0<=min(gaps)<=max(gaps)<=180_000:
                            return False
                    angles=[corrected_native(None,s,zero) for s in tail]
                    score,_=terminal_settling(tail,angles)
                    if (score["settled"] is not saved["settled"] or not math.isclose(score["quiet_ms"],saved["quiet_ms"],rel_tol=0,abs_tol=1e-6)
                            or score["output_span_counts"]!=saved["output_span_counts"] or median(angles)!=saved["raw_output_counts"]):
                        return False
                    legs[title]=dict(saved,**{key:score[key] for key in score if key not in saved})
                receipt=pair[side]
                if "settling_legs" in receipt:
                    return False
                if (receipt["settled"] is not all(s["settled"] for s in legs.values())
                        or not math.isclose(receipt["quiet_ms"],min(s["quiet_ms"] for s in legs.values()),rel_tol=0,abs_tol=1e-6)):
                    return False
                updates.append((receipt,legs))
    except (KeyError,IndexError,ValueError,TypeError):
        return False
    for receipt,legs in updates:
        receipt["settling_legs"]=legs
    return True


def read_run(root, record, level=None, segment=None):
    directory = root / record["uid"] / f"id-{record['id']}" / record["run_id"]
    def load(name):
        path = directory/name
        return json.loads(path.read_bytes()) if path.is_file() else {}
    result = load("result.json") or load("wizard-progress.json")
    if result.get('method')=='servoproject_7a80c914_sts_banks_v1':
        from servoproject_calibration import report
        return dict(report(result),archive=record)
    experiment = load("experiment.json")
    summary = {"run_outcome": result["state"], "decision": completion_message(result) or result["message"]}
    plots, groups, parts = [], defaultdict(list), []
    metrics = result.get("metrics", {})
    _standing_evidence(directory,result)
    metrics = _parameter_evidence(directory,metrics)
    reading=_recorded_readback(result)
    if reading:
        if reading.get("purpose")=="checkpoint":
            metrics["checkpoint_readback"]=metrics.pop("device_readback")
        else:
            metrics["device_readback"]=reading
    if metrics.get("resumed_drive",{}).get("source_run"):
        summary["motor_recording_run"]=metrics["resumed_drive"]["source_run"]
    accepted_returns = metrics.get("accepted_return_recordings", {})
    sample_file = directory/"samples.csv"
    if sample_file.is_file():
        with sample_file.open(encoding="utf-8-sig", newline="") as stream:
            for label, grouped in groupby(csv.DictReader(stream),key=lambda row:row["stage"]):
                rows=list(grouped)
                parts.append((label,rows))
                groups[label].extend(rows)
    if "drive_blocks" not in metrics:
        progress=load("drive-block-progress.json") or _drive_progress(result,groups,load("drive-capture-complete.json"))
        if progress:
            metrics["drive_blocks"]=progress
    if ("rotor_coverage" not in metrics and metrics.get("rotor_acquisition",{}).get("fit_recording_prefix")
            and result.get("run_id")==record["run_id"] and result.get("uid")==record["uid"]):
        from rotor_coverage_replay import replay as replay_rotor_coverage
        try:
            metrics["rotor_coverage"]=replay_rotor_coverage(result,experiment,load("active-before.json"),parts)
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            summary["rotor_coverage_replay"]=f"Unavailable. {exc}"
    resumed_samples=directory/"resumed-drive-samples.csv"
    coverage=metrics.get("rotor_coverage")
    if coverage and not coverage.get("planner_timing"):
        from rotor_window_report import annotate
        annotate(coverage,metrics.get("rotor_acquisition"),metrics.get("rotor_turn_diagnostic"))
    diagnostic=metrics.get("rotor_turn_diagnostic")
    if ((not diagnostic or diagnostic.get("schema",0)<3) and result.get("state") in ("completed","rejected") and result.get("run_id")==record["run_id"]
            and result.get("uid")==record["uid"] and metrics.get("rotor_acquisition",{}).get("fit_recording_prefix")):
        from rotor_turns import replay as replay_turns
        try:
            diagnostic=replay_turns(result,experiment,load("active-before.json"),parts) or diagnostic
        except (KeyError,TypeError,ValueError,OverflowError,ArithmeticError) as exc:
            if diagnostic:
                summary["rotor_replay_error"]=str(exc)
            else:
                diagnostic=dict(state="unavailable",reason=str(exc))
        if diagnostic:
            metrics["rotor_turn_diagnostic"]=diagnostic
    if diagnostic:
        from rotor_turns import chart as turn_chart
        summary["whole_turn_check"]=diagnostic["reason"]
        drive_error=turn_chart(diagnostic)
        if drive_error:
            plots.append(drive_error)
    if resumed_samples.is_file():
        # Keep earlier device times out of the new session's chronological shaft trace.
        with resumed_samples.open(encoding="utf8",newline="") as stream:
            for row in csv.DictReader(stream):
                groups[row["stage"]].append(row)
    recorded_model = load("motor-model.json")
    replay = load("motor-model-replay.json")
    # Keep the physical run outcome; show a subsequent offline estimate as such.
    model = replay.get("model", replay) or recorded_model
    if replay:
        summary["analysis_source"] = "Offline replay of the recorded motor response"
        if recorded_model.get("status") == "rejected":
            summary["original_fit"] = "Rejected"
        tuning = replay.get("controller_tuning", {})
        if tuning.get("reason"):
            summary["replayed_controller_tuning"] = tuning["reason"]
    levels, drive, motor_plots = drive_plots(groups, experiment, model, level)
    summary.update(drive)
    acquisition = load("motor-acquisition.json")
    if acquisition and levels:
        # Older hosts recorded the requested mode even when every level used short steps.
        long_levels=acquisition.get("long_levels")
        if isinstance(long_levels,list):
            summary["selected_pwm_dwell"]="84 ms" if drive["selected_pwm"] in long_levels else "28 ms"
        plateaus = [p["ms"] for block in acquisition.get("blocks", [])
                    if block["level"] == drive["selected_pwm"]
                    for p in block["plateaus"] if abs(p["pwm"]) == block["level"]]
        if plateaus:
            summary["median_pwm_plateau"] = f"{median(plateaus):.1f} ms ({len(plateaus)} measured intervals)"
    plots.extend(motor_plots)
    segments=[]
    shaft_segments = 0
    if parts and all(key in parts[0][1][0] for key in ("goal","native","output_tick","output_raw","motor_tick","rotor")):
        segments=[dict(id=i,label=label,samples=len(rows)) for i,(label,rows) in enumerate(parts)]
        shaft_segments = len(segments)
    diagnostic = metrics.get("as5600", {})
    windows = as5600_windows(directory, diagnostic) if diagnostic else []
    for i, (key, runs) in enumerate(windows, shaft_segments):
        segments.append(dict(id=i, label=as5600_window_label(key), samples=sum(len(rows) for _, rows in runs)))
    if segments:
        if segment is None:
            if record["stage"]=="returns":
                preferred=accepted_returns.get("returns-1","returns-1")+"-2"
            elif levels:
                preferred=f"drive-1-{drive['selected_pwm']}"
            else:
                prefix=metrics.get("rotor_acquisition",{}).get("fit_recording_prefix") or "rotor"
                preferred=f"{prefix}-1-1"
            segment=next((i for i,(label,_) in enumerate(parts) if label==preferred or label.startswith(preferred+"-")),0)
        if type(segment) is not int or not 0<=segment<len(segments):
            raise ValueError("Choose a recorded motion segment.")
        if segment < shaft_segments:
            label, rows = parts[segment]
            shaft = shaft_plot(rows, experiment)
            plots.insert(0, shaft)
            if label.startswith("encoder-health-"):
                output, motor = shaft["series"][:2]
                for sensor, curve, cpr in (("AS5600", output, experiment["output_cpr"]),
                                           ("MT6701", motor, experiment["motor_cpr"] * experiment["gear_ratio"])):
                    displacement = [round(v * cpr / 360) if v is not None else None for v in curve["y"]]
                    chart = plot(f"{sensor} shaft displacement", "s", "counts",
                                 dict(name=sensor, x=curve["x"], y=displacement))
                    plots.append(chart)
        else:
            plots.insert(0,as5600_window_plot(windows[segment - shaft_segments][1], experiment["clock_hz"]))
    fixed = metrics.get("fixed_output")
    if fixed:
        for axis,sensor in (("motor","MT6701"),("output","AS5600")):
            value=fixed.get("baseline_"+axis+"_span_counts")
            if measured(value): summary["baseline_"+axis+"_span"]=f"{value:g} {sensor} counts"
        metrics["fixed_pwm_ceiling"]=experiment.get("pwm_ceiling")
        plots[:0] = fixed_output_plots(fixed)
    returns = metrics.get("returns", {})
    pairs = return_pairs(returns)
    if pairs:
        target = returns.get("target_deg")
        x = [r["pair"] for r in pairs]
        if measured(returns.get("worst_gap_deg")): summary["worst_feedback_gap_deg"]=returns["worst_gap_deg"]
        summary["mechanical_repeatability"]="External reference required"
        curves=[series("Below minus above", x, [r["signed_deg"] for r in pairs])]
        if measured(target):
            curves.extend((series("− target", x, [-target]*len(x)), series("+ target", x, [target]*len(x))))
        plots.append(plot("Bidirectional return gap · output encoder", "return pair", "degrees",*curves))
        settled=defaultdict(list)
        for pair in x:
            for suffix, side in ((2,"above" if pair%2 else "below"),(4,"below" if pair%2 else "above")):
                label=f"returns-{pair}"
                rows=groups.get(f"{accepted_returns.get(label,label)}-{suffix}",[])
                if rows:
                    end=int(rows[-1]["tick"])
                    tail=[int(r["native"]) for r in rows if 0<=_signed_delta(end,int(r["tick"]))<=.2*experiment["clock_hz"]]
                    settled[side].append((pair,median(tail)))
        if settled:
            curves=[]
            for side, values in settled.items():
                px, py=zip(*values)
                curves.append(series("From "+side,list(px),list(py)))
                summary[f"settled_medians_from_{side}"]= ", ".join(f"{v:g}" for v in py)+" counts"
                summary[f"settled_range_from_{side}"]=f"{min(py):g} – {max(py):g} counts"
            plots.append(plot("Return angle · median of final 200 ms","return pair","native output counts",*curves))
    comparison = load("matched-comparison.json") or metrics.get("comparison")
    if comparison:
        for field, title, unit in [("mean_abs_counts", "Matched returns · mean absolute error", "output counts"),
                                   ("rms_pwm", "Matched returns · RMS effort", "PWM")]:
            curves = []
            for name, runs in comparison.items():
                x = list(range(1, len(runs)+1))
                for side in ("above", "below"):
                    curves.append(series(f"{name.title()} · {side}", x, [r[side][field] for r in runs]))
            plots.append(plot(title, "repeat", unit, *curves))
    positions = load("output-return-positions.json") or metrics.get("output_return_positions", [])
    if positions:
        from output_returns import settling_evidence
        positions = sorted(positions, key=lambda row: row["center_counts"])
        targets = [row["center_counts"] * 360 / 4096 for row in positions]
        curves = []
        for name in ("active", "candidate"):
            peak = [max(abs(pair[side]["final_counts"] - row["center_counts"])
                        for pair in row["comparison"][name] for side in ("above", "below")) for row in positions]
            curves.append(series(name.title() + " map", targets, peak))
        try:
            receipts=[settling_evidence(row['comparison']) for row in positions]
        except ValueError:  # Earlier formats include single-pair comparisons.
            receipts=[]
        all_settled=bool(receipts) and all(proof[name]['settled']==4 for proof in receipts for name in ('active','candidate'))
        label='settled' if all_settled else 'final-window'
        chart = plot(f"Local returns · peak {label} error", "target (deg)", "output counts", *curves)
        chart['note']='Worst absolute error of the final 200 ms median across both directions at each tested target.'
        if all_settled:
            chart['note']+=' Both shafts met the 150 ms settling criterion on every measured approach and return.'
        failed = [f"{angle:.2f}°" for angle, row in zip(targets, positions) if not row["accepted"]]
        if failed:
            chart["note"] += " Return criteria failed at " + ", ".join(failed) + "."
        plots.append(chart)
    folds = metrics.get("rotor", {}).get("folds", [])
    if record["stage"] in ("rotor","output_map") or folds or comparison:
        curves, errors = rotor_profile_plots(record, {
            "Before":load("active-before.json"), "Candidate":load("candidate.json"), "Final":load("active-after.json")
        }, metrics.get("device_readback",{}).get("generation"))
        if record["stage"] == "output_map":
            curves = [c for c in curves if c["title"] == "Stored output encoder correction"]
        plots.extend(curves)
        if errors:
            summary["profile_curves_unavailable"]="; ".join(errors)
    output_scores = metrics.get("output_correction", {}).get("scores", {})
    if all(side in output_scores for side in ("ascending","descending")):
        chart = plot("Output encoder agreement on independent passes", "motion direction", "RMS error (deg)",
                     *[series(label, [-1,1], [output_scores[side][key] for side in ("descending","ascending")])
                       for key, label in (("active_deg","Active map"),("candidate_deg","Candidate map"))])
        chart["note"] = "−1 descending, +1 ascending. RMS of centered sector medians relative to geared motor position."
        plots.append(chart)
        sectors = load("output-map-validation.json")
        if not sectors and record["stage"] == "output_map" and not errors and (directory/"output-map-records.csv").is_file():
            before, candidate = load("active-before.json"), load("candidate.json")
            if before and candidate:
                try:
                    fit = replay_output_sectors(directory,before,candidate,output_scores)
                    sectors = fit["sector_residuals"]
                    metrics["output_correction"] = dict(metrics["output_correction"],scores=fit["scores"])
                    summary["output_phase_replay"] = "Archived candidate and both directional RMS comparisons reproduced."
                except (ValueError, KeyError, TypeError, OSError) as exc:
                    summary["output_phase_replay"] = f"Phase replay unavailable. {exc}"
        phases = sectors.get("phase_deg", [])
        for side in ("ascending", "descending"):
            values = sectors.get(side, {})
            if len(phases) == 128 and all(len(values.get(k, [])) == len(phases) for k in ("active_deg","candidate_deg")):
                chart = plot(f"Full-turn encoder agreement · {side}", "AS5600 phase (deg)", "centered residual (deg)",
                             series("Active map", phases, values["active_deg"]),
                             series("Candidate map", phases, values["candidate_deg"]))
                chart["note"] = "Independent sweep. Each point is a sector median relative to the geared motor, with the directional mean removed."
                plots.append(chart)
    loaded=metrics.get("loaded_output",{})
    if loaded:
        summary["loaded_output_fixture"]=f"{loaded['mass_g']:g} g at {loaded['pulley_radius_mm']:g} mm · ±{loaded['nominal_torque_nm']:.4g} N·m"
        phases_by_load=load("loaded-output-validation.json")
        for sign,curves in phases_by_load.items():
            phases=curves["phase_deg"]
            for side in ("ascending","descending"):
                values=curves[side]
                torque=int(sign)*loaded["nominal_torque_nm"]
                chart=plot(f"Loaded output residual · {torque:+.4g} N·m · {side}","AS5600 phase (deg)","centered residual (deg)",
                           series("Active map",phases,values["active_deg"]),series("Candidate map",phases,values["candidate_deg"]))
                chart["note"]="Held-out sweep relative to the geared motor encoder, at the indicated load and direction."
                plots.append(chart)
        separation=load("loaded-output-separation.json")
        if separation:
            phases=[(i+.5)*360/128 for i in range(128)]
            chart=plot("Loaded output separation","AS5600 phase (deg)","difference (+load minus −load, deg)",
                       *[series(side.title(),phases,separation[side]) for side in ("ascending","descending")])
            chart["note"]="Difference in raw output-minus-motor agreement under opposite torques at matching phase and direction. Includes compliance and gear clearance."
            plots.append(chart)
    if folds:
        def fold_chart(title, rows):
            x = list(range(1, len(rows)+1))
            curves = []
            for key in ("active","candidate"):
                for sign,direction in ((-1,"reverse"),(1,"forward")):
                    errors = [r[key+"_pwm_rmse"] for r in rows]
                    values = [e[sign] if sign in e else e[str(sign)] for e in errors]
                    curves.append(series(f"{key.title()} · {direction}", x, values))
            return plot(title, "validation pass", "PWM RMS", *curves)
        historical = any(r.get("effort_convention") != "positive_motor_direction" for r in folds)
        chart = fold_chart("Historical rotor fit · original sign" if historical else "Rotor fit · held-out error", folds)
        chart["note"]="Recorded fit · "+metrics.get("rotor",{}).get("pwm_timing","Legacy packet-time PWM")+"."
        if historical:
            chart["note"]+=" The original calculation used an earlier effort sign."
            from calibration.analysis import rotor_map, rotor_pass
            import numpy as np
            try:
                baseline = bytes.fromhex(load("active-before.json")["payload_hex"])
                active = np.frombuffer(baseline[8:264], dtype=np.int8).reshape(128,2)*float(baseline[6] if baseline[1] else 0)/100
                passes = [rotor_pass([groups[f"rotor-{i}-{leg}"] for leg in range(1,5)], speed, experiment["pwm_ceiling"])
                          for i,speed in enumerate((24,32,40,24),1)]
                replay = [rotor_map(passes[:i]+passes[i+1:],p,active_knots=active) for i,p in enumerate(passes)]
                replay_chart=fold_chart("Rotor fit · corrected sign replay", replay)
                replay_chart["note"]="Read-only reconstruction using the corrected effort sign and PWM at motor acquisition."
                plots.append(replay_chart)
                summary["corrected_folds_improving_both_directions"]=f"{sum(r['improves_both'] for r in replay)} / {len(replay)}"
            except (KeyError, ValueError, IndexError) as exc:
                summary["corrected_rotor_replay"]="Unavailable. "+str(exc)
        plots.append(chart)
    if not plots and groups and experiment:
        label, rows = max(groups.items(), key=lambda item: len(item[1]))
        t0 = int(rows[0]["tick"])
        x = [_signed_delta(int(r["tick"]), t0)/experiment["clock_hz"] for r in rows]
        plots.append(plot("Recorded output · "+label, "device time (s)", "native counts",
                          series("Output encoder", x, [int(r["native"]) for r in rows])))
    report = dict(summary=summary, plots=plots, pwm_levels=levels, segments=segments, segment=segment, archive=record,
                  history_context=calibration_history.archived_context(directory, result),
                  prerequisite_source=calibration_history.reuse_record(metrics),
                  prerequisite_steps=calibration_history.reused_steps(metrics))
    if metrics.get("rotor_turn_diagnostic"):
        report["rotor_turn_diagnostic"]=metrics["rotor_turn_diagnostic"]
    if result.get("guided"):
        report.update(guided=True, steps=result.get("steps", []),
                      device_readback=metrics.get("device_readback", {}), elapsed_s=result.get("elapsed_s"),
                      profile_decision=metrics.get("profile_decision", ""))
        for key in ("current_stage","final_phase","stage_progress","progress","start_stage","test_stage","local_stage","internal_check","chain_id","step_mode","stage_attempts","sequence"):
            if key in result:
                report[key]=result[key]
        recorded=metrics.get("commissioning",{})
        import wizard_trials
        for stage in ("controller","rotor","observer","trajectory_feedforward","backlash"):
            event=recorded.get(stage,{})
            recover_stops=(stage=="controller" and bool(accepted_returns) and result.get("run_id")==record["run_id"]
                           and result.get("uid")==record["uid"] and result.get("id")==record["id"])
            if (type(event.get("base_generation")) is int and type(event.get("generation")) is int
                    and type(event.get("accepted")) is bool and ("observations" not in event or "trial_report" not in event or recover_stops)):
                archived=load(stage+"-comparison.json")
                if (archived.get("base_generation")==event["base_generation"] and archived.get("generation")==event["generation"]
                        and archived.get("accepted") is event["accepted"]):
                    center=(experiment.get("post_drive_window") or {}).get("center",experiment.get("center"))
                    pairs=archived.get("comparisons",{})
                    recovered=recover_stops and _replay_controller_stops(pairs,metrics,groups,center)
                    if recovered or "observations" not in event:
                        event["observations"]=wizard_evidence.comparison_rows(archived.get("comparisons",{}))
                        event["tracking_plot"]=wizard_evidence.tracking_plot(archived.get("comparisons",{}))
                    directional=(metrics.get(stage) or {}).get("directional_comparisons")
                    compact=wizard_trials.matched(stage,archived,center,directional)
                    if compact:
                        if stage=="controller" and archived["accepted"] is False:
                            first=metrics.get("controller_first_trial") or {}
                            report1=first.get("trial_report") or {}
                            if report1 and not report1.get("controller_diagnostics"):
                                original=load("controller-first-trial.json")
                                gains=original.get("tuning",{}).get("candidate_gains",{})
                                if (original.get("health")==first.get("health") and original.get("reason")==first.get("reason")
                                        and [gains.get(k) for k in ("position_gain","velocity_kp","velocity_ki")]==first.get("proposed_gains")):
                                    report1["controller_diagnostics"]=wizard_trials.controller_diagnostics(original.get("comparison",{}))
                        if recovered:
                            compact["note"]+=" Per-axis times were reconstructed from the archived shaft samples and checked against each original stop."
                        event["trial_report"]=compact
        report["steps"]=wizard_evidence.attach(report["steps"],metrics,archived=True,
                                              expand_legacy=not (result.get("test_stage") or result.get("start_stage")))
        for key in ("encoder_health", "as5600", "drive_range", "commissioning", "controller_tuning", "drive_compensation", "output_correction",
                    "output_sensor_configuration","return_reference","center_map_change_counts","loaded_output"):
            if key in metrics:
                report[key] = metrics[key]
        from drive_resume import offer_recording
        if offer_recording(directory,result):
            report["resume_drive_run"]=record["run_id"]
        output = report.get("output_correction")
        if output and record["stage"] == "output_map" and comparison and not positions and "local_returns" not in output:
            report["output_correction"] = dict(output,local_returns=dict(state="recorded",
                reason="Historical single-target trial. See the matched return plots."))
    if not result.get("guided"):
        report.update(wizard_evidence.individual(record["stage"],metrics,archived=True))
        for stage,outcome in _stage_results(result,experiment.get("pwm_ceiling")).items():
            if stage in report["individual_evidence"]:
                report["individual_evidence"][stage].update(outcome)
        report["final_phase"]=result.get("final_phase")
        report["fixture"]=result.get("fixture",experiment.get("fixture"))
    return report
