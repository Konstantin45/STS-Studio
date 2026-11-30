"""Released manual checkpoints for the guided calibration worker."""
import copy
import filecmp
import json
import secrets
import shutil
import tempfile
import zlib
from pathlib import Path

import device
import profile_transactions as profiles
from calibration.controller import GAIN_NAMES
from drive_range import RangeRejected
from drive_resume import RUN_ID,interrupted_motor_stage
from guided_calibration import PRECISION_STAGES,SEQUENCE,STAGES,stage_failure


def record_basis(run,regs):
    """Fingerprint the calibration-relevant native settings and the actual firmware build."""
    if run.args.get("output_only") and not run.args.get("loaded_output"):
        return
    dev=getattr(run.session,"devices",{}).get(run.node,{})
    sensors=[dev.get(key) for key in ("board","motor","output","timed","clock")]
    if (not dev.get("as5600_diagnostics") or (dev.get("max_profile_schema") or 0)<3
            or dev.get("uid")!=run.uid or None in sensors):
        return
    identity=run.directory/"controller-identity.json"
    if identity.is_file():
        build=json.loads(identity.read_bytes()).get("build_id")
    elif run.stage not in ("sequence","controller","rotor"):
        try:
            raw=device.read_registers(run.session.serial,run.node,0xA6,32)
        except (OSError,ValueError):
            return
        build=raw[16:].hex() if len(raw)==32 and raw[:4]==b"SF\1\0" else None
    else:
        return  # record_identity already attempted the same firmware read.
    if build:
        run.metrics["commissioning_basis"]=dict(version=2,build=build,
            sensors=sensors,native_settings=bytes(regs[9:40]+regs[48:54]).hex())


def _read_record(folder,name):
    file=(folder/name).resolve(strict=True)
    if file.parent!=folder:
        raise ValueError("Calibration record lies outside the run.")
    return json.loads(file.read_bytes())


def _source(run,folder):
    result=_read_record(folder,"result.json")
    if (result.get("run_id")!=folder.name or result.get("id")!=run.node or result.get("uid")!=run.uid or
            result.get("guided") is not True or result.get("fixture")!="bare" or
            result.get("state") not in ("completed","rejected","failed","stopped")):
        return None
    metrics=result["metrics"]
    if not run.metrics.get("commissioning_basis") or metrics.get("commissioning_basis")!=run.metrics["commissioning_basis"]:
        return None
    fields=("uid","generation","crc32","payload_hex")
    before=_read_record(folder,"active-before.json")
    try:
        after=_read_record(folder,"active-after.json")
    except (ValueError,OSError):
        after={}
    readback=metrics.get("device_readback",{})
    same_final=all(after.get(k)==run.active[k] for k in fields)
    if (not same_final and run.args.get('test_stage')=='backlash' and after.get('uid')==run.uid
            and type(after.get('generation')) is int and after['generation']<run.active['generation']):
        # A subsequent loaded output sweep can legitimately store a different
        # output map. Those captures bypass that map and prove the common frame.
        from precision_commissioning import _load_condition
        then,now=(bytes.fromhex(a['payload_hex']) for a in (after,run.active))
        schema=max(then[0],now[0])
        same_final=(_load_condition(profiles.convert(then,schema))==_load_condition(profiles.convert(now,schema))
                    and zlib.crc32(then)==after['crc32'])
    verified=(same_final and [readback.get(k) for k in ("torque","lock","alarm","generation")]==[0,1,0,after.get("generation")])
    if any(before.get(k)!=run.active[k] for k in fields) and not (verified and _profile_chain(folder,metrics,before,after)):
        return None
    return result,verified


def _profile_chain(folder,metrics,before,after):
    """Verify every calibration commit connecting a capture's initial and final profile."""
    if before['uid']!=after['uid']:
        return False
    generation=before['generation']
    payload=bytes.fromhex(before['payload_hex'])
    if zlib.crc32(payload)!=before['crc32']:
        return False
    if (folder/'sensor-profile.json').is_file():
        from as5600_trial import with_preference
        sensor=_read_record(folder,'sensor-profile.json')
        updated=with_preference(payload)
        if (sensor['uid']!=before['uid'] or sensor['payload_hex']!=updated.hex() or sensor['crc32']!=zlib.crc32(updated)
                or sensor['generation']!=generation+1):
            return False
        generation,payload=sensor['generation'],updated
    for key in ('controller','observer','trajectory_feedforward','rotor','output','backlash'):
        entry=metrics.get('commissioning',{}).get(key)
        if not entry:
            continue
        physical=_read_record(folder,key+'-comparison.json')
        if (not all(entry.get(k)==physical[k] for k in ('accepted','base_generation','generation','reason'))
                or physical['base_generation']!=generation or physical['base']!=payload.hex()):
            return False
        if entry['accepted'] is True:
            payload=bytes.fromhex(physical['proposed'])
            profiles.validate(payload)
            generation+=1
        elif entry['accepted'] is not False:
            return False
        if entry['generation']!=generation or physical['stored']!=payload.hex():
            return False
    return (generation==after['generation'] and after['payload_hex']==payload.hex() and after['crc32']==zlib.crc32(payload))


def _controller_center(folder):
    experiment=_read_record(folder,"experiment.json")
    return experiment.get("post_drive_window",experiment)["center"]


def _controller_proven(run,folder,metrics):
    from controller_evidence import assess
    from controller_tracking import workload_issue
    tuning=metrics.get("controller_tuning",{})
    checkpoint=metrics.get("commissioning",{}).get("controller",{})
    accepted=checkpoint.get("accepted") is True
    pole=(tuning.get("worst_discrete_pole") if accepted else
          checkpoint.get("baseline_worst_discrete_pole",tuning.get("baseline_worst_discrete_pole")))
    gains=tuning.get("stored_gains" if accepted else "baseline_gains",{})
    payload=run.active["payload_hex"]
    if (type(pole) not in (int,float) or not 0<=pole<1 or
            [gains.get(k) for k in GAIN_NAMES]!=list(bytes.fromhex(payload)[2:5])):
        return False
    try:
        if not checkpoint:
            standing=_read_record(folder,"controller-standing.json")
            basis=_read_record(folder,"sensor-profile.json" if (folder/"sensor-profile.json").is_file() else "active-before.json")
            return (tuning.get("state")=="retained" and tuning.get("candidate_gains") is None
                    and standing["base"]==basis["payload_hex"] and standing["generation"]==basis["generation"]
                    and bytes.fromhex(standing["base"])[1:6]==bytes.fromhex(payload)[1:6]
                    and all(assess(standing["comparisons"][name])["state"]=="clear" for name in ("active","candidate")))
        physical=_read_record(folder,"controller-comparison.json")
        if assess(physical["comparisons"]["candidate" if accepted else "active"])["state"]!="clear":
            return False
        if accepted:
            stored=bytes.fromhex(physical['stored'])
            comparisons=physical["comparisons"]
            if (not comparisons.get("active") or
                    workload_issue(comparisons,_controller_center(folder))):
                return False
            return (tuning.get('state')=='verified' and stored[1:6]==bytes.fromhex(payload)[1:6]
                    and checkpoint.get('generation')==physical['generation']==physical['base_generation']+1
                    and physical['accepted'] is True and physical['proposed']==physical['stored']
                    and all(len(physical['comparisons'].get(k,[]))==2 for k in ('active','candidate')))
        generation=physical["generation"]
        return (checkpoint.get("using_baseline") is True and checkpoint.get("accepted") is False and
                all(checkpoint.get(k)==physical[k] for k in ("base_generation","generation","accepted","reason")) and
                physical["base_generation"]==physical["generation"]==generation and
                physical["base"]==physical["stored"] and bytes.fromhex(physical['stored'])[1:6]==bytes.fromhex(payload)[1:6] and
                all(physical["comparisons"].get(k) for k in ("active","candidate")))
    except (KeyError,TypeError,ValueError,OSError):
        return False


def _resumed_rotor_prefix(run,child,result,candidates,required):
    """Recover the two sensor steps from the exact parent of a resumed controller experiment."""
    import drive_resume
    inherited=["encoders","output_filter"]
    metrics=result["metrics"]
    link=metrics.get("prerequisite_source",{})
    resume=_read_record(child,"resumed-drive.json")
    key=resume.get("source_run")
    stages=result["steps"]
    state={s["id"]:s["state"] for s in stages}
    if (result.get("start_stage")!="controller" or result.get("test_stage") or result.get("current_stage")!="rotor"
            or state.get("rotor") not in ("rejected","failed") or any(k in state for k in inherited)
            or required[:2]!=inherited or not isinstance(key,str) or not RUN_ID.fullmatch(key) or key==child.name
            or metrics.get("resumed_drive")!=resume or resume.get("confirmed_by")!="capture_receipt"
            or resume.get("source_generation")!=run.active["generation"] or link.get("run_id")!=key
            or link.get("stages")!=inherited or _read_record(child,"experiment.json").get("resume_drive_run")!=key):
        raise ValueError("The resumed controller does not identify its original sensor and motor run.")
    parent=child.parent/key
    if parent.resolve()!=parent or parent not in candidates or candidates.index(parent)<=candidates.index(child):
        raise ValueError("The parent recording must precede the resumed controller run.")
    for middle in candidates[:candidates.index(parent)]:
        if middle in (child,run.directory):
            continue
        recorded=_read_record(middle,"result.json")
        if (recorded.get("uid")==run.uid and recorded.get("id")==run.node and
                not recorded.get("metrics",{}).get("prerequisite_rejection") and
                any(s["id"] in required and s["state"] not in ("pending","not_run","skipped") for s in recorded.get("steps",[]))):
            raise ValueError("A newer measurement supersedes the linked parent or controller prerequisites.")
    source=_source(run,parent)
    if not source or not source[1] or not drive_resume.interrupted_controller_capture(source[0]):
        raise ValueError("The original commissioning run no longer verifies its direct drive capture and profile.")
    earlier=source[0]
    fields=("uid","generation","crc32","payload_hex")
    for folder in (parent,child):
        for name in ("active-before.json","active-after.json"):
            profile=_read_record(folder,name)
            if any(profile.get(k)!=run.active.get(k) for k in fields):
                raise ValueError("The linked sensor and controller recordings require the same unchanged live profile.")
    before=earlier["metrics"]
    sensor=before.get("as5600",{})
    if (sensor.get("active_conf")!=link.get("output_sensor_configuration")
            or earlier.get("start_stage") or earlier.get("test_stage") or before.get("resumed_drive")
            or _read_record(parent,"experiment.json").get("resume_drive_run")):
        raise ValueError("The original sensor configuration or commissioning order is inconsistent.")
    # Re-verify the immutable measurement at the time of its documented import.
    # A new direct-drive replay would still need a new live same-boot check.
    imported=child/"resumed-drive.json"
    waves=drive_resume.load(child.parent,key,run.node,run.uid,run.active,now=imported.stat().st_mtime)
    actual_age=imported.stat().st_mtime-waves["mtime"]
    stamp=resume.get("clock",{}).get("elapsed_s")
    if (type(stamp) not in (int,float) or not abs(actual_age-stamp)<=5+.015*max(actual_age,0)
            or resume.get("working_pwm")!=waves["measured"]["working_pwm"]
            or waves["measured"]!=_read_record(child,"drive-range.json")
            or resume.get("controller_window")!=list(waves["controller_window"])):
        raise ValueError("The imported PWM range, return geometry or recorded timing does not match its parent.")
    path=(child/"resumed-drive-samples.csv").resolve(strict=True)
    if path.parent!=child:
        raise ValueError("The resumed waveforms lie outside the controller recording.")
    drive_resume.verify_waveform_copy(waves,path)
    for key in PRECISION_STAGES[:2]:
        if key in required and _read_record(child,key+"-qualification.json")!=metrics.get(key):
            raise ValueError(f"The separate {key} qualification record disagrees with the resumed run.")
    sensors=[s for s in earlier["steps"] if s.get("id") in inherited]
    return sensors+stages,dict(metrics,encoder_health=before["encoder_health"],as5600=sensor),parent.name


def require_prerequisites(run):
    """Standalone diagnostics never stand in for the prefix of an automatic commissioning run."""
    start=run.args.get("start_stage") or (run.args.get("test_stage") if run.args.get("test_stage") in PRECISION_STAGES else None)
    resume=run.args.get("resume_drive_run")
    required=[]
    if start:
        required=[key for key in SEQUENCE[:SEQUENCE.index(start)] if key not in run.guide.steps
                  and (key not in PRECISION_STAGES or run.active.get(key))
                  and (key!="output_map" or run.args.get("full_turn_output"))]
    if not required and not resume:
        return
    def reject(message):
        run.gui_stage(start or "range")
        run.metrics["prerequisite_rejection"]=message
        raise RangeRejected(message+" Start calibration from Preflight to measure the required stages in order.")
    root=run.directory.parent.resolve()
    candidates=sorted((path.parent for path in root.glob("*/result.json") if RUN_ID.fullmatch(path.parent.name)),
                      key=lambda p:((p/"result.json").stat().st_mtime_ns,p.name),reverse=True)
    watched=set(required) | ({"encoders","output_filter","range","drive"} if resume else set())
    read_error=(KeyError,TypeError,ValueError,OSError)
    sensor=None
    for folder in candidates:
        if folder==run.directory or folder.resolve().parent!=root:
            continue
        try:
            source=_source(run,folder.resolve())
        except read_error:
            continue
        if source is None:
            continue
        result,verified=source
        if result["metrics"].get("prerequisite_rejection"):
            continue  # This run was stopped before its first measurement.
        sequence=result.get("steps",[])
        measured=[s["id"] for s in sequence if isinstance(s,dict) and s.get("id") in watched and
                  s.get("state") not in ("pending","not_run","skipped")]
        if result.get("test_stage") or result.get("stage")!="sequence" or (resume and folder.name!=resume):
            if measured:
                reject(f"{STAGES[measured[0]][0]} was measured again after the commissioning record. Its dependent stages need a new run.")
            continue
        if resume and not interrupted_motor_stage(result):
            reject("This motor recording is not a recoverable acquisition from a full calibration.")
        metrics=result["metrics"]
        if not verified or (result["state"]!="completed" and metrics.get("profile_decision")!="Previous profile retained and verified."):
            if measured:
                reject("The latest commissioning attempt did not verify its saved profile after interruption.")
            continue
        sensor_parent=None
        if start=="rotor" and metrics.get("resumed_drive") and "encoders" not in {s["id"] for s in sequence}:
            try:
                sequence,metrics,sensor_parent=_resumed_rotor_prefix(run,folder,result,candidates,required)
            except read_error as exc:
                reject(f"The linked commissioning evidence could not be verified. {exc}")
        conf=metrics.get("as5600",{}).get("active_conf")
        if type(conf) is not int:
            if measured:
                reject("The latest run did not verify the output sensor settings used for the required stages.")
            continue
        if sensor is None:
            sensor=run.sensor_conf()
        if sensor!=conf:
            if sensor_parent:
                reject("The live output sensor settings differ from the verified parent recording.")
            continue
        ordered=[s.get("id") for s in sequence if isinstance(s,dict) and s.get("id") in required]
        rows={s["id"]:s for s in sequence if isinstance(s,dict) and "id" in s}
        # Use one comparable commissioning run. A diagnostic or an old green result
        # cannot override an unsuccessful prerequisite in a newer matching run.
        for key in required:
            row=rows.get(key,{})
            if (row.get("state") not in ("completed","verified","retained") or stage_failure(key,metrics)
                    or (key=="controller" and not _controller_proven(run,folder,metrics))):
                reject(f"{STAGES[key][0]} did not pass in the most recent matching commissioning run.")
        if ordered!=required:
            reject("Earlier stages were not verified in commissioning order.")
        run.metrics["prerequisite_source"]=dict(run_id=folder.name,stages=required,output_sensor_configuration=conf)
        if sensor_parent:
            run.metrics["prerequisite_source"]["stage_sources"]={k:(sensor_parent if k in ("encoders","output_filter")
                                                                  else folder.name) for k in required}
        if "encoders" in required and not bytes.fromhex(run.active["payload_hex"])[1]:
            run.metrics["prerequisite_source"]["encoder_moves"]=metrics.get("encoder_health",{}).get("moves",[])
        return
    if resume:
        reject("The motor recording lacks matching firmware, sensor settings or verified profile.")
    first=STAGES[required[0]][0]
    reject(f"No commissioning record verifies {first} and the required stages on this servo configuration.")


def read_boundary(run):
    """Only a released servo with the original connection and a verified durable profile can resume."""
    with run.session.lock:
        run.check()
        port = run.session.serial
        if port is None or port is not run.start_port or run.session.selected != run.node:
            raise ValueError("The prepared serial connection or selected servo changed.")
        saved = profiles._read(port, run.node)
        fields = ("uid", "generation", "crc32", "payload_hex")
        if saved["uid"] != run.uid or any(saved[k] != run.active[k] for k in fields):
            raise ValueError("The servo identity or durable profile changed before the manual checkpoint.")
        status = profiles._status(port, run.node)
        guard = device.read_registers(port, run.node, 0xa5, 32)
        regs = device.read_registers(port, run.node, 0, 67)
        dual = device.read_registers(port, run.node, 0xa0, 40)
        if (run.tx is not None or status["flags"] & 11 or status["crc32"] != saved["crc32"]
                or status["generation"] != saved["generation"] or len(guard) != 32
                or guard[:3] != b"SM\1" or guard[10] not in (0,4) or len(regs) != 67
                or len(dual) != 40 or dual[:3] != b"DF\1" or dual[9]
                or regs[33] or regs[40] or regs[55] != 1 or any(regs[64:67])):
            raise ValueError("Manual control requires verified torque release, idle motion, locked settings and no staged profile or alarm.")
        return {k: saved[k] for k in fields}


def confirm(session, args):
    with session.lock:
        run = getattr(session, "calibration_run", None)
        pending = run.view.get("waiting_step") if run else None
        if (not pending or run.stop.is_set() or session.closed.is_set() or session.selected != run.node
                or session.serial is not run.start_port or type(args.get("id")) is not int
                or any(args.get(k) != pending[k] for k in ("id","run_id","uid","stage","token"))
                or ("attempt" in args and args["attempt"] != pending["attempt"])):
            raise ValueError("This action does not match the current servo and pending stage attempt.")
        action = args.get("action")
        if action not in ("continue", "repeat") or not pending["can_"+action]:
            raise ValueError("The requested action is unavailable for this stage result.")
        # Consume the token under the same lock as snapshots and conflicting requests.
        # Only the worker does serial readback and proceeds with the next motion.
        run.step_action = action
        run.view.pop("waiting_step")
        return dict(accepted=True, action=action, stage=pending["stage"], attempt=pending["attempt"],
                    run_id=run.id, uid=run.uid)


def wait(run, key, number, failure, repeat, boundary):
    message = failure or run.guide.steps[key]["detail"]
    request = dict(id=run.node, uid=run.uid, run_id=run.id, stage=key, attempt=number,
                   token=secrets.token_hex(16), can_continue=not bool(failure), can_repeat=repeat,
                   message=message)
    if failure and not repeat:
        raise RangeRejected(failure)
    with run.session.lock:
        run.check()
        run.step_action = None
        run.view.update(waiting_step=request, message=message, metrics=run.metrics.copy())
    try:
        while True:
            run.check()
            with run.session.lock:
                action = run.step_action
            if action:
                if read_boundary(run) != boundary:
                    raise ValueError("Manual checkpoint profile changed while waiting.")
                return action
            run.stop.wait(.1)
    finally:
        with run.session.lock:
            run.view.pop("waiting_step", None)
            run.step_action = None


def _artifacts(directory):
    shared = {"samples.csv","wizard-progress.json","manual-steps.json","result.json"}
    return {p.name: p for p in directory.iterdir() if p.is_file() and p.name not in shared}


def _state(run):
    # These are stage outputs/inputs held by the worker in addition to its metrics.
    names = ("metrics","drive_model","drive_periods","drive_total","cap","lo","center","hi",
             "radius","amplitude","ready_profile_tx","comparison_stage","candidate",
             "staged_payload","expected_profile","load_clock")
    return {name: copy.deepcopy(getattr(run, name)) for name in names if hasattr(run,name)}, names


class Attempt:
    """Keep superseded raw samples and artifacts separate from the final fit and replay."""
    def __init__(self, run, key, number, baseline_dir):
        self.run = run
        self.key = key
        self.number = number
        self.record = run.directory/"attempts"/key/str(number)
        self.record.mkdir(parents=True, exist_ok=False)
        self.base = {k:run.active[k] for k in ("uid","generation","crc32","payload_hex")} if hasattr(run,"active") else None
        self.saved_state, self.names = _state(run)
        self.offset = self.sample_offset()
        self.backup = Path(baseline_dir)
        for name,path in _artifacts(run.directory).items():
            shutil.copy2(path, self.backup/name)

    def sample_offset(self):
        if self.run.stream is None:
            return 0
        self.run.stream.flush()
        return self.run.stream.tell()

    def save(self, result, reason, readback=None):
        from calibration_workflow import _save
        end = self.sample_offset()
        entry = dict(uid=self.run.uid, run_id=self.run.id, stage=self.key, attempt=self.number,
                     base=self.base or readback, readback=readback, result=result, reason=reason,
                     sample_bytes=[self.offset,end])
        self.changed = []
        for name,path in _artifacts(self.run.directory).items():
            old = self.backup/name
            if old.exists() and filecmp.cmp(path,old,shallow=False):
                continue
            shutil.copy2(path,self.record/name)
            self.changed.append((path,old))
        entry["artifacts"]=[path.name for path,_ in self.changed]
        _save(self.record/"status.json",entry)
        with self.run.session.lock:
            rows=self.run.view.setdefault("stage_attempts",{}).setdefault(self.key,[])
            short=dict(attempt=self.number,result=result,reason=reason,archive=f"attempts/{self.key}/{self.number}")
            if len(rows)<self.number:
                rows.append(short)
            else:
                rows[-1]=short
        return entry

    def rewind(self, entry):
        from calibration_workflow import _save
        run = self.run
        _save(self.record/"metrics.json",run.metrics)
        if run.stream is not None:
            path = run.directory/"samples.csv"
            with path.open("rb") as src, (self.record/"samples.csv").open("xb") as dest:
                dest.write(src.readline())
                src.seek(self.offset)
                shutil.copyfileobj(src,dest)
        files = _artifacts(run.directory)
        entry.update(superseded=True, raw="samples.csv" if run.stream is not None else None)
        _save(self.record/"status.json",entry)
        if run.stream is not None:
            run.stream.seek(self.offset)
            run.stream.truncate()
        for path,old in self.changed:
            if old.exists():
                shutil.copy2(old,path)
            else:
                path.unlink()
        for old in self.backup.iterdir():
            if old.name not in files:
                shutil.copy2(old,run.directory/old.name)
        with run.session.lock:
            for name in self.names:
                if name in self.saved_state:
                    setattr(run,name,self.saved_state[name])
                elif hasattr(run,name):
                    delattr(run,name)
            run.view["metrics"]=run.metrics.copy()


def perform(run, key, operation, finish):
    """Run one graph node. Only the final attempt's return value and data flow downstream."""
    number = 0
    while True:
        number += 1
        run.gui_stage(key)
        run.check()
        with tempfile.TemporaryDirectory(prefix="sts-calibration-inputs-") as before:
            attempt = Attempt(run,key,number,before)
            try:
                result = operation()
                failure = finish()
            except RangeRejected as exc:
                result, failure = None, str(exc)
            except Exception as exc:
                attempt.save("interrupted",str(exc))
                raise
            try:
                boundary = read_boundary(run)
            except (ValueError, OSError) as exc:
                attempt.save("interrupted",str(exc))
                raise
            if failure:
                run.guide.steps[key].update(state="rejected",detail=failure,fraction=1.)
            entry = attempt.save("rejected" if failure else "completed", failure or run.guide.steps[key]["detail"], boundary)
            run.save_wizard_progress()
            if key == "verify":
                if failure:
                    raise RangeRejected(failure)
                return result
            repeat = key != "preflight" and attempt.base == boundary
            if "resume_drive_run" in run.args and key in ("range","drive"):
                repeat = False
            if wait(run,key,number,failure,repeat,boundary) == "continue":
                return result
            attempt.rewind(entry)
