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
import calibration_attempts as attempts
import local_stage_evidence as local_evidence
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


_read_record=local_evidence.read


def _input_chain(run):
    chain=getattr(run,"chain_id",None) or run.args.get("chain_id")
    # A newly created root's metadata is not an explicit request to reuse a
    # previous chain. Preserve legacy resume requests without a chain argument.
    return None if (chain==getattr(run,"id",None) and run.args.get("resume_drive_run")
                    and not run.args.get("chain_id")) else chain


def same_chain(run,result):
    """Explicit wizard chains cannot consume or be superseded by another attempt tree."""
    chain=_input_chain(run)
    return not chain or result.get("run_id")==chain or result.get("chain_id")==chain


def _source(run,folder,result=None,*,stages=None):
    if result is None:
        result=_read_record(folder,"result.json")
    if (not same_chain(run,result) or result.get("run_id")!=folder.name or result.get("id")!=run.node or result.get("uid")!=run.uid or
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
    profile=run.active
    if after and any(after.get(k)!=profile[k] for k in fields) and _input_chain(run):
        from calibration_profile_chain import measurement_run
        selected=stages if stages is not None else [row["id"] for row in result.get("steps",[])
            if row.get("state") in ("completed","verified","retained") and row.get("id") not in ("preflight","verify")]
        selected=[key for key in selected if any(row.get("id")==key for row in result.get("steps",[]))]
        profile=measurement_run(run,folder,result,selected).active
    readback=metrics.get("device_readback",{})
    same_final=all(after.get(k)==profile[k] for k in fields)
    if (not same_final and run.args.get('test_stage')=='backlash' and after.get('uid')==run.uid
            and type(after.get('generation')) is int and after['generation']<run.active['generation']):
        # A subsequent loaded output sweep can legitimately store a different
        # output map. Those captures bypass that map and prove the common frame.
        from precision_commissioning import _load_condition
        then,now=(bytes.fromhex(a['payload_hex']) for a in (after,run.active))
        schema=max(then[0],now[0])
        same_final=(_load_condition(profiles.convert(then,schema))==_load_condition(profiles.convert(now,schema))
                    and zlib.crc32(then)==after['crc32'])
    verified=(same_final and readback.get("purpose") in (None,"final","after_interruption")
              and [readback.get(k) for k in ("torque","lock","alarm","generation")]==[0,1,0,after.get("generation")])
    if any(before.get(k)!=profile[k] for k in fields) and not (verified and _profile_chain(folder,metrics,before,after,result)):
        return None
    return result,verified


def _profile_chain(folder,metrics,before,after,result=None):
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
    entries=metrics.get('commissioning',{})
    recorded=result or {}
    steps=[s.get('id') for s in recorded.get('steps',[])]
    receipt_names={key:key for key in ('controller','observer','trajectory_feedforward','rotor','backlash')}
    receipt_names['output_map']='output'
    def receipt_order(stages):
        return [receipt_names[stage] for stage in stages if receipt_names.get(stage) in entries]
    # Use the actual topology which produced the receipts. Older guided archives
    # have the performed steps only. Pre-wizard records use the original order.
    keys=receipt_order(recorded.get('sequence') or steps or SEQUENCE)
    if len(keys)!=len(entries) or set(keys)!=set(entries) or (steps and receipt_order(steps)!=keys):
        return False
    for key in keys:
        entry=entries[key]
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


def _measured(result,watched):
    return [s for s in result.get("steps",[]) if isinstance(s,dict) and s.get("id") in watched
            and s.get("state") not in (None,"pending","not_run","skipped")]



def _unmeasured_filter_archive_failure(run,folder,result,sensor):
    """An unchanged read-only filter setup is not a failed sensor measurement.

    Older archives lack a typed premeasurement receipt. Recognize only their
    failed wizard-boundary rename, with no sensor result or sample acquisition,
    the CONF read before the boundary, and a verified unchanged durable profile.
    """
    from calibration_motion import CSV_FIELDS
    metrics=result.get("metrics",{})
    if (result.get("state")!="failed" or result.get("test_stage")!="output_filter"
            or result.get("current_stage")!="output_filter" or metrics.get("as5600")
            or metrics.get("measurement_profiles") or metrics.get("stage_preparation")
            or metrics.get("selected_stage_sensor_conf")!=sensor or type(sensor) is not int):
        return False
    expected="[WinError 5] Access is denied: "+repr(str(folder/"wizard-progress.tmp"))+" -> "+repr(str(folder/"wizard-progress.json"))
    if result.get("message")!=expected:
        return False
    stages={s.get("id"):s for s in result.get("steps",[])}
    if (set(stages)!={"preflight","output_filter","verify"} or stages["preflight"].get("state")!="completed"
            or stages["output_filter"].get("state")!="failed" or stages["output_filter"].get("fraction")!=0
            or stages["verify"].get("state")!="not_run" or (folder/"sensor-profile.json").exists()):
        return False
    try:
        import csv
        with (folder/"samples.csv").open(newline="",encoding="utf8") as stream:
            rows=csv.reader(stream)
            if next(rows,None)!=list(CSV_FIELDS) or next(rows,None) is not None:
                return False
        source=_source(run,folder,result)
        before=_read_record(folder,"active-before.json")
        after=_read_record(folder,"active-after.json")
        return bool(source and source[1] and all(before.get(k)==after.get(k) for k in ("uid","generation","crc32","payload_hex")))
    except (OSError,ValueError,KeyError,TypeError):
        return False


def _corroborate(run,folder,result,rows,confirmed,sensor):
    """Verify a newer independent check without importing its samples, model or gains."""
    metrics=result.get("metrics",{})
    checks=[s for s in rows if s["id"] not in confirmed]
    if not checks:
        return
    for row in checks:
        key=row["id"]
        if (row.get("state") not in ("verified","completed","retained") or stage_failure(key,metrics)
                or (key=="controller" and not _controller_proven(run,folder,metrics))):
            raise ValueError(f"{STAGES[key][0]} did not pass when measured again and supersedes its earlier result.")
    local_evidence.verify_setup(folder,result,run.node,run.active,run.metrics.get("commissioning_basis"),sensor,
                                chain_stages=[row["id"] for row in checks],run=run)
    if any(row["id"] in ("range","drive") for row in checks):
        current_range=confirmed.get("range",(folder,metrics))[1]["drive_range"]
        attempts.check_range(run,current_range["working_pwm"])
    for row in checks:
        confirmed[row["id"]]=(folder,metrics)


def _refit_model(run,folder):
    import drive_resume
    import drive_range
    import numpy as np
    from calibration import motor_model
    saved=_read_record(folder,"motor-model.json")
    acquisition=_read_record(folder,"motor-acquisition.json")
    wave=drive_resume.load(folder.parent,folder.name,run.node,run.uid,run.active,qualified_model=True,evidence_run=run)
    if (wave["zero"]!=run.output_zero or wave["experiment"]["pwm_ceiling"]!=run.cap or
            acquisition["working_pwm"]!=wave["measured"]["working_pwm"] or
            acquisition["long_levels"]!=sorted(wave["longs"]) or
            acquisition.get("capture_window")!=wave["measured"].get("capture_window")):
        raise ValueError("The saved motor experiment uses different drive limits, acquisition geometry or output zero.")
    periods=[acquisition["motor_period_s"],acquisition["output_period_s"]]
    model=motor_model(*wave["repeats"])
    for rates in (periods,run.sample_periods()):
        reason=drive_range.model_rejection(model,wave["levels"],rates)
        if reason:
            raise ValueError(reason)
    if (saved.get("qualified_for_control") is not True or saved.get("status")!="fitted" or
            any(not np.allclose(saved[k],model[k],rtol=1e-7,atol=1e-10)
                for k in ("continuous_a","continuous_b","emf","friction","curve","qualified_pwm"))):
        raise ValueError("The archived fit disagrees with the independent replay of its recorded PWM blocks.")
    model.update(status="fitted",qualified_for_control=True)
    return model,tuple(periods)


def _saved_model(run,folders,sensor):
    """Locate the latest measured range and plant on this bare servo. Never cross a later failure."""
    confirmation={}
    for folder in folders:
        if folder.resolve().parent!=run.directory.parent.resolve() or folder==run.directory:
            continue
        result=_read_record(folder,"result.json")
        metrics=result.get("metrics",{})
        if (not same_chain(run,result) or result.get("uid")!=run.uid or result.get("id")!=run.node or result.get("fixture")!="bare" or
                not result.get("guided") or metrics.get("prerequisite_rejection")):
            continue
        measured=_measured(result,{"range","drive"})
        incomplete={key:value for key,value in attempts.incomplete_stages(run,folder,result,sensor).items()
                    if key not in confirmation}
        if incomplete:
            attempts.remember(run,incomplete)
            measured=[row for row in measured if row["id"] not in incomplete]
        if not measured:
            continue
        _corroborate(run,folder,result,measured,confirmation,sensor)
        if "drive" in {s["id"] for s in measured}:
            latest_range=confirmation.get("range")
            model,periods=_refit_model(run,folder)
            domain=model["qualified_pwm"]
            current=latest_range[1]["drive_range"]["working_pwm"] if latest_range else metrics["drive_range"]["working_pwm"]
            operating=[max(domain[0],current[0]),min(domain[1],current[1])]
            if operating[0]>=operating[1]:
                raise ValueError("The accepted PWM range and motor model have no shared duty interval. Record Motor model in the current range.")
            model=dict(model,operating_pwm=operating)
            range_source=(metrics.get("prerequisite_source",{}).get("stage_sources",{}).get("range") or folder.name)
            run.metrics["model_operating_domain"]=dict(model_run_id=folder.name,
                range_run_id=latest_range[0].name if latest_range else range_source,
                qualified_pwm=list(domain),working_pwm=list(current),operating_pwm=operating)
            return folder,model,periods
    raise ValueError("No completed, independently validated motor model is available. Run Motor model with the shaft free.")


def _controller_proven(run,folder,metrics):
    from controller_evidence import assess
    from controller_tracking import assess_comparison, complete_comparison_batches, workload_issue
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
        comparisons=physical['comparisons']
        count=len(comparisons.get('active',[]))
        if count not in (2,4) or len(comparisons.get('candidate',[]))!=count:
            return False
        if count==4:
            assessment=physical.get('assessment',{})
            batches=physical.get('comparison_batches',[])
            if (not complete_comparison_batches(physical) or
                    assessment.get('outcome') not in (('accepted',) if accepted else ('rejected','inconclusive','no_benefit'))):
                return False
            health={name:assess(comparisons[name],expected_pairs=4) for name in ('active','candidate')}
            first=batches[0]['comparisons']
            initial={name:assess(first[name]) for name in ('active','candidate')}
            center=_controller_center(folder)
            if (not assess_comparison(first,center,initial,require_common_limit=True).retry_eligible or
                    (accepted and (any(h['state']!='clear' for h in health.values()) or
                     assess_comparison(comparisons,center,health,require_common_limit=True).outcome!='accepted'))):
                return False
        if assess(comparisons["candidate" if accepted else "active"],expected_pairs=count)["state"]!="clear":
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
                    and all(len(physical['comparisons'].get(k,[]))==count for k in ('active','candidate')))
        generation=physical["generation"]
        return (checkpoint.get("using_baseline") is True and checkpoint.get("accepted") is False and
                all(checkpoint.get(k)==physical[k] for k in ("base_generation","generation","accepted","reason")) and
                physical["base_generation"]==physical["generation"]==generation and
                physical["base"]==physical["stored"] and bytes.fromhex(physical['stored'])[1:6]==bytes.fromhex(payload)[1:6] and
                all(physical["comparisons"].get(k) for k in ("active","candidate")))
    except (KeyError,TypeError,ValueError,OSError):
        return False


def _resumed_rotor_prefix(run,child,result,candidates,required,confirmed,sensor):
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
    for middle in candidates[candidates.index(child)+1:candidates.index(parent)]:
        recorded=_read_record(middle,"result.json")
        if (same_chain(run,recorded) and recorded.get("uid")==run.uid and recorded.get("id")==run.node and
                not recorded.get("metrics",{}).get("prerequisite_rejection")):
            rows=_measured(recorded,set(inherited+["range","drive"]))
            _corroborate(run,middle,recorded,rows,confirmed,sensor)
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


def _latest_input(run,folders,key,sensor):
    root=run.directory.parent.resolve()
    for folder in folders:
        if folder==run.directory or folder.resolve().parent!=root:
            continue
        result=_read_record(folder,"result.json")
        if (not same_chain(run,result) or result.get("uid")!=run.uid or result.get("id")!=run.node or result.get("fixture")!="bare"
                or not result.get("guided") or result.get("metrics",{}).get("prerequisite_rejection")):
            continue
        rows=_measured(result,{key})
        incomplete={stage:value for stage,value in attempts.incomplete_stages(run,folder,result,sensor).items()
                    if stage==key}
        if incomplete:
            attempts.remember(run,incomplete)
            rows=[row for row in rows if row["id"] not in incomplete]
        if not rows:
            continue
        _corroborate(run,folder,result,rows,{},sensor)
        return folder,result,rows[0]
    raise ValueError(f"No verified {STAGES[key][0]} measurement is available for this servo configuration.")


def _filter_encoder_basis(run,folder,metrics,sensor):
    """Follow a physically qualified filter-only change back to its encoder setup."""
    trial=metrics.get("as5600",{})
    if trial.get("state")!="applied":
        return run,sensor
    from as5600_trial import HYST,decision
    before=_read_record(folder,"active-before.json")
    saved=_read_record(folder,"sensor-profile.json")
    commit=trial.get("filter_commit",{})
    baseline=trial.get("baseline_conf")
    if (type(baseline) is not int or trial.get("trial_conf")!=sensor or sensor!=((baseline & ~HYST)|4)
            or decision(trial.get("runs",[]))[0]!="qualified" or not commit.get("tx")
            or commit.get("filter_only") is not True or trial.get("generation")!=saved["generation"]
            or (commit.get("before_generation"),commit.get("before_crc32"),commit.get("crc32"))!=
               (before["generation"],before["crc32"],saved["crc32"])):
        raise ValueError("The changed sensor setting lacks its qualified filter-only comparison and commit.")
    prior=copy.copy(run)
    prior.active=before
    return prior,baseline


def require_prerequisites(run):
    """Keep related model evidence together across independently repeated tests."""
    single=run.args.get("test_stage") or ("output_map" if run.args.get("output_only") else None)
    if ((single=="returns" or run.args.get("start_stage")=="returns")
            and set(run.guide.steps)<={"preflight","returns","verify"}):
        # Returns measures the installed profile afresh; no historical plant,
        # gain proposal or map fit enters this calculation. A firmware update
        # changes that new measurement's basis, not its ability to be measured.
        # Keep the normal live UID/profile/owner/release boundary and preflight
        # frame/travel checks, without promoting old stages to new passes.
        saved=read_boundary(run)
        sensor=run.sensor_conf() if run.session.devices[run.node].get("as5600_diagnostics") else None
        if sensor is not None:
            run.metrics["selected_stage_sensor_conf"]=sensor
        run.metrics["installed_profile_assessment"]=dict(stage="returns",profile=saved,
            commissioning_basis=copy.deepcopy(run.metrics.get("commissioning_basis",{})),
            output_sensor_configuration=sensor,imported_stages=[])
        return
    chain=_input_chain(run)
    order=getattr(run.guide,"sequence",SEQUENCE)
    if single=="backlash" and "backlash" not in order:
        index=order.index("returns")
        order=(*order[:index],"backlash",*order[index:])
    model_based_rotor=(single=="rotor" and getattr(run,"rotor_first",False))
    start=run.args.get("start_stage") or (single if single in PRECISION_STAGES or single=="controller" or model_based_rotor else None)
    if chain and single in order and single!="preflight":
        start=single
    resume=run.args.get("resume_drive_run")
    required=[]
    if start:
        required=[key for key in order[:order.index(start)] if key not in run.guide.steps
                  and (key not in PRECISION_STAGES or run.active.get(key))
                  and (key!="output_map" or run.args.get("full_turn_output"))
                  and not (not chain and single=="controller" and key=="rotor")]
    sensor=None
    if ((start or single) and "encoders" not in run.guide.steps and run.metrics.get("commissioning_basis")
            and (set(run.guide.steps)-{"preflight","verify","fixed_output"})):
        # Previously only the full sequence archived CONF. An independent
        # diagnostic can now identify the sensor setup it measured as well.
        try:
            sensor=run.sensor_conf()
            run.metrics["selected_stage_sensor_conf"]=sensor
        except (OSError,ValueError):
            pass  # Missing evidence cannot confirm an older prerequisite.
    standalone_input=None
    if single=="drive" and not resume and not chain:
        standalone_input="range"
    if single=="output_filter" and not run.args.get("keep_sensor_settings") and not chain:
        from as5600_trial import HYST
        # Reading an already selected one-count setting is a stationary test.
        if type(sensor) is not int:
            sensor=run.sensor_conf()
        if sensor & HYST != 4:
            standalone_input="encoders"
    if not required and not resume and not standalone_input:
        if single and run.metrics.get("commissioning_basis"):
            if sensor is None:
                try:
                    sensor=run.sensor_conf()
                    run.metrics["selected_stage_sensor_conf"]=sensor
                except (OSError,ValueError):
                    pass
            from calibration_history import record_prerequisite_steps
            record_prerequisite_steps(run)
        return
    def reject(message):
        run.gui_stage(single or start or "range")
        run.metrics["prerequisite_rejection"]=message
        action=(f" Run {STAGES[standalone_input][0]} first, then run {STAGES[single][0]} again." if standalone_input else
                f" Complete the required stage in this calibration chain, then retry {STAGES.get(single or start,('calibration',))[0]}." if chain else
                " Start calibration from Preflight to measure the required stages in order.")
        raise RangeRejected(message+action)
    root=run.directory.parent.resolve()
    candidates=sorted((path.parent for path in root.glob("*/result.json") if RUN_ID.fullmatch(path.parent.name)),
                      key=lambda p:((p/"result.json").stat().st_mtime_ns,p.name),reverse=True)
    read_error=(KeyError,TypeError,ValueError,OSError)
    if standalone_input:
        try:
            folder,result,_=_latest_input(run,candidates,standalone_input,sensor)
            if standalone_input=="range":
                run.metrics["drive_range"]=local_evidence.measured_range(folder,result,run.cap)
            else:
                health=result["metrics"]["encoder_health"]
                if ({m.get("direction") for m in health["moves"]}!={-1,1}
                        or any(health["sensors"][axis].get("state") not in ("ok","warning") for axis in ("motor","output"))):
                    raise ValueError("No measured reversals from both encoders are available.")
            run.metrics["prerequisite_source"]=dict(run_id=folder.name,stages=[standalone_input],
                stage_sources={standalone_input:folder.name},output_sensor_configuration=sensor)
            from calibration_history import record_prerequisite_steps
            record_prerequisite_steps(run)
            return
        except read_error as exc:
            reject(f"{STAGES[standalone_input][0]} prerequisite: {exc}")
    imported=None
    original_required=required
    fresh_range=None
    if start=="drive" and not resume and "range" in required:
        # A new plant recording consumes the newest qualified range. Its older
        # encoder/filter provenance does not bind it to an obsolete PWM band.
        try:
            folder,result,_=_latest_input(run,candidates,"range",sensor)
            fresh_range=(folder,local_evidence.measured_range(folder,result,run.cap))
        except read_error as exc:
            reject(f"PWM range prerequisite: {exc}")
        required=[key for key in required if key!="range"]
    if (not resume and "drive" not in run.guide.steps and
            (start=="controller" or (start=="rotor" and getattr(run,"rotor_first",False)))):
        try:
            if sensor is None:
                sensor=run.sensor_conf()
            imported=_saved_model(run,candidates,sensor)
        except read_error as exc:
            reject(f"Motor model prerequisite: {exc}")
        required=[k for k in required if k not in ("range","drive")]
    watched=set(required) | ({"encoders","output_filter","range","drive"} if resume else set())
    confirmed={}
    for folder in candidates:
        if folder==run.directory or folder.resolve().parent!=root:
            continue
        try:
            result=_read_record(folder,"result.json")
        except read_error:
            continue
        if (not same_chain(run,result) or result.get("uid")!=run.uid or result.get("id")!=run.node or
                result.get("fixture")!="bare" or not result.get("guided")):
            continue
        if result.get("metrics",{}).get("prerequisite_rejection"):
            continue  # This run was stopped before its first measurement.
        if _unmeasured_filter_archive_failure(run,folder,result,sensor):
            run.metrics.setdefault("unmeasured_prerequisite_attempts",[]).append(
                dict(run_id=folder.name,stage="output_filter",reason=result["message"]))
            continue
        sequence=result.get("steps",[])
        measured=_measured(result,watched)
        incomplete={key:value for key,value in attempts.incomplete_stages(run,folder,result,sensor).items()
                    if key in watched and key not in confirmed}
        if incomplete:
            attempts.remember(run,incomplete)
            measured=[row for row in measured if row["id"] not in incomplete]
        resumed_prefix=(start=="rotor" and result["metrics"].get("resumed_drive")
                        and "encoders" not in {s["id"] for s in sequence})
        partial=bool(result.get("start_stage") and set(required)-{s["id"] for s in sequence} and not resumed_prefix)
        sensor_source=((imported or chain) and result.get("test_stage")=="output_filter" and
                       required==["encoders","output_filter"])
        if ((result.get("test_stage") or result.get("stage")!="sequence") and not sensor_source
                or partial or incomplete or (resume and folder.name!=resume)):
            if not measured:
                continue
            try:
                if sensor is None:
                    sensor=run.sensor_conf()
                _corroborate(run,folder,result,measured,confirmed,sensor)
            except read_error as exc:
                reject(str(exc))
            continue
        try:
            source=_source(run,folder,result,stages=[key for key in required if key not in confirmed])
        except read_error:
            source=None
        if source is None:
            if measured:
                reject("The latest measurement could not verify the firmware, sensor setup and saved profile.")
            continue
        _,verified=source
        if resume and not interrupted_motor_stage(result):
            reject("This motor recording is not a recoverable acquisition from a full calibration.")
        metrics=result["metrics"]
        if not verified or (result["state"]!="completed" and metrics.get("profile_decision")!="Previous profile retained and verified."):
            if measured:
                reject("The latest commissioning attempt did not verify its saved profile after interruption.")
            continue
        sensor_parent=None
        if resumed_prefix:
            try:
                if sensor is None:
                    sensor=run.sensor_conf()
                sequence,metrics,sensor_parent=_resumed_rotor_prefix(run,folder,result,candidates,required,confirmed,sensor)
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
        encoder_parent=None
        if sensor_source and "encoders" not in confirmed and not any(s.get("id")=="encoders" for s in sequence):
            # Single Hysteresis either tested a measured Encoders prerequisite or
            # only read the current configuration. In both cases retain the source
            # of the actual earlier shaft movements for the subsequent Gains check.
            try:
                encoder_run,encoder_conf=_filter_encoder_basis(run,folder,metrics,sensor)
                encoder_parent,parent,row=_latest_input(encoder_run,candidates[candidates.index(folder)+1:],"encoders",encoder_conf)
                link=metrics.get("prerequisite_source",{}).get("stage_sources",{}).get("encoders")
                trial=metrics.get("as5600",{})
                read_only=trial.get("state")=="verified" and not trial.get("probes") and not trial.get("runs")
                if link!=encoder_parent.name and (link or not read_only):
                    raise ValueError("The hysteresis trial does not verify its original encoder measurement.")
                sequence=[row,*sequence]
                metrics={**metrics,"encoder_health":parent["metrics"]["encoder_health"]}
            except read_error as exc:
                reject(f"Encoders prerequisite: {exc}")
        ordered=[s.get("id") for s in sequence if isinstance(s,dict) and s.get("id") in required]
        rows={s["id"]:s for s in sequence if isinstance(s,dict) and "id" in s}
        # Use one comparable commissioning run. A diagnostic or an old green result
        # cannot override an unsuccessful prerequisite in a newer matching run.
        for key in required:
            if key in confirmed:
                continue  # The newer independently accepted receipt supplies this input.
            row=rows.get(key,{})
            if (row.get("state") not in ("completed","verified","retained") or stage_failure(key,metrics)
                    or (key=="controller" and not _controller_proven(run,folder,metrics))):
                reject(f"{STAGES[key][0]} did not pass in the most recent matching commissioning run.")
        if any(key in required for key in ("range","drive")):
            try:
                current_range=confirmed.get("range",(folder,metrics))[1]["drive_range"]
                attempts.check_range(run,current_range["working_pwm"])
            except read_error as exc:
                reject(str(exc))
        if [key for key in ordered if key not in confirmed]!=[key for key in required if key not in confirmed]:
            reject("Earlier stages were not verified in commissioning order.")
        # New calculations consume independently accepted newer measurements;
        # matching a historical numerical value is not an acceptance criterion.
        run.metrics["prerequisite_source"]=dict(run_id=folder.name,stages=original_required,output_sensor_configuration=conf,
            stage_sources={key:confirmed[key][0].name if key in confirmed else folder.name for key in original_required})
        if "drive" in confirmed:
            run.metrics["prerequisite_source"]["model_run_id"]=confirmed["drive"][0].name
        if imported:
            source,run.drive_model,run.drive_periods=imported
            stage_sources=dict(run.metrics["prerequisite_source"]["stage_sources"])
            stage_sources.update({k:source.name for k in ("range","drive") if k in original_required})
            model_evidence=_read_record(source,"result.json")["metrics"].get("prerequisite_source",{}).get("stage_sources",{})
            if "range" in stage_sources and "range" in model_evidence:
                stage_sources["range"]=model_evidence["range"]
            operating=run.metrics.get("model_operating_domain",{})
            if "range" in stage_sources and operating.get("range_run_id"):
                stage_sources["range"]=operating["range_run_id"]
            run.metrics["prerequisite_source"].update(model_run_id=source.name,stage_sources=stage_sources)
        if encoder_parent:
            run.metrics["prerequisite_source"]["stage_sources"]["encoders"]=encoder_parent.name
        if confirmed:
            run.metrics["prerequisite_source"]["confirming_runs"]={k:v[0].name for k,v in confirmed.items()}
        if sensor_parent:
            run.metrics["prerequisite_source"]["stage_sources"]={k:(sensor_parent if k in ("encoders","output_filter")
                                                                  else folder.name) for k in required}
        if start=="drive" and "range" not in run.guide.steps:
            if fresh_range:
                source,run.metrics["drive_range"]=fresh_range
                run.metrics["prerequisite_source"]["stage_sources"]["range"]=source.name
            else:
                run.metrics["drive_range"]=local_evidence.measured_range(folder,result,run.cap)
        if start=="output_filter" and "encoders" not in run.guide.steps:
            run.metrics["encoder_health"]=copy.deepcopy(metrics["encoder_health"])
        if "encoders" in required and not bytes.fromhex(run.active["payload_hex"])[1]:
            evidence=confirmed.get("encoders",(folder,metrics))[1]
            run.metrics["prerequisite_source"]["encoder_moves"]=evidence.get("encoder_health",{}).get("moves",[])
        from calibration_history import record_prerequisite_steps
        record_prerequisite_steps(run)
        return
    if resume:
        reject("The motor recording lacks matching firmware, sensor settings or verified profile.")
    if chain and all(key in confirmed for key in required):
        # A chain can be built one local test at a time. Each receipt above has
        # independently passed its identity, setup, release and quality checks;
        # an unrelated historical full run is neither needed nor permitted.
        sources={key:confirmed[key][0].name for key in required}
        if imported:
            source,run.drive_model,run.drive_periods=imported
            sources.update({key:source.name for key in ("range","drive") if key in original_required})
            domain=run.metrics.get("model_operating_domain",{})
            if "range" in sources and domain.get("range_run_id"):
                sources["range"]=domain["range_run_id"]
        if fresh_range:
            source,run.metrics["drive_range"]=fresh_range
            sources["range"]=source.name
        run.metrics["prerequisite_source"]=dict(run_id=chain,stages=original_required,
            stage_sources=sources,output_sensor_configuration=sensor,
            confirming_runs={key:value[0].name for key,value in confirmed.items()})
        if imported:
            run.metrics["prerequisite_source"]["model_run_id"]=imported[0].name
        elif "drive" in confirmed:
            run.metrics["prerequisite_source"]["model_run_id"]=confirmed["drive"][0].name
        if "encoders" in confirmed:
            health=confirmed["encoders"][1]["encoder_health"]
            if start=="output_filter":
                run.metrics["encoder_health"]=copy.deepcopy(health)
            if not bytes.fromhex(run.active["payload_hex"])[1]:
                run.metrics["prerequisite_source"]["encoder_moves"]=health.get("moves",[])
        from calibration_history import record_prerequisite_steps
        record_prerequisite_steps(run)
        return
    missing=[key for key in required if key not in confirmed]
    first=STAGES[(missing or required or original_required)[0]][0]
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
