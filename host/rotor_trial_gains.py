"""Select an electrically quieter, previously measured controller for temporary rotor acquisition."""
import csv
import hashlib
import itertools
import json
import math
import statistics
import zlib
from datetime import datetime,timezone

import device
import profile_transactions as profiles
from calibration.controller import GAIN_NAMES
from drive_resume import GEOMETRY, RUN_ID


# These released builds share the board-1 nested-loop gain units and motor estimator.
# 0.3.1 adds the scoped outer-bias bypass. Its actual endpoints must still qualify.
BUILDS={"4be2e7be815c6a2e46e08d3dae063287":"0.3.0","8d65da0a03e27f9ece3dfffab7c33612":"0.3.1",
        "2d4a320c2256c15bc6928c08b90216fa":"0.3.2","ead7cff6a4358df6a3994c6085600332":"0.3.3",
        "9b1ee643a52a22ffa1be4281d36d67a4":"0.3.4","cab22bceb3c260b8e5d4934c8c343fee":"0.3.5",
        "609d73f00d537925420393dfbfb55a18":"0.4.0"}
TIMED_SAMPLE_BUILDS = ("0.3.2", "0.3.3", "0.3.4", "0.3.5", "0.4.0")
# 0.3.3 reloads the A5 speed/acceleration cache. 0.3.5 also bypasses
# the native minimum speed during A5 MOVE, changing the matched trajectory.
TRAJECTORY_FAMILY = {"0.3.3":1,"0.3.4":1,"0.3.5":2,"0.4.0":2}


class MotorEvidenceRejected(ValueError):
    """A scored motor acquisition cannot establish an internally consistent sample."""


class EffortNotReduced(ValueError):
    """A valid paired measurement ruled out this gain triple for temporary acquisition."""
    def __init__(self,gains,firmware,reason):
        super().__init__(reason)
        self.gains=tuple(gains)
        self.firmware=firmware


def _check_motor_samples(rows,label,previous):
    for index,row in enumerate(rows,1):
        try:
            timestamp=int(row["motor_tick"])
            unwrapped=int(row["rotor"])
            phase=int(row["motor_raw"])
        except (KeyError,TypeError,ValueError) as exc:
            raise MotorEvidenceRejected(f"{label} sample {index} lacks a motor timestamp or angle.") from exc
        if not 0<=timestamp<=device.MASK or not -(1<<31)<=unwrapped<(1<<31) or phase!=unwrapped%16384:
            raise MotorEvidenceRejected(f"{label} sample {index} has inconsistent motor data: "
                                       f"tick {timestamp}, unwrapped phase {unwrapped%16384}, raw phase {phase}.")
        if previous:
            dt=(timestamp-previous[0]) & device.MASK
            if dt>=1<<31 or (dt==0 and unwrapped!=previous[1]):
                raise MotorEvidenceRejected(f"{label} sample {index} has a reversed motor clock or distinct positions at one motor timestamp.")
        previous=timestamp,unwrapped
    return previous


def record_identity(run):
    """Optional read-only provenance for future cross-run gain comparisons."""
    from calibration_workflow import _save
    dev=getattr(run.session,"devices",{}).get(run.node,{})
    if (dev.get("max_profile_schema") or 0)<3 or (run.stage not in ("sequence","controller","rotor") and
                                                   not (getattr(run,"guide",None) and run.fixture=="bare")):
        return
    try:
        raw=device.read_registers(run.session.serial,run.node,0xa6,32)
    except (OSError,ValueError):
        return
    if len(raw)==32 and raw[:4]==b"SF\1\0" and dev.get("uid")==run.uid:
        identity={k:dev.get(k) for k in ("id","uid","board","motor","output","timed","clock")}
        identity.update(build_id=raw[16:].hex(),run_id=run.id,source="device preflight")
        run.metrics["rotor_firmware_identity"]=identity
        _save(run.directory/"controller-identity.json",identity,retry=False)


def read_json(folder,name):
    path=(folder/name).resolve(strict=True)
    if path.parent!=folder.resolve():
        raise ValueError("Calibration evidence outside the selected run.")
    return json.loads(path.read_bytes())


def identity(folder,run):
    item=read_json(folder,"controller-identity.json")
    if (item["run_id"]!=folder.name or item["id"]!=run.node or item["uid"]!=run.uid or
            [item[k] for k in ("board","motor","output","timed","clock")]!=[1,1,2,2,6_000_000]):
        raise ValueError("The recorded board, firmware, encoder pair or sample clock differs.")
    return BUILDS[item["build_id"]]


def _compare(folder,metrics,comparison,center,cap,require_motor_evidence):
    count=len(comparison.get('active',[]))
    if count not in (2,4) or len(comparison.get('candidate',[]))!=count:
        raise ValueError('The controller receipt needs one or two complete ABBA batches.')
    accepted=metrics["accepted_return_recordings"]
    labels={}
    for index,condition in enumerate(("active","candidate","candidate","active")*(count//2)):
        within=index%4
        label=f"compare-controller-{within+1}-{condition}"+('-repeat' if index>=4 else '')
        recording=accepted[label]
        if recording!=label and not any(recording==f"{label}-attempt-{i}" for i in (2,3)):
            raise ValueError("Unexpected matched recording identity.")
        for leg,side in ((2,"above"),(4,"below")):
            if within>=2:
                side="below" if side=="above" else "above"
            rep=index//4*2+(0 if within<2 else 1)
            labels[f"{recording}-{leg}"]=(condition,rep,side)
    measurements={}
    verified_rows=0
    prior_motor=None
    path=(folder/"samples.csv").resolve(strict=True)
    if path.parent!=folder.resolve():
        raise ValueError("Matched readings outside the run.")
    with path.open(newline="",encoding="utf8") as stream:
        for name,group in itertools.groupby(csv.DictReader(stream),key=lambda r:r["stage"]):
            if name not in labels:
                continue
            group=list(group)
            condition,rep,side=key=labels[name]
            if key in measurements or len(group)<4 or any(int(r["goal"])!=center for r in group):
                raise ValueError("Duplicate, short or mismatched controller return.")
            if (int(group[0]["native"])-center)*(1 if side=="above" else -1)<=0:
                raise ValueError("The recorded approach is on the wrong side of the target.")
            # Motion.move archives its initial snapshot before sending MOVE. Run.returns
            # scores the following samples through the end of the timed settling window.
            rows=group[1:]
            if require_motor_evidence:
                prior_motor=_check_motor_samples(rows,name,prior_motor)
                verified_rows+=len(rows)
            ticks=[int(r["tick"]) for r in rows]
            dts=[((b-a)&device.MASK)/device.TICK_HZ for a,b in zip(ticks,ticks[1:])]
            if any(not 0<dt<=.030 for dt in dts) or sum(dts)<.2:
                raise ValueError("Incomplete device-time return.")
            pwm=[int(r["applied_pwm"]) for r in rows]
            rms=math.sqrt(sum(dt*(a*a+b*b)/2 for a,b,dt in zip(pwm,pwm[1:],dts))/sum(dts))
            entry=comparison[condition][rep][side]
            if (not math.isclose(rms,entry["rms_pwm"],abs_tol=1e-6) or max(map(abs,pwm))!=entry["peak_pwm"]
                    or entry["peak_pwm"]>cap):
                raise ValueError("The archived PWM comparison does not match the physical recording.")
            tail=[u for t,u in zip(ticks,pwm) if ((ticks[-1]-t)&device.MASK)<=device.TICK_HZ//5]
            measurements[key]=(rms,math.sqrt(statistics.mean(u*u for u in tail)))
    if len(measurements)!=count*4:
        raise ValueError("Every repeat in both directions on both profiles is required.")
    output={}
    for rep in range(count):
        for side in ("above","below"):
            active=measurements["active",rep,side][0]
            candidate=measurements["candidate",rep,side][0]
            output[f"{side}_{rep+1}"]={"active":active,"candidate":candidate}
    tail={c:statistics.median(data[1] for (name,_,_),data in measurements.items() if name==c)
          for c in ("active","candidate")}
    return output,tail,verified_rows


def _controller_finished_before_failure(result):
    """Recover only a finished comparison from an interrupted guided sequence."""
    phase=result.get("final_phase")
    outcome=result.get("state")
    if (result.get("guided") is not True or result.get("stage")!="sequence" or
            outcome not in ("failed","rejected","stopped") or phase not in ("rotor","output_map","returns","verify") or
            result.get("current_stage")!=phase):
        return False
    # Only interrupted_readback emits this decision after reading the original
    # profile again. The active-after file alone could belong to the checkpoint.
    if (result["metrics"].get("profile_decision")!="Previous profile retained and verified." or
            "cleanup requires reconnection" in result.get("message","")):
        return False
    rows=result.get("steps",[])
    ids=[row["id"] for row in rows]
    if len(set(ids))!=len(ids) or "controller" not in ids or phase not in ids:
        return False
    controller,interrupted=ids.index("controller"),ids.index(phase)
    return (controller<interrupted and rows[controller]["state"]=="retained" and
            rows[interrupted]["state"]==outcome)


def _evaluate(run,folder,original,target_version,current=False):
    generation=run.active["generation"]
    if not RUN_ID.fullmatch(folder.name):
        return None
    source_version=identity(folder,run)
    if TRAJECTORY_FAMILY.get(source_version,0)!=TRAJECTORY_FAMILY.get(target_version,0):
        return None
    if target_version=="0.3.1" and source_version=="0.3.2":
        return None
    same_timed_build=target_version==source_version and source_version in TIMED_SAMPLE_BUILDS
    result=(dict(state="running",run_id=run.id,id=run.node,uid=run.uid,fixture=run.fixture,stage=run.stage,metrics=run.metrics)
            if current else read_json(folder,"result.json"))
    experiment=read_json(folder,"experiment.json")
    source_stage="sequence"
    if (not current and same_timed_build and result.get("test_stage")=="controller"
            and result.get("stage")=="controller" and result.get("guided") is True):
        source_stage="controller"
    finished=result["state"]==("running" if current else "completed")
    if not finished and not current and same_timed_build:
        finished=_controller_finished_before_failure(result)
    if (result["run_id"]!=folder.name or not finished or
            any((v["id"],v["uid"],v["stage"],v["fixture"])!=(run.node,run.uid,source_stage,"bare") for v in (result,experiment))
            or any(experiment[k]!=v for k,v in GEOMETRY.items()) or experiment["pwm_ceiling"]!=run.cap):
        return None
    for name in ("active-before.json","active-after.json"):
        state=read_json(folder,name)
        if ([state[k] for k in ("id","uid","generation","schema","crc32","payload_hex")]!=
                [run.node,run.uid,generation,original[0],zlib.crc32(original),original.hex()]):
            return None
    metrics=result["metrics"]
    release=metrics["checkpoint_readback" if current else "device_readback"]
    if [release[k] for k in ("torque","lock","alarm","generation")]!=[0,1,0,generation]:
        return None
    checkpoint=read_json(folder,"controller-comparison.json")
    if len(checkpoint.get('comparisons',{}).get('active',[]))==4:
        from controller_tracking import complete_comparison_batches
        if not complete_comparison_batches(checkpoint):
            return None
    if (checkpoint["base"]!=original.hex() or checkpoint["stored"]!=original.hex() or
            checkpoint["accepted"] is not False or checkpoint["base_generation"]!=generation or checkpoint["generation"]!=generation):
        return None
    summary=metrics["commissioning"]["controller"]
    if any(summary.get(k)!=checkpoint[k] for k in ("base_generation","generation","accepted","reason")):
        return None
    proposed=bytes.fromhex(checkpoint["proposed"])
    profiles.validate(proposed)
    if proposed[:2]!=original[:2] or proposed[5:]!=original[5:] or proposed==original:
        return None
    model=metrics["motor_model"]
    tune=read_json(folder,"controller-tuning.json")
    if (model["qualified_for_control"] is not True or model["stable"] is not True or
            not 0<tune["worst_discrete_pole"]<1 or len(tune["validation_bands"])!=3 or
            not all(b["improves_baseline"] is True and 0<=b["relative_rmse"]<1 for b in tune["validation_bands"])
            or any(list(payload[2:5])!=[tune[key][k] for k in GAIN_NAMES]
                   for payload,key in ((original,"baseline_gains"),(proposed,"candidate_gains")))):
        return None
    if current and run.stream is not None:
        run.stream.flush()
    rms,tail,verified_rows=_compare(folder,metrics,checkpoint["comparisons"],experiment.get("post_drive_window",experiment)["center"],run.cap,
                                    target_version in TIMED_SAMPLE_BUILDS)
    if any(pair["candidate"]>=pair["active"] for pair in rms.values()):
        raise EffortNotReduced(proposed[2:5],source_version,"Candidate RMS PWM did not decrease on every matched return.")
    if tail["candidate"]>=tail["active"]:
        raise EffortNotReduced(proposed[2:5],source_version,"No quieter settled PWM in the recorded candidate.")
    return dict(gains=list(proposed[2:5]),source_run=folder.name,source_firmware=source_version,
                source_uid=run.uid,source_generation=generation,original_sha256=hashlib.sha256(original).hexdigest(),
                controller_worst_discrete_pole=tune["worst_discrete_pole"],qualified_pwm=tune["qualified_pwm"],
                matched_return_pwm_rms=rms,median_settled_pwm_rms=tail,checked_motor_samples=verified_rows,
                scope="Temporary rotor measurement only",
                evidence="Verified lower drive on four paired returns. Motor settling and map transfer require new device evidence.")


def select(run,original):
    metrics=getattr(run,"metrics",{})
    metrics.pop("rotor_trial_evidence_rejection",None)
    if (run.fixture!="bare" or original.hex()!=run.active.get("payload_hex") or run.uid!=run.active.get("uid") or
            not original[1] or not original[7]&1):
        return None
    unavailable=(OSError,ValueError,KeyError,TypeError,IndexError,ArithmeticError)
    try:
        target_version=identity(run.directory,run)
        if target_version!="0.3.1" and target_version not in TIMED_SAMPLE_BUILDS:
            return None
        excluded=None
        if (run.directory/"controller-comparison.json").exists():
            try:
                candidate=_evaluate(run,run.directory,original,target_version,current=True)
                return dict(candidate,current_firmware=target_version) if candidate else None
            except EffortNotReduced as exc:
                excluded=exc.gains
                rejection=f"Current gains {list(excluded)}: {exc}"
        matches=[]
        rejected=[]
        negative={}
        root=run.directory.resolve().parent
        for folder in root.iterdir():
            if folder==run.directory.resolve() or not RUN_ID.fullmatch(folder.name) or folder.resolve().parent!=root:
                continue
            try:
                measured_at=(folder/"controller-comparison.json").stat().st_mtime_ns
                entry=_evaluate(run,folder,original,target_version)
            except EffortNotReduced as exc:
                key=(exc.firmware,exc.gains)
                negative[key]=max(measured_at,negative.get(key,0))
                rejected.append(f"{folder.name}: {exc}")
                continue
            except MotorEvidenceRejected as exc:
                rejected.append(f"{folder.name}: {exc}")
                continue
            except unavailable:
                continue
            if entry and tuple(entry["gains"])!=excluded:
                matches.append((measured_at,entry))
        # A later measured loss vetoes older evidence for those same gains
        # on that build. Prefer an exact firmware match over legacy evidence.
        matches=[(stamp,entry) for stamp,entry in matches
                 if stamp>negative.get((entry["source_firmware"],tuple(entry["gains"])), -1)
                 and (entry["source_firmware"]==target_version or (target_version,tuple(entry["gains"])) not in negative)]
        same_build=[(stamp,entry) for stamp,entry in matches if entry["source_firmware"]==target_version]
        if same_build:
            latest=max(stamp for stamp,_ in same_build)
            matches=[item for item in same_build if item[0]==latest]
        if len(matches)==1:
            stamp,entry=matches[0]
            time=datetime.fromtimestamp(stamp/1_000_000_000,timezone.utc).isoformat(timespec="milliseconds")
            accepted=dict(entry,current_firmware=target_version,source_comparison_time=time)
            if excluded is not None:
                accepted["current_candidate_rejection"]=rejection
            return accepted
        if excluded is not None:
            rejected.insert(0,rejection)
        if rejected and not matches:
            metrics["rotor_trial_evidence_rejection"]=" ".join(rejected)
        if len(matches)>1:
            metrics["rotor_trial_evidence_rejection"]="No unique latest comparable controller measurement."
    except MotorEvidenceRejected as exc:
        metrics["rotor_trial_evidence_rejection"]=str(exc)
    except unavailable:
        pass
    return None
