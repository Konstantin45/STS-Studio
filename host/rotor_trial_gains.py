"""Select an electrically quieter, previously measured controller for temporary rotor acquisition."""
import csv
import hashlib
import itertools
import json
import math
import statistics
import zlib

import device
import profile_transactions as profiles
from calibration.controller import GAIN_NAMES
from drive_resume import GEOMETRY, RUN_ID


# These released builds share the board-1 nested-loop gain units and motor estimator.
# 0.3.1 adds the scoped outer-bias bypass. Its actual endpoints must still qualify.
BUILDS={"4be2e7be815c6a2e46e08d3dae063287":"0.3.0","8d65da0a03e27f9ece3dfffab7c33612":"0.3.1"}


def record_identity(run):
    """Optional read-only provenance for future cross-run gain comparisons."""
    from calibration_workflow import _save
    dev=getattr(run.session,"devices",{}).get(run.node,{})
    if dev.get("max_profile_schema")!=3 or run.stage not in ("sequence","rotor"):
        return
    try:
        raw=device.read_registers(run.session.serial,run.node,0xa6,32)
    except (OSError,ValueError):
        return
    if len(raw)==32 and raw[:4]==b"SF\1\0" and dev.get("uid")==run.uid:
        identity={k:dev.get(k) for k in ("id","uid","board","motor","output","timed","clock")}
        identity.update(build_id=raw[16:].hex(),run_id=run.id,source="device preflight")
        _save(run.directory/"controller-identity.json",identity)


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


def _compare(folder,metrics,comparison,center,cap):
    accepted=metrics["accepted_return_recordings"]
    labels={}
    for index,condition in enumerate(("active","candidate","candidate","active")):
        label=f"compare-controller-{index+1}-{condition}"
        recording=accepted[label]
        if recording!=label and not any(recording==f"{label}-attempt-{i}" for i in (2,3)):
            raise ValueError("Unexpected matched recording identity.")
        for leg,side in ((2,"above"),(4,"below")):
            if index>=2:
                side="below" if side=="above" else "above"
            rep=0 if index<2 else 1
            labels[f"{recording}-{leg}"]=(condition,rep,side)
    measurements={}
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
    if len(measurements)!=8:
        raise ValueError("Two repeats in both directions on both profiles are required.")
    output={}
    for rep in (0,1):
        for side in ("above","below"):
            active=measurements["active",rep,side][0]
            candidate=measurements["candidate",rep,side][0]
            if candidate>=active:
                raise ValueError("Candidate RMS PWM did not decrease on every matched return.")
            output[f"{side}_{rep+1}"]={"active":active,"candidate":candidate}
    tail={c:statistics.median(data[1] for (name,_,_),data in measurements.items() if name==c)
          for c in ("active","candidate")}
    if tail["candidate"]>=tail["active"]:
        raise ValueError("No quieter settled PWM in the recorded candidate.")
    return output,tail


def _evaluate(run,folder,original,current=False):
    generation=run.active["generation"]
    if not RUN_ID.fullmatch(folder.name):
        return None
    source_version=identity(folder,run)
    result=(dict(state="running",run_id=run.id,id=run.node,uid=run.uid,fixture=run.fixture,stage=run.stage,metrics=run.metrics)
            if current else read_json(folder,"result.json"))
    experiment=read_json(folder,"experiment.json")
    if (result["run_id"]!=folder.name or result["state"]!=("running" if current else "completed") or
            any((v["id"],v["uid"],v["stage"],v["fixture"])!=(run.node,run.uid,"sequence","bare") for v in (result,experiment))
            or any(experiment[k]!=v for k,v in GEOMETRY.items()) or experiment["pwm_ceiling"]!=run.cap):
        return None
    for name in ("active-before.json","active-after.json"):
        state=read_json(folder,name)
        if ([state[k] for k in ("id","uid","generation","schema","crc32","payload_hex")]!=
                [run.node,run.uid,generation,original[0],zlib.crc32(original),original.hex()]):
            return None
    metrics=result["metrics"]
    release=metrics["device_readback"]
    if [release[k] for k in ("torque","lock","alarm","generation")]!=[0,1,0,generation]:
        return None
    checkpoint=read_json(folder,"controller-comparison.json")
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
    rms,tail=_compare(folder,metrics,checkpoint["comparisons"],experiment["center"],run.cap)
    return dict(gains=list(proposed[2:5]),source_run=folder.name,source_firmware=source_version,
                source_uid=run.uid,source_generation=generation,original_sha256=hashlib.sha256(original).hexdigest(),
                controller_worst_discrete_pole=tune["worst_discrete_pole"],qualified_pwm=tune["qualified_pwm"],
                matched_return_pwm_rms=rms,median_settled_pwm_rms=tail,scope="Temporary rotor measurement only",
                evidence="Verified lower drive on four paired returns. Motor settling and map transfer require new device evidence.")


def select(run,original):
    if (run.fixture!="bare" or original.hex()!=run.active.get("payload_hex") or run.uid!=run.active.get("uid") or
            not original[1] or not original[7]&1):
        return None
    unavailable=(OSError,ValueError,KeyError,TypeError,IndexError,ArithmeticError)
    try:
        if identity(run.directory,run)!="0.3.1":
            return None
        if (run.directory/"controller-comparison.json").exists():
            candidate=_evaluate(run,run.directory,original,current=True)
            return dict(candidate,current_firmware="0.3.1") if candidate else None
        matches=[]
        root=run.directory.resolve().parent
        for folder in root.iterdir():
            if folder==run.directory.resolve() or not RUN_ID.fullmatch(folder.name) or folder.resolve().parent!=root:
                continue
            try:
                entry=_evaluate(run,folder,original)
            except unavailable:
                continue
            if entry:
                matches.append(entry)
        if len(matches)==1:
            return dict(matches[0],current_firmware="0.3.1")
    except unavailable:
        pass
    return None
