"""Carry accepted stage receipts across verified commits in the same wizard chain."""
import copy
import zlib

import local_stage_evidence as evidence
import profile_transactions as profiles


FIELDS=("uid","generation","crc32","payload_hex")
DIRECT={"encoders","range","drive"}


def identity(profile):
    return tuple(profile[key] for key in FIELDS)


def _condition(payload,stage):
    """The installed part qualified by a stage; later independent parts may change."""
    data=profiles.convert(payload,4)
    if stage in DIRECT:
        return None  # These captures must separately prove that they bypassed control.
    if stage=="output_filter":
        return data[269]
    if stage=="controller":
        return data[1:6],data[7]&(1|8|128),data[264:266],data[400:424]
    if stage=="rotor":
        return data[6],data[8:264]
    if stage=="output_map":
        return (data[7]&4,data[272:400]) if data[7]&4 else (0,)
    if stage in profiles.PRECISION_FEATURES:
        bit,names=profiles.PRECISION_FEATURES[stage]
        values=dict(zip(profiles.MODEL_FIELDS,profiles.OBSERVER_MODEL.unpack_from(data,profiles.MODEL_SIZE)))
        return (bit,*(values[name] for name in names)) if data[7]&bit else (0,)
    return data


def _released(result,after):
    readback=result.get("metrics",{}).get("device_readback",{})
    payload=bytes.fromhex(after["payload_hex"])
    profiles.validate(payload)
    return (zlib.crc32(payload)==after["crc32"]
            and readback.get("purpose") in (None,"final","after_interruption")
            and [readback.get(key) for key in ("torque","lock","alarm","generation")]==[0,1,0,after["generation"]])


def _edges(run,sensor):
    from calibration_step_control import _profile_chain,same_chain,RUN_ID
    from guided_calibration import stage_failure
    root=run.directory.parent.resolve()
    for path in root.glob("*/result.json"):
        folder=path.parent
        if folder==run.directory or folder.resolve().parent!=root or not RUN_ID.fullmatch(folder.name):
            continue
        try:
            result=evidence.read(folder,"result.json")
            metrics=result.get("metrics",{})
            if (not same_chain(run,result) or result.get("run_id")!=folder.name
                    or result.get("uid")!=run.uid or result.get("id")!=run.node
                    or result.get("guided") is not True or result.get("fixture")!="bare"
                    or result.get("state") not in ("completed","rejected","failed","stopped")
                    or metrics.get("commissioning_basis")!=run.metrics.get("commissioning_basis")
                    or evidence.sensor_configuration(metrics)!=sensor
                    or (folder/"sensor-profile.json").exists()):
                continue
            before,after=(evidence.read(folder,name) for name in ("active-before.json","active-after.json"))
            if (before.get("uid")!=run.uid or after.get("uid")!=run.uid
                    or after["generation"]<=before["generation"] or not _released(result,after)
                    or not _profile_chain(folder,metrics,before,after,result)):
                continue
            rows={row.get("id"):row for row in result.get("steps",[])}
            committed=["output_map" if key=="output" else key for key,value in metrics.get("commissioning",{}).items()
                       if value.get("accepted") is True]
            if not committed or any(rows.get(key,{}).get("state") not in ("completed","verified","retained")
                                    or stage_failure(key,metrics) for key in committed):
                continue
            yield identity(before),identity(after),folder.name
        except (OSError,ValueError,KeyError,TypeError):
            continue


def measurement_run(run,folder,result,stages,*,sensor=None):
    """Use the historical profile only after proving its path to the current one.

    This does not accept a measurement or replay it. Callers still verify the
    stage's quality, sensor configuration, final release and immutable data.
    """
    from calibration_step_control import _input_chain,same_chain
    if not same_chain(run,result):
        raise ValueError("The measurement belongs to another calibration chain.")
    after=evidence.read(folder,"active-after.json")
    if identity(after)==identity(run.active):
        return run
    if (not _input_chain(run) or not same_chain(run,result) or not stages
            or after.get("uid")!=run.uid or after["generation"]>=run.active["generation"]
            or not _released(result,after)):
        raise ValueError("The earlier profile has no verified path within this calibration chain.")
    observed=evidence.sensor_configuration(result.get("metrics",{}))
    if sensor is None:
        sensor=run.metrics.get("selected_stage_sensor_conf")
        if sensor is None:
            sensor=run.sensor_conf()
    if type(sensor) is not int or sensor!=observed:
        raise ValueError("The earlier measurement used different output sensor settings.")
    before=evidence.read(folder,"active-before.json")
    direct=set(stages)&DIRECT
    if direct and not evidence._direct_profile_chain(folder,result,before,after,direct):
        raise ValueError("The earlier encoder or motor capture does not prove its direct-PWM measurement condition.")
    old,new=(bytes.fromhex(profile["payload_hex"]) for profile in (after,run.active))
    if any(_condition(old,key)!=_condition(new,key) for key in set(stages)-{"preflight","verify"}):
        raise ValueError("The settings qualified by the earlier stage changed; use its latest qualified measurement.")
    target=identity(run.active)
    reached={identity(after):[]}
    for start,end,source in sorted(_edges(run,sensor),key=lambda edge:edge[0][1]):
        if start in reached:
            reached.setdefault(end,[*reached[start],source])
    if target not in reached:
        raise ValueError("The earlier profile is not connected to the current profile by verified commits in this chain.")
    prior=copy.copy(run)
    prior.active=dict(run.active,**{key:after[key] for key in FIELDS})
    run.metrics.setdefault("prerequisite_profile_commits",{})[folder.name]=reached[target]
    return prior
