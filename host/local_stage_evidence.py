"""Verified measurements used when the operator runs one calibration test."""
import json
import zlib

import drive_range


def read(folder, name):
    path=(folder/name).resolve(strict=True)
    if path.parent!=folder.resolve():
        raise ValueError("Calibration evidence lies outside the original run.")
    return json.loads(path.read_bytes())


def sensor_configuration(metrics):
    return metrics.get("as5600",{}).get("active_conf",
        metrics.get("encoder_health",{}).get("sensors",{}).get("output",{}).get("conf",
        metrics.get("selected_stage_sensor_conf")))


def _direct_profile_chain(folder,result,before,after,stages):
    """Only direct-PWM measurements survive later, receipted profile commits."""
    from calibration_step_control import _profile_chain
    if not stages or set(stages)-{"encoders","range","drive"}:
        return False
    metrics=result["metrics"]
    if not _profile_chain(folder,metrics,before,after,result):
        return False
    sensor=read(folder,"sensor-profile.json") if (folder/"sensor-profile.json").is_file() else before
    for stage in stages:
        # Encoders precede a filter change; range and plant must have been
        # measured under the selected sensor setting, after that commit.
        condition=before if stage=="encoders" else sensor
        records=metrics.get("measurement_profiles",{}).get(stage,[])
        if not records or any(r.get("drive_path")!="A5 direct PWM with released starts"
                or r.get("restored") is not True or type(r.get("leases")) is not int or r["leases"]<=0
                or (r.get("generation"),r.get("base_crc32"),r.get("crc32"))!=
                   (condition["generation"],condition["crc32"],condition["crc32"])
                for r in records):
            return False
    return True


def verify_setup(folder,result,node,profile,basis,sensor,*,chain_stages=(),run=None):
    if run is not None:
        from calibration_profile_chain import measurement_run
        from calibration_step_control import same_chain
        if not same_chain(run,result):
            raise ValueError("The measurement belongs to another calibration chain.")
        profile=measurement_run(run,folder,result,chain_stages,sensor=sensor).active
    metrics=result["metrics"]
    if (result.get("run_id")!=folder.name or result.get("uid")!=profile["uid"] or result.get("id")!=node
            or result.get("fixture")!="bare" or result.get("guided") is not True
            or result.get("state") not in ("completed","failed","rejected","stopped")
            or not basis or metrics.get("commissioning_basis")!=basis):
        raise ValueError("The recording does not verify this servo, firmware and configuration.")
    fields=("uid","generation","crc32","payload_hex")
    readback=metrics.get("device_readback",{})
    before,after=(read(folder,name) for name in ("active-before.json","active-after.json"))
    same_before=all(before.get(k)==profile[k] for k in fields)
    chained=False
    if not same_before and run is not None and chain_stages:
        from calibration_step_control import _input_chain,_profile_chain
        direct=set(chain_stages)&{"encoders","range","drive"}
        chained=bool(_input_chain(run) and _profile_chain(folder,metrics,before,after,result)
                     and (not direct or _direct_profile_chain(folder,result,before,after,direct)))
    if (readback.get("purpose") not in (None,"final","after_interruption")
            or [readback.get(k) for k in ("torque","lock","alarm","generation")]!=[0,1,0,profile["generation"]]
            or zlib.crc32(bytes.fromhex(profile["payload_hex"]))!=profile["crc32"]
            or any(after.get(k)!=profile[k] for k in fields)
            or (not same_before and not chained and not _direct_profile_chain(folder,result,before,after,chain_stages))):
        raise ValueError("The recording does not verify release and the same saved profile.")
    if type(sensor) is not int or sensor!=sensor_configuration(metrics):
        raise ValueError("The recording does not verify the current output sensor settings.")


def measured_range(folder,result,cap):
    recorded=read(folder,"drive-range.json")
    levels=recorded["levels"]
    if (recorded!=result["metrics"].get("drive_range") or recorded["state"]!="qualified"
            or recorded.get("start_method")!="released_direct_pwm_v1"
            or len(levels)<6 or any(type(v) is not int for v in levels)
            or sorted(set(levels))!=levels or not 0<levels[0]<levels[-1]==min(cap,60)
            or recorded["working_pwm"]!=[levels[0],levels[-1]] or recorded["pwm_ceiling"]!=levels[-1]
            or drive_range.required_plateau_room(recorded) is None):
        raise ValueError("The original signed PWM probes, working interval or travel evidence are incomplete.")
    for level,repeats in ((levels[0],4),(levels[-1],2)):
        passed=[p for p in recorded["probes"] if p["level"]==level]
        expected={(sign,i+1) for sign in (-1,1) for i in range(repeats)}
        if (len(passed)!=len(expected) or any(p.get("working") is not True for p in passed)
                or {(p["physical_sign"],p["repeat"]) for p in passed}!=expected):
            raise ValueError("The recorded PWM limits lack their independent starts in both directions.")
    # Capture geometry belongs to the new test, not the source's travel permission.
    return {k:v for k,v in recorded.items() if k!="capture_window"}

