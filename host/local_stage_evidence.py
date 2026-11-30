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


def verify_setup(folder,result,node,profile,basis,sensor):
    metrics=result["metrics"]
    if (result.get("run_id")!=folder.name or result.get("uid")!=profile["uid"] or result.get("id")!=node
            or result.get("fixture")!="bare" or result.get("guided") is not True
            or result.get("state") not in ("completed","failed","rejected","stopped")
            or not basis or metrics.get("commissioning_basis")!=basis):
        raise ValueError("The recording does not verify this servo, firmware and configuration.")
    fields=("uid","generation","crc32","payload_hex")
    readback=metrics.get("device_readback",{})
    if (readback.get("purpose") not in (None,"final","after_interruption")
            or [readback.get(k) for k in ("torque","lock","alarm","generation")]!=[0,1,0,profile["generation"]]
            or zlib.crc32(bytes.fromhex(profile["payload_hex"]))!=profile["crc32"]
            or any(any(stored.get(k)!=profile[k] for k in fields)
                   for stored in (read(folder,"active-before.json"),read(folder,"active-after.json")))):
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

