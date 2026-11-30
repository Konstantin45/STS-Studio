"""Small, read-only provenance fields for displaying earlier calibration results."""
import json
import zlib


def context(metrics, uid, profile=None):
    """Only publish fields actually observed on this unit. No field authorizes motion."""
    metrics = metrics if isinstance(metrics, dict) else {}
    basis = metrics.get("commissioning_basis") or {}
    result = {key: basis[key] for key in ("build", "sensors", "native_settings") if basis.get(key)}
    sensor = metrics.get("as5600") or {}
    if type(sensor.get("active_conf")) is int:
        result["sensor_conf"] = sensor["active_conf"]
    measured = metrics.get("drive_range") or {}
    if measured.get("state") == "qualified" and measured.get("working_pwm"):
        result["working_pwm"] = measured["working_pwm"]
    if not isinstance(profile, dict) or profile.get("uid") != uid:
        return result
    try:
        payload = bytes.fromhex(profile["payload_hex"])
    except (KeyError, TypeError, ValueError):
        return result
    if len(payload) >= 264 and zlib.crc32(payload) == profile.get("crc32"):
        result.update(profile=profile["crc32"], mode=payload[1], gains=payload[2:5].hex(),
                      pwm_ceiling=payload[5], rotor=zlib.crc32(payload[6:7]+payload[8:264]) if payload[6] else 0)
    return result


def archived_context(directory, result):
    for name in ("active-after.json", "active-before.json"):
        try:
            profile = json.loads((directory/name).read_bytes())
        except (OSError, ValueError):
            continue
        return context(result.get("metrics"), result.get("uid"), profile)
    return context(result.get("metrics"), result.get("uid"))


def reuse_record(metrics):
    source = (metrics or {}).get("prerequisite_source") or {}
    return {key: source[key] for key in ("run_id", "stages", "stage_sources", "confirming_runs") if source.get(key)}
