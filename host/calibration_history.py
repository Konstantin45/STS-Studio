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


def record_prerequisite_steps(run):
    """Copy display evidence only after the service verified the exact prerequisite chain."""
    from wizard_evidence import attach
    source = run.metrics.get("prerequisite_source") or {}
    rows = []
    for key in source.get("stages", []):
        origin = source.get("stage_sources", {}).get(key) or source.get("run_id")
        # The accepted chain points to these local archives. Never pick the latest
        # green stage independently of the service's compatibility decision.
        if not isinstance(origin, str) or len(origin) != 32 or any(c not in "0123456789abcdef" for c in origin):
            continue
        try:
            result = json.loads((run.directory.parent/origin/"result.json").read_bytes())
            if result.get("uid") != run.uid or result.get("id") != run.node or result.get("run_id") != origin:
                continue
            step = next((s for s in result.get("steps", []) if s.get("id") == key), None)
            if not step or step.get("state") not in ("completed", "verified", "retained"):
                continue
            row = attach([step], result.get("metrics", {}), archived=True, expand_legacy=False)[0]
            row.update(source_run=origin, reused=True)
            rows.append(row)
        except (OSError, ValueError, TypeError, KeyError, IndexError, ArithmeticError):
            # A missing display report must not invent a pass or alter the measured plan.
            continue
    run.metrics["prerequisite_steps"] = rows


def reused_steps(metrics):
    """Return attributed, qualified display rows; they are never executable stages."""
    source = (metrics or {}).get("prerequisite_source") or {}
    rows = []
    for row in (metrics or {}).get("prerequisite_steps", []):
        key = row.get("id")
        origin = source.get("stage_sources", {}).get(key) or source.get("run_id")
        if (key in source.get("stages", []) and row.get("source_run") == origin
                and row.get("reused") is True and row.get("state") in ("completed", "verified", "retained")):
            rows.append(dict(row))
    return rows
