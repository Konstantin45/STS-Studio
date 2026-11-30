"""Small, read-only provenance fields for displaying earlier calibration results."""
import json
import zlib
import calibration_attempts as attempts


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
    return {key: source[key] for key in ("run_id", "stages", "stage_sources", "confirming_runs", "history_sources") if source.get(key)}


def record_prerequisite_steps(run):
    """Copy display evidence only after the service verified the exact prerequisite chain."""
    from wizard_evidence import attach
    from calibration_step_control import same_chain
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
            if not same_chain(run,result) or result.get("uid") != run.uid or result.get("id") != run.node or result.get("run_id") != origin:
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
    # Display the other measured stages as well as the inputs this particular
    # local test consumes. Each source is checked against the current servo;
    # a newer measured failure blocks fallback to an older green result.
    from calibration_step_control import _source, _unmeasured_filter_archive_failure
    from guided_calibration import stage_failure
    source = run.metrics.setdefault("prerequisite_source", dict(source))
    sensor = run.metrics.get("selected_stage_sensor_conf")
    seen = {row["id"] for row in rows} | set(getattr(run.guide, "visible_plan", getattr(run.guide, "steps", {})))
    candidates = sorted(run.directory.parent.glob("*/result.json"), key=lambda path:path.stat().st_mtime_ns, reverse=True)
    history_sources = {}
    for path in candidates:
        if path.parent == run.directory:
            continue
        try:
            result = json.loads(path.read_bytes())
            if not same_chain(run,result) or result.get("uid") != run.uid or result.get("id") != run.node or not result.get("guided"):
                continue
            metrics = result.get("metrics", {})
            if metrics.get("prerequisite_rejection") or _unmeasured_filter_archive_failure(run,path.parent,result,sensor):
                continue
            local = result.get("local_stage") or result.get("test_stage")
            incomplete={key:value for key,value in attempts.incomplete_stages(run,path.parent,result,sensor).items()
                        if key not in seen}
            if incomplete:
                attempts.remember(run,incomplete)
            measured = [step for step in result.get("steps", []) if step.get("id") not in seen
                        and step.get("id") not in incomplete
                        and (not local or step.get("id")==local)
                        and step.get("state") not in (None,"pending","not_run","skipped")]
            seen.update(step["id"] for step in measured)
            if not measured:
                continue
            verified = _source(run,path.parent,result,stages=[step["id"] for step in measured])
            observed_sensor = metrics.get("as5600",{}).get("active_conf", metrics.get("selected_stage_sensor_conf"))
            if not verified or not verified[1] or type(sensor) is not int or observed_sensor != sensor:
                continue
            for step in measured:
                if step.get("state") not in ("completed","verified","retained") or stage_failure(step["id"],metrics):
                    continue
                if step["id"] in ("range","drive"):
                    attempts.check_range(run,metrics["drive_range"]["working_pwm"])
                row = attach([step],metrics,archived=True,expand_legacy=False)[0]
                row.update(source_run=path.parent.name,reused=True,verified_history=True,
                           history_context=archived_context(path.parent,result))
                rows.append(row)
                history_sources[step["id"]] = path.parent.name
        except (OSError,ValueError,TypeError,KeyError,IndexError,ArithmeticError):
            continue
    if history_sources:
        source["history_sources"] = history_sources
    run.metrics["prerequisite_steps"] = rows


def reused_steps(metrics):
    """Return attributed, qualified display rows; they are never executable stages."""
    source = (metrics or {}).get("prerequisite_source") or {}
    rows = []
    for row in (metrics or {}).get("prerequisite_steps", []):
        key = row.get("id")
        origin = source.get("stage_sources", {}).get(key) or source.get("run_id")
        historical = row.get("verified_history") is True and source.get("history_sources", {}).get(key) == row.get("source_run")
        if ((key in source.get("stages", []) and row.get("source_run") == origin or historical)
                and row.get("reused") is True and row.get("state") in ("completed", "verified", "retained")):
            rows.append(dict(row))
    return rows
