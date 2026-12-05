"""Persist a report pointer, never a device command or a calibration to resume."""
import json
import re


def manual_evidence(result):
    report=result.get('manual_result')
    return (isinstance(report,dict) and report.get('id') in ('fixed_output','lever_load','stop_contact') and
            bool((report.get('trial_report') or {}).get('rows') or (report.get('plot_artifact') or {}).get('plot_count')))


def remember_manual(reports,result):
    if not manual_evidence(result):return
    report=result['manual_result'];uid=result.get('uid');run=result.get('run_id')
    if report.get('uid')!=uid or not re.fullmatch('[a-f0-9]{24}',uid or '') or not re.fullmatch('[a-f0-9]{32}',run or ''):return
    reports.setdefault(uid,{})[report['id']]=dict(report,source_run=run)


def manual_reports(root):
    """Rebuild independent last measured results once at host startup, offline."""
    reports={}
    paths=sorted(root.glob('*/id-*/*/result.json'),key=lambda path:path.stat().st_mtime_ns)
    for path in paths:
        try:
            result=json.loads(path.read_bytes())
            if result.get('uid')!=path.parents[2].name or result.get('run_id')!=path.parent.name:continue
            remember_manual(reports,result)
        except (OSError,ValueError,TypeError,AttributeError):continue
    return reports


def load(path):
    try:
        value = json.loads(path.read_text(encoding="utf8"))
        if (value.get("version") != 1 or value.get("state") not in ("selected", "reset") or
                not re.fullmatch("[a-f0-9]{24}", value.get("uid", ""))):
            return {}
        run = value.get("run_id")
        if run is not None and not re.fullmatch("[a-f0-9]{32}", run):
            return {}
        if value["state"] == "selected" and run is None:
            return {}
        return value
    except (OSError, ValueError, TypeError, AttributeError):
        return {}


def save(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, allow_nan=False) + "\n", encoding="utf8")
    temporary.replace(path)


def remember(session, record, args):
    value = dict(version=1, state="selected", uid=record["uid"], run_id=record["run_id"])
    for key in ("pwm_level", "segment"):
        if args.get(key) is not None:
            value[key] = args[key]
    session.save_report_selection(value)


def restore(session, root):
    value = session.report_selection
    if not value:
        return
    session.view = "calibration"
    if value["state"] != "selected":
        return
    from calibration_replay import execute
    try:
        execute(session, "archive_open", value, root, restoring=True)
    except (ValueError, OSError) as error:
        session.analysis = dict(state="failed", method="archive", restoring=True,
                                archive=dict(uid=value["uid"], run_id=value["run_id"]),
                                error="Saved report could not be restored: " + str(error))
