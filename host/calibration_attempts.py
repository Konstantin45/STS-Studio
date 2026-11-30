"""Distinguish incomplete acquisitions from contradictory measured evidence."""
import csv


class AcquisitionIncomplete(ValueError):
    """Preparation or acquisition ended without a result for the pending test."""

    phase = "acquisition"

    def receipt(self, stage, **pending):
        return dict(version=1,kind="incomplete",stage=stage,phase=self.phase,pending=pending)


def _released_samples(folder, metrics, pending):
    """Corroborate that the pending signed threshold pulse was never applied."""
    path=(folder/"samples.csv").resolve(strict=True)
    if path.parent!=folder.resolve():
        return False
    prefix=f"threshold-{pending['level']}-{pending['physical_sign']:+d}-{pending['repeat']}-attempt-"
    errors=metrics.get("pwm_start_errors")
    if not isinstance(errors,list) or len(errors)!=2 or any(type(v) is not int for v in errors):
        return False
    final=None
    with path.open(newline="",encoding="utf8") as stream:
        for row in csv.DictReader(stream):
            if [int(row[k]) for k in ("motor_errors","output_errors")]!=errors:
                return False
            if row["stage"].startswith(prefix) and int(row["applied_pwm"]):
                return False
            final=row
    return final if final and int(final["applied_pwm"])==0 else False


def _preparation_receipt(folder,metrics,report,pending):
    receipt=report.get("acquisition_outcome")
    if receipt is not None:
        if receipt!=dict(version=1,kind="incomplete",stage="range",phase="preparation",pending=pending):
            return None
        return receipt if _released_samples(folder,metrics,pending) else None
    # Older released-direct acquisitions already recorded the whole preparation
    # budget. Twelve completed pulses outside their launch interval establish
    # the same missing measurement without relying on exception text or run IDs.
    prefix=f"pwm-prepare-threshold-{pending['level']}-{pending['physical_sign']:+d}-{pending['repeat']}-attempt-"
    preparations=metrics.get("pwm_preparation",[])
    if not preparations or not preparations[-1].get("series","").startswith(prefix):
        return None
    last=preparations[-1]
    series=[p for p in preparations if p.get("series")==last["series"]]
    bounds=last.get("accepted_interval_counts",[])
    if (len(bounds)!=2 or [p.get("attempt") for p in series]!=list(range(1,13))
            or any(type(p.get("stop_tick")) is not int or type(p.get("released_end_counts")) is not int for p in series)
            or bounds[0]<=last["released_end_counts"]<=bounds[1]):
        return None
    final=_released_samples(folder,metrics,pending)
    if not final or final["stage"]!=last["series"]+"-direct-12-released" or int(final["native"])!=last["released_end_counts"]:
        return None
    return dict(version=1,kind="incomplete",stage="range",phase="preparation",pending=pending)


def incomplete_stages(run,folder,result,sensor):
    """Return only provable incomplete attempts; failed quality remains blocking."""
    import local_stage_evidence as evidence
    try:
        metrics=result.get("metrics",{})
        report=metrics.get("drive_range",{})
        rows={s.get("id"):s for s in result.get("steps",[])}
        if (rows.get("range",{}).get("state") not in ("rejected","failed","stopped")
                or report.get("state")!="rejected" or report.get("working_pwm") is not None
                or report.get("levels")!=[] or report.get("start_method")!="released_direct_pwm_v1"
                or evidence.read(folder,"drive-range.json")!=report):
            return {}
        pending=dict(level=report.get("current_pwm"),physical_sign=report.get("physical_sign"),repeat=report.get("repeat"))
        if (type(pending["level"]) is not int or not 0<pending["level"]<=60
                or pending["physical_sign"] not in (-1,1) or pending["repeat"] not in (1,2,3,4)):
            return {}
        probes=report.get("probes")
        if not isinstance(probes,list) or any(type(p.get("working")) is not bool or type(p.get("level")) is not int
                or all(p.get(k)==v for k,v in pending.items()) for p in probes):
            return {}
        evidence.verify_setup(folder,result,run.node,run.active,run.metrics.get("commissioning_basis"),sensor,
                              chain_stages=("range",),run=run)
        before,after=(evidence.read(folder,name) for name in ("active-before.json","active-after.json"))
        if any(before.get(k)!=after.get(k) for k in ("uid","generation","crc32","payload_hex")):
            return {}
        scopes=metrics.get("measurement_profiles",{}).get("range",[])
        if not scopes or any(s.get("restored") is not True or s.get("drive_path")!="A5 direct PWM with released starts"
                or (s.get("generation"),s.get("base_crc32"),s.get("crc32"))!=
                   (before["generation"],before["crc32"],before["crc32"]) for s in scopes):
            return {}
        receipt=_preparation_receipt(folder,metrics,report,pending)
        return {"range":dict(receipt,run_id=folder.name,probes=probes)} if receipt else {}
    except (OSError,ValueError,TypeError,KeyError):
        return {}


def remember(run,attempts):
    """Retain partial observations for comparison with the accepted input domain."""
    pending=getattr(run,"incomplete_inputs",None)
    if pending is None:
        pending=run.incomplete_inputs={}
    for stage,receipt in attempts.items():
        pending[(receipt["run_id"],stage)]=receipt
    run.metrics["incomplete_prerequisite_attempts"]=[{k:v for k,v in r.items() if k!="probes"} for r in pending.values()]


def check_range(run,interval):
    """An unfinished attempt can still contain a genuine contrary measurement."""
    low,high=interval
    for receipt in getattr(run,"incomplete_inputs",{}).values():
        for probe in receipt.get("probes",[]):
            if low<=probe["level"]<=high and probe["working"] is False:
                raise ValueError(f"A completed {probe['level']/10:g}% PWM probe in the newer unfinished range test "
                                 "did not sustain motion inside the accepted operating interval. Repeat PWM range.")
