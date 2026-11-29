"""Check for repeatable local degradation after full-turn output-map validation."""
import device
from calibration_models import _waypoints


def feedback_goal(runs,target):
    """A candidate outside the requested tolerance must improve the incumbent's worst pair."""
    gaps={}
    for name in ("active","candidate"):
        gaps[name]=max(abs((r["below"]["final_counts"]-r["above"]["final_counts"]+2048)%4096-2048)
                       for r in runs[name])*360/4096
    return dict(target_deg=target,active_deg=gaps["active"],candidate_deg=gaps["candidate"],
                qualified=gaps["candidate"]<=target or gaps["candidate"]<gaps["active"])


def local_regression(runs, center):
    """Two independent candidate results must both exceed both baseline repeats."""
    for side in ("above", "below"):
        for field, quantum, description in (("final_counts", 1, "settled error"),
                                           ("mean_abs_counts", 1, "tracking error"),
                                           ("rms_pwm", 1, "RMS drive")):
            def measured(pair):
                value = pair[side][field]
                return abs(value - center) if field == "final_counts" else value
            active = [measured(pair) for pair in runs["active"]]
            candidate = [measured(pair) for pair in runs["candidate"]]
            if min(candidate) > max(active) + quantum:
                return f"Both returns from {side} increased {description} beyond the baseline range."
    return ""


def visit(run, target):
    with run.session.lock:
        run.check()
        position = int.from_bytes(device.read_registers(run.session.serial, run.node, 56, 2), "little")
    for start, goal in _waypoints(position, target):
        run.lo, run.hi = max(0, min(start, goal)-16), min(4095, max(start, goal)+16)
        with run.arm() as guard:
            guard.move(goal, 80, f"output-return-position-{goal}", settling_extension_s=2)


def compare_positions(run):
    from calibration_workflow import _save

    unloaded=(run.fixture=="constant_torque" and run.metrics.get("loaded_output",{}).get("load_removed") is True)
    if not run.guide or (run.fixture!="bare" and not unloaded) or run.args.get("full_turn_output") is not True:
        raise ValueError("Four-position testing requires verified full-turn clearance.")
    center, lo, hi = run.center, run.lo, run.hi
    targets = [min(4095-run.radius, max(run.radius, (center + offset) % 4096))
               for offset in (0, 1024, 2048, 3072)]
    results = run.metrics["output_return_positions"] = []
    local = run.metrics["output_correction"]["local_returns"] = dict(state="incomplete", targets=targets)
    try:
        for index, target in enumerate(targets):
            visit(run, target)
            run.center, run.lo, run.hi = target, target-run.radius, target+run.radius
            runs = run.matched_returns(f"output-{target}", index*4, 16)
            reason = local_regression(runs, target)
            results.append(dict(center_counts=target, comparison=runs, accepted=not reason, reason=reason))
            _save(run.directory / "output-return-positions.json", results)
        visit(run, center)
    finally:
        run.center, run.lo, run.hi = center, lo, hi
    worst = {name:max(abs(pair[side]["final_counts"]-entry["center_counts"])
                     for entry in results for pair in entry["comparison"][name] for side in ("above","below"))
             for name in ("active","candidate")}
    failure = next((entry for entry in results if not entry["accepted"]), None)
    decision = (f"At {failure['center_counts']*360/4096:.2f}°, {failure['reason']}" if failure else
                "No repeatable local regression at four targets on matched returns.")
    local.update(state="rejected" if failure else "passed", reason=decision, peak_settled_error_counts=worst)
    run.metrics["profile_decision"] = decision
    return failure is None
