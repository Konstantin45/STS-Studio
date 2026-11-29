"""Apply a qualified controller before measuring dependent mechanical corrections."""
import math

import as5600_trial
import calibration_models
import profile_transactions as profiles
from wizard_evidence import comparison_rows, tracking_plot
from calibration.controller import GAIN_NAMES


def checkpoint(run, name, candidate):
    """Keep each comparison and its exact base. Never start another with a pending trial."""
    from calibration_workflow import _save

    original = run.active
    run.check()
    run.comparison_stage = name
    run.metrics.pop("profile_decision", None)
    run.metrics.pop("comparison", None)
    run.compare_candidate(candidate)
    accepted = run.candidate is not None
    run.finish()
    saved = run.session.profile
    if not accepted and saved["payload_hex"] != original["payload_hex"]:
        raise ValueError("Unaccepted calibration changed the active profile.")
    run.active = saved
    evidence = dict(base_generation=original["generation"], generation=saved["generation"],
                    accepted=accepted, reason=run.metrics.get("profile_decision", ""),
                    base=original["payload_hex"], proposed=candidate.hex(), stored=saved["payload_hex"],
                    comparisons=run.metrics.get("comparison", {}))
    _save(run.directory / (name + "-comparison.json"), evidence)
    run.metrics.setdefault("commissioning", {})[name] = {
        k: evidence[k] for k in ("base_generation", "generation", "accepted", "reason")}
    if name in ("controller","rotor"):
        run.metrics["commissioning"][name]["observations"]=comparison_rows(evidence["comparisons"])
        run.metrics["commissioning"][name]["tracking_plot"]=tracking_plot(evidence["comparisons"])
    if run.tx is not None:
        with run.session.lock:
            profiles.discard_candidate(run.session.serial, run.node, run.tx, run.uid)
        run.tx = None
    run.candidate = run.staged_payload = run.expected_profile = None
    run.comparison_stage = ""
    return accepted


def calibrated_sequence(run):
    from calibration_workflow import _save

    # The sensor trial has its own physical reversals. Settle its decision before
    # controller comparisons so that both matched profiles use the same sensor setup.
    if as5600_trial.qualified(run):
        run.finish()
        run.active = run.session.profile
        run.candidate = None
        _save(run.directory / "sensor-profile.json", run.active)
    original = bytes.fromhex(run.active["payload_hex"])
    drive = calibration_models.drive_candidate(run, run.drive_model, original)
    tuning = run.tune_candidate(drive)
    if drive != original and not tuning.get("worst_discrete_pole", math.inf) < 1:
        run.metrics["drive_compensation"].update(state="retained",
            reason="The drive correction failed closed-loop model qualification.")
        drive = original
        tuning = run.tune_candidate(original)
    run.metrics["controller_tuning"] = tuning
    _save(run.directory / "controller-tuning.json", tuning)
    if not tuning.get("worst_discrete_pole", math.inf) < 1:
        raise ValueError("Controller qualification stopped before rotor calibration. " + tuning["reason"])
    controller = bytearray(drive)
    if tuning["state"] == "proposed":
        controller[2:5] = bytes(tuning["candidate_gains"][k] for k in GAIN_NAMES)
    if bytes(controller) != original and not checkpoint(run, "controller", bytes(controller)):
        baseline = run.tune_candidate(original) if drive != original else tuning
        if not baseline.get("baseline_worst_discrete_pole", math.inf) < 1:
            raise ValueError("Controller comparison stopped before rotor calibration. " +
                             run.metrics["commissioning"]["controller"]["reason"])
        run.metrics["commissioning"]["controller"]["using_baseline"] = True

    # Acquisition now physically runs with the controller read back from the servo.
    run.gui_stage("rotor")
    current = bytes.fromhex(run.active["payload_hex"])
    rotor = run.rotor_candidate(current)
    if rotor != current:
        checkpoint(run, "rotor", rotor)
    if run.args.get("full_turn_output"):
        run.gui_stage("output_map")
        current = bytes.fromhex(run.active["payload_hex"])
        output = calibration_models.output_candidate(run, current)
        if output != current:
            checkpoint(run, "output", output)
