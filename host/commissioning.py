"""Commission and compare profiles under their measured operating conditions."""
import math
from copy import deepcopy

import as5600_trial
import calibration_models
import measurement_profile
import profile_transactions as profiles
from drive_range import RangeRejected
from wizard_evidence import comparison_rows, tracking_plot
import wizard_trials
from calibration.controller import GAIN_NAMES
from guided_calibration import PRECISION_STAGES


def compare_controller(run,candidate):
    """Repeat one isolated effort outlier once; judge every observation together."""
    from calibration_workflow import _save, matched_assessment
    from controller_tracking import ComparisonAssessment

    candidate=bytes(candidate)
    def conditions():
        return dict(base={k:run.active.get(k) for k in ('uid','generation','payload_hex')},
            proposed=candidate.hex(),geometry={k:getattr(run,k,None) for k in
                ('center','amplitude','output_zero','lo','hi','cap','rotor_first')},
            drive_state=run.metrics.get('drive_compensation',{}).get('state'))
    expected=deepcopy(conditions())
    batches=[]
    run.metrics['controller_comparison_batches']=batches
    suffix='-fallback' if getattr(run,'controller_fallback',False) else ''
    path=run.directory/('controller-comparison-batches'+suffix+'.json')

    def save(assessment,**extra):
        record=dict(**assessment.record(),batch_count=len(batches),
                    repeat_requested=bool(batches and batches[0]['assessment']['retry_eligible']),**extra)
        run.metrics['controller_comparison_assessment']=record
        _save(path,dict(conditions=expected,assessment=record,comparison_batches=batches))

    runs=measurement_profile.compare_controllers(run,candidate)
    assessment=matched_assessment(run,runs,'controller')
    batches.append(dict(batch=1,order=['active','candidate','candidate','active'],
                        comparisons=runs,assessment=assessment.record()))
    run.metrics['comparison']=runs
    save(assessment)
    if not assessment.retry_eligible:
        return runs,assessment
    run.check()
    if conditions()!=expected:
        assessment=ComparisonAssessment('rejected','The controller profiles or test geometry changed before the repeat.')
        save(assessment)
        return runs,assessment
    try:
        repeated=measurement_profile.compare_controllers(run,candidate,repeat=True)
        repeated_assessment=matched_assessment(run,repeated,'controller')
        batches.append(dict(batch=2,order=['active','candidate','candidate','active'],
                            comparisons=repeated,assessment=repeated_assessment.record()))
        runs={name:[*runs[name],*repeated[name]] for name in ('active','candidate')}
        run.metrics['comparison']=runs
        if conditions()!=expected:
            assessment=ComparisonAssessment('rejected','The controller profiles or test geometry changed during the repeat.')
        else:
            # The incumbent envelope includes all four A observations; every original
            # and repeated B must fit it. A resolved benefit must recur in all four pairs.
            assessment=matched_assessment(run,runs,'controller')
        save(assessment)
        return runs,assessment
    except Exception as error:
        # Keep the initial completed batch even if stop, transport or a guard ends the repeat.
        save(assessment,repeat_error=dict(type=type(error).__name__,reason=str(error)))
        raise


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
    run.finish(checkpoint=True)
    saved = run.session.profile
    if not accepted and saved["payload_hex"] != original["payload_hex"]:
        raise ValueError("Unaccepted calibration changed the active profile.")
    run.active = saved
    evidence = dict(base_generation=original["generation"], generation=saved["generation"],
                    accepted=accepted, reason=run.metrics.get("profile_decision", ""),
                    base=original["payload_hex"], proposed=candidate.hex(), stored=saved["payload_hex"],
                    comparisons=run.metrics.get("comparison", {}))
    if name=='controller' and run.metrics.get('controller_comparison_assessment'):
        evidence['assessment']=run.metrics['controller_comparison_assessment']
        evidence['comparison_batches']=run.metrics['controller_comparison_batches']
    if name in ('observer','trajectory_feedforward') and run.metrics.get(name,{}).get('workload_matrix'):
        evidence['workload_matrix']=run.metrics[name]['workload_matrix']
        from precision_trial_evidence import checkpoint_proof
        proof=checkpoint_proof(name,evidence,run.metrics[name])
        if proof:
            evidence['physical_trial_qualification']=proof
    warnings=run.metrics.get("map_effort_warnings",{}).get("output_map" if name=="output" else name)
    if warnings:
        evidence["effort_warnings"]=warnings
    planner=run.metrics.get("controller_planner_velocity")
    if name=="controller" and planner:
        planner.update(stored=bool(bytes.fromhex(saved["payload_hex"])[7]&128),generation=saved["generation"])
        evidence["planner_velocity"]=dict(planner)
    _save(run.directory / (name + "-comparison.json"), evidence)
    run.metrics.setdefault("commissioning", {})[name] = {
        k: evidence[k] for k in ("base_generation", "generation", "accepted", "reason")}
    from wizard_parameters import comparison as parameter_comparison
    run.metrics['commissioning'][name]['parameters'] = parameter_comparison(
        'output_map' if name == 'output' else name, evidence)
    if 'assessment' in evidence:
        run.metrics['commissioning'][name]['assessment']=evidence['assessment']
    if 'physical_trial_qualification' in evidence:
        run.metrics['commissioning'][name]['physical_trial_qualification']=evidence['physical_trial_qualification']
    if warnings:
        run.metrics["commissioning"][name]["effort_warnings"]=warnings
    if name in ("controller","rotor",*PRECISION_STAGES):
        run.metrics["commissioning"][name]["observations"]=comparison_rows(evidence["comparisons"])
        run.metrics["commissioning"][name]["tracking_plot"]=tracking_plot(evidence["comparisons"])
        directional=(run.metrics.get(name) or {}).get("directional_comparisons")
        compact=wizard_trials.matched(name,evidence,getattr(run,"center",None),directional)
        if compact:
            run.metrics["commissioning"][name]["trial_report"]=compact
    if run.tx is not None:
        with run.session.lock:
            profiles.discard_candidate(run.session.serial, run.node, run.tx, run.uid)
        run.tx = None
    run.candidate = run.staged_payload = run.expected_profile = None
    run.comparison_stage = ""
    if not accepted and name!='controller':
        from holding_evidence import retained_stage_issue
        unstable=retained_stage_issue(run.metrics,name)
        if unstable:
            raise RangeRejected('The retained profile did not pass extended holding. '+unstable)
    return accepted


def calibrated_sequence(run):
    from precision_commissioning import qualify
    rotor_first=getattr(run,"rotor_first",False)
    if rotor_first:
        run.perform("rotor",lambda:qualify_rotor(run))
    run.perform("controller",lambda:qualify_controller(run))
    for key in PRECISION_STAGES[:2]:
        run.perform(key,lambda:qualify(run,key))
    if not rotor_first:
        run.perform("rotor",lambda:qualify_rotor(run))
    if run.args.get("full_turn_output"):
        run.perform("output_map",lambda:qualify_output(run))


def require_dual_support(run):
    """Use the capabilities read from the addressed servo during preflight."""
    if run.active.get("max_profile_schema",1)<2 or not run.active.get("precision_mask",0)&1:
        raise ValueError("The installed firmware cannot preview motor-position control. Install the STS-Studio firmware for the fitted motor and output encoders, then start calibration from Preflight.")


def qualify_controller(run):
    from calibration_workflow import _save
    from controller_evidence import assess
    from controller_tracking import workload_issue
    run.metrics.pop("controller_standing",None)
    stop=("Final controller qualification stopped. " if getattr(run,"rotor_first",False) else
          "Controller comparison stopped before rotor calibration. ")

    # The sensor trial has its own physical reversals. Settle its decision before
    # controller comparisons so that both matched profiles use the same sensor setup.
    if as5600_trial.qualified(run):
        run.finish(checkpoint=True)
        run.active = run.session.profile
        run.candidate = None
    original = bytes.fromhex(run.active["payload_hex"])
    first_dual=not original[1]
    starting=original
    if first_dual:
        require_dual_support(run)
        health=run.metrics.get("encoder_health",{})
        moves=health.get("moves",run.metrics.get("prerequisite_source",{}).get("encoder_moves",[]))
        directions={m.get("direction") for m in moves if type(m.get("ratio")) in (int,float)
                    and .60*345 <= m["ratio"] <= 1.40*345}
        if run.fixture!="bare" or directions!={-1,1}:
            raise RangeRejected("The first motor-position trial needs both encoder reversals to confirm the 345:1 gearing. Start calibration from Preflight with the bare shaft free.")
        starting=measurement_profile.first_dual_profile(original)
    drive = calibration_models.drive_candidate(run, run.drive_model, starting)
    planner_trial=bool(not first_dual and starting[7]&1 and not starting[7]&128
                      and measurement_profile.supports_planner_velocity(run))
    if planner_trial:
        drive=profiles.with_planner_velocity(drive)
    measured_drive=run.metrics.get("drive_compensation",{}).get("state")=="candidate"
    planner_comparison=bool(drive[7]&128)
    tuning = run.tune_candidate(drive if planner_comparison else
                                measurement_profile.upstream(drive,controller=True,identified_drive=measured_drive))
    if measured_drive and not tuning.get("worst_discrete_pole", math.inf) < 1:
        run.metrics["drive_compensation"].update(state="retained",
            reason="The drive correction failed closed-loop model qualification.")
        drive = profiles.with_planner_velocity(starting) if planner_trial else starting
        measured_drive=False
        tuning = run.tune_candidate(drive if planner_comparison else measurement_profile.upstream(drive,controller=True))
    if planner_trial:
        tuning.update(baseline_planner_velocity=False,trial_planner_velocity=True)
        if tuning["state"]!="proposed" and 0<tuning.get("worst_discrete_pole",math.inf)<1:
            tuning.update(state="proposed",candidate_gains=dict(zip(GAIN_NAMES,drive[2:5])),
                          reason="The model selected the installed gains. Compare moving-target velocity on matched returns.")
    if first_dual:
        tuning.update(baseline_mode="Native",trial_mode="Dual feedback with motor position")
        if tuning["state"]!="proposed" and tuning.get("worst_discrete_pole",math.inf)<1:
            # The model can select the seed gains. Enabling the loop still needs ABBA.
            tuning.update(state="proposed",candidate_gains=dict(zip(GAIN_NAMES,drive[2:5])),
                          reason="Compare Native and Dual feedback on matched physical returns.")
    run.metrics["controller_tuning"] = tuning
    _save(run.directory / "controller-tuning.json", tuning)
    if not tuning.get("worst_discrete_pole", math.inf) < 1:
        raise RangeRejected(stop+tuning["reason"])
    controller = bytearray(drive)
    if tuning["state"] == "proposed":
        controller[2:5] = bytes(tuning["candidate_gains"][k] for k in GAIN_NAMES)
    if bytes(controller)==original:
        # A model selecting the installed bytes still needs physical evidence.
        run.comparison_stage="controller"
        try:
            identical=measurement_profile.compare_controllers(run,original)
        finally:
            run.comparison_stage=""
        health={name:assess(pairs) for name,pairs in identical.items()}
        run.metrics["controller_health"]=health
        standing=dict(base=original.hex(),generation=run.active["generation"],comparisons=identical)
        _save(run.directory/"controller-standing.json",standing)
        workload=workload_issue(identical,run.center)
        if workload:
            raise RangeRejected(stop+workload)
        if all(entry["state"]=="clear" for entry in health.values()):
            from controller_standing import project
            evidence=project(standing,run.metrics,run.center)
            if evidence:
                run.metrics["controller_standing"]=evidence
            return
        initial=next(entry for entry in health.values() if entry["state"]!="clear")
        if any(entry["state"] in ("limited","unavailable") for entry in health.values()):
            initial=next(entry for entry in health.values() if entry["state"] in ("limited","unavailable"))
    else:
        if checkpoint(run,"controller",bytes(controller)):
            return
        initial=run.metrics["controller_health"]["active"]
        candidate_health=run.metrics["controller_health"]["candidate"]
        reason=run.metrics["commissioning"]["controller"]["reason"]
        if (run.metrics.get("controller_reference_error") or candidate_health["state"]=="unavailable" or
                initial["state"] in ("unavailable","limited")):
            raise RangeRejected(stop+reason)
        if initial["state"]=="clear":
            if first_dual:
                raise RangeRejected("Native control was retained. Rotor calibration needs verified motor position control. "+reason)
            baseline=run.tune_candidate(original if planner_comparison else
                                        measurement_profile.upstream(original,controller=True)) if measured_drive else tuning
            pole=baseline.get("baseline_worst_discrete_pole",math.inf)
            if not pole<1:
                raise RangeRejected(stop+reason)
            run.metrics["commissioning"]["controller"].update(using_baseline=True,baseline_worst_discrete_pole=pole)
            return
        if candidate_health["state"]=="limited":
            raise RangeRejected(stop+reason)

    # Another independent ABBA is only warranted for a complete, unhealthy
    # incumbent on a bare shaft. Faults, bad frames and failed guards raise earlier.
    alternate=tuning.get("alternate",{})
    if (run.fixture!="bare" or initial["state"] not in ("hunting","unsettled") or
            not 0<alternate.get("worst_discrete_pole",math.inf)<1):
        raise RangeRejected(stop+initial["reason"])
    previous={"tuning":dict(tuning),"health":run.metrics["controller_health"],
              "comparison":run.metrics.get("comparison",{}),"reason":run.metrics.get("profile_decision","")}
    _save(run.directory/"controller-first-trial.json",previous)
    run.metrics["controller_first_trial"]=dict(health=previous["health"],reason=previous["reason"],
                                               proposed_gains=list(controller[2:5]))
    first_report=run.metrics.get("commissioning",{}).get("controller",{}).get("trial_report")
    if first_report:
        run.metrics["controller_first_trial"]["trial_report"]=first_report
    controller[2:5]=bytes(alternate["gains"][k] for k in GAIN_NAMES)
    if measured_drive:
        run.metrics["drive_compensation"]["state"]="candidate"
    tuning.update(state="proposed",candidate_gains=alternate["gains"],worst_discrete_pole=alternate["worst_discrete_pole"],
                  reason="The installed controller failed the physical comparison. Test one model-qualified alternative.")
    tuning.pop("stored_gains",None)
    _save(run.directory/"controller-tuning.json",tuning)
    run.controller_fallback=True
    try:
        accepted=checkpoint(run,"controller",bytes(controller))
    finally:
        run.controller_fallback=False
    if not accepted:
        raise RangeRejected(stop+"Installed controller: "+
                            initial["reason"]+" Alternative: "+run.metrics["commissioning"]["controller"]["reason"])


def qualify_rotor(run):
    # Acquisition physically uses the controller most recently read back.
    current = bytes.fromhex(run.active["payload_hex"])
    rotor = run.rotor_candidate(current)
    if rotor != current:
        checkpoint(run, "rotor", rotor)


def qualify_output(run):
    run.output_only(commissioning=True)
