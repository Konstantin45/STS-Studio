import csv
import json
import tempfile
import time
import unittest
import zlib
from pathlib import Path
from types import SimpleNamespace
from threading import RLock
from unittest.mock import patch

import studio
from calibration_archive import list_runs, read_run, shaft_plot, _recorded_stages
from calibration_replay import execute


class ArchiveTests(unittest.TestCase):
    def test_recording_scope_excludes_inherited_steps_and_unstarted_suffix(self):
        result=dict(stage='sequence',run_id='this',steps=[
            dict(id='preflight',state='completed',source_run='earlier'),
            dict(id='drive',state='completed',source_run='this'),
            dict(id='controller',state='failed'),dict(id='rotor',state='pending'),
            dict(id='returns',state='completed',reused=True)])
        self.assertEqual(_recorded_stages(result),['drive','controller'])
        self.assertEqual(_recorded_stages(dict(result,test_stage='fixed_output')),['fixed_output'])
        self.assertEqual(_recorded_stages(dict(result,manual_result={'id':'stop_contact'})),['stop_contact'])
        self.assertEqual(_recorded_stages(dict(result,stage='rotor')),['rotor'])

    def test_unavailable_chart_does_not_overwrite_the_physical_verdict(self):
        from unittest.mock import patch
        from calibration_workflow import _add_guided_evidence
        view=dict(state="rejected",message="The working range was not confirmed.",
                  steps=[dict(id="range",state="rejected")])
        with patch("wizard_evidence.attach",side_effect=TypeError("missing range")):
            for _ in range(2):
                _add_guided_evidence(view,{},archived=True)
        self.assertEqual(view["steps"],[dict(id="range",state="rejected")])
        self.assertEqual(view["state"],"rejected")
        self.assertEqual(view["message"].count(view["display_warning"]),1)
        self.assertIn("working range",view["message"])

    def test_motor_fit_and_independent_validation_have_distinct_outcomes(self):
        from wizard_tasks import observations
        rejected = dict(status="rejected", qualified_for_control=False, reason="Speed prediction missed its target.")
        tasks = observations({"motor_model": dict(rejected, stable=True, series=[{"level":45}])})["drive"]
        self.assertEqual(tasks["fit"][0], "completed")
        self.assertEqual(tasks["holdout"], ["rejected", rejected["reason"]])
        tasks = observations({"motor_model":rejected})["drive"]
        self.assertEqual(tasks["fit"][0], "rejected")
        self.assertEqual(tasks["holdout"][0], "not_run")

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.uid = 'a'*24
        self.run = '1'*32
        self.path = self.root/self.uid/'id-3'/self.run
        self.path.mkdir(parents=True)
        self.result = dict(id=3, uid=self.uid, run_id=self.run, state='failed', stage='drive', message='Historical fit failed')
        self.put('result.json', self.result)
        self.put('experiment.json', dict(clock_hz=1000,motor_cpr=100,output_cpr=4096))

    def put(self, file, data):
        (self.path/file).write_text(json.dumps(data),encoding='utf8')

    def test_recovered_sampling_is_technical_across_all_stage_views(self):
        from guided_calibration import STAGES, completion_message, stage_warnings
        from wizard_evidence import attach
        recovery=dict(reason="Motor acquisition clock did not advance continuously before identification.",
                      recovery="A new released window passed both shaft checks in 79.5 ms.")
        effort=dict(reason="Both returns required more effort.")
        steps=[dict(id=k,state="completed",warnings=[recovery]) for k in STAGES]
        metrics=dict(device_readback=dict(purpose="final",generation=13,torque=0,lock=1,alarm=0),
                     measurement_retries={k:[recovery] for k in STAGES})
        run=dict(guided=True,state="completed",stage="sequence",steps=steps,metrics=metrics)
        self.assertNotIn("Warnings",completion_message(run))
        for row in attach(steps,metrics,archived=True):
            self.assertEqual(row["warnings"],[dict(recovery,kind="recovered_sampling")])
            self.assertEqual(stage_warnings(metrics,row["id"]),row["warnings"])
        steps[0]["warnings"].append(effort)
        self.assertIn("Warnings on Preflight.",completion_message(run))
        self.assertNotIn("kind",recovery)

    def test_completed_wizard_reports_changes_across_stages_and_keeps_map_reason_on_its_card(self):
        reason = "At 356.13 degrees, both returns from above increased RMS drive."
        steps = [dict(id="rotor", state="retained"), dict(id="controller", state="completed"),
                 dict(id="output_map", state="retained", detail=reason), dict(id="returns", state="warning"),
                 dict(id="verify", state="completed")]
        metrics = dict(device_readback=dict(purpose="final", generation=13, torque=0, lock=1, alarm=0),
                       commissioning=dict(controller=dict(accepted=True, base_generation=12, generation=13),
                                          output=dict(accepted=False, base_generation=13, generation=13,
                                                      effort_warnings=[{"reason": reason}])),
                       controller_tuning=dict(stored_gains=dict(position_gain=9, velocity_kp=1, velocity_ki=7)),
                       controller_planner_velocity=dict(stored=True), profile_decision=reason)
        result = dict(self.result, guided=True, state="completed", stage="sequence", steps=steps,
                      current_stage="verify", start_stage="rotor", message=reason, metrics=metrics)
        self.put("result.json", result)
        report = read_run(self.root, list_runs(self.root)[0])
        self.assertEqual(report["summary"]["decision"],
            "Calibration complete. Verified profile generation 13. Saved controller gains 9/1/7 with planner velocity enabled. "
            "Kept existing settings for rotor map, output map. Warnings on Output map, Returns.")
        self.assertEqual(next(s["detail"] for s in report["steps"] if s["id"] == "output_map"), reason)
        self.assertEqual(json.loads((self.path/"result.json").read_bytes())["message"], reason)

        for state, purpose in (("failed", "after_interruption"), ("snapshot", "checkpoint"),
                               ("completed", "checkpoint")):
            with self.subTest(state=state, purpose=purpose):
                result["state"] = state
                metrics["device_readback"]["purpose"] = purpose
                self.put("result.json", result)
                self.assertEqual(read_run(self.root, list_runs(self.root)[0])["summary"]["decision"], reason)

    def test_rejected_controller_restores_each_trials_model_range_and_endpoint_evidence(self):
        from wizard_trials import matched
        base="0301061805006401"
        health={"active":{"state":"hunting"}}
        gains=dict(position_gain=9,velocity_kp=1,velocity_ki=7)
        def trial(proposed,counts,hunting):
            def endpoint(scale):
                below,inside,above=[x*scale for x in counts]
                effort=dict(state="clear")
                first=dict(state="hunting",windows=[dict(reversals=12),dict(reversals=11)]) if hunting else effort
                return dict(model_pwm_samples=dict(interval=[45,60],below=below,inside=inside,above=above,total=below+inside+above),
                    terminal_effort=dict(departure=first,**{"return":effort}),
                    settling_legs=dict(departure=dict(output_span_counts=0,motor_span_ticks=675,motor_span_output_counts=.49),
                                       return_to_target=dict(settled=False,quiet_ms=112,output_span_counts=1,
                                                             motor_span_ticks=2665,motor_span_output_counts=1.93)))
            pairs=[dict(above=endpoint(1),below=endpoint(2)),dict(above=endpoint(3),below=endpoint(4))]
            return dict(base=base,proposed=proposed,stored=base,accepted=False,base_generation=12,generation=12,
                        comparisons=dict(active=pairs,candidate=pairs))
        first=trial("0301090107006401",(2,3,5),True)
        second=trial("0301090507006401",(7,2,1),False)
        original=dict(health=health,reason="First comparison",tuning=dict(candidate_gains=gains),comparison=first["comparisons"])
        self.put("controller-first-trial.json",original)
        old_report=matched("controller",first,3035)
        old_report.pop("controller_diagnostics")
        metrics=dict(controller_first_trial=dict(health=health,reason=original["reason"],proposed_gains=[9,1,7],trial_report=old_report),
                     commissioning=dict(controller=dict(base_generation=12,generation=12,accepted=False)))
        self.put("controller-comparison.json",second)
        self.put("result.json",dict(self.result,guided=True,steps=[dict(id="controller",state="rejected")],metrics=metrics))
        def step():
            return next(s for s in read_run(self.root,list_runs(self.root)[0])["steps"] if s["id"]=="controller")
        s=step()
        facts=dict(s["facts"])
        self.assertEqual(s["state"],"rejected")
        self.assertIn("50/100 samples above (50.0%)",facts["Trial 1 · Installed gains"])
        self.assertIn("12 and 11 observed high PWM reversals",facts["Trial 1 · Installed gains"])
        self.assertIn("675 ticks (0.49 output counts)",facts["Trial 1 · Installed gains"])
        self.assertIn("70/100 samples below (70.0%)",facts["Trial 2 · Proposed gains"])
        self.assertIn("112 of the required 150 ms",facts["Trial 2 · Proposed gains"])
        self.assertIn("AS5600 spanned 1 output count",facts["Trial 2 · Proposed gains"])
        self.assertNotIn("reversals",facts["Trial 2 · Proposed gains"])
        self.put("controller-first-trial.json",dict(original,reason="Unrelated comparison"))
        self.assertNotIn("trial_findings",step()["trial_report"])

    def test_history_only_lists_recorded_stage_outcomes_for_the_same_physical_servo(self):
        snapshot = dict(self.result, guided=True, state="snapshot", steps=[
            dict(id="preflight", state="completed", detail="Travel verified.", plots=[dict(title="Unused plot")]),
            dict(id="output_filter", state="candidate"), dict(id="drive", state="running"),
            dict(id="rotor", state="not_run"), dict(id="verify", state="pending")])
        self.put("wizard-progress.json", snapshot)
        (self.path / "result.json").unlink()
        def entries(): return list_runs(self.root, 12, self.uid, include_stage_results=True)
        self.assertEqual(entries()[0]["stage_results"], {"preflight":dict(state="completed", detail="Travel verified.")})
        final = dict(snapshot, state="failed", steps=[dict(id="drive",state="failed",detail="Fit failed"),
                    dict(id="returns",state="skipped"),dict(id="verify",state="verified", detail="Generation 12")])
        self.put("result.json", final)
        self.assertEqual(entries()[0]["stage_results"], {"drive":dict(state="failed",detail="Fit failed"),
                                                         "verify":dict(state="verified",detail="Generation 12")})
        self.assertNotIn("stage_results", list_runs(self.root, 12, self.uid)[0])
        self.assertEqual(list_runs(self.root,3,"c"*24,include_stage_results=True),[])
        self.assertFalse((self.path / "samples.csv").exists())

    def test_individual_history_distinguishes_range_failure_from_readback_and_does_not_invent_outcomes(self):
        def outcomes(): return list_runs(self.root,3,self.uid,include_stage_results=True)[0].get("stage_results", {})
        self.assertEqual(outcomes(),{})
        self.put("result.json",dict(self.result, final_phase="range",metrics={
            "device_readback":dict(generation=12, torque=0, lock=1, alarm=0)}))
        self.assertEqual({k:v["state"] for k,v in outcomes().items()},{"range":"failed"})
        report=read_run(self.root,list_runs(self.root)[0])
        self.assertEqual(report["individual_metrics"]["device_readback"]["purpose"],"after_interruption")
        self.assertNotIn("tasks",report["individual_evidence"]["verify"])
        self.put("result.json",dict(self.result, stage="returns", state="completed",
            metrics={"returns":dict(pairs=[{"pair":1}],feedback_goal_met=False)}))
        self.assertEqual(outcomes()["returns"]["state"],"warning")

    def test_individual_rotor_archive_preserves_attempts_and_coverage_without_inventing_a_profile_comparison(self):
        coverage=dict(phase_deg=[0,22.5],minimum_per_bin=3,pooled={"increasing":[0,3],"decreasing":[4,0]},
                      folds=[],passed=False,reason="Missing phase samples.",source="live")
        metrics=dict(rotor_coverage=coverage,rotor_acquisition=dict(attempts=[
            dict(prefix="rotor",state="incomplete",verified_segments=4,gains=[6,24,5]),
            dict(prefix="rotor-trial",state="captured",verified_segments=8,gains=[9,4,7])],
            profile_restored=True,incumbent_generation=12,incumbent_map_percent=100),
            device_readback=dict(generation=12,map_percent=100,torque=0,lock=1,alarm=0))
        self.result.update(stage="rotor",state="completed",metrics=metrics)
        self.put("result.json",self.result)
        def read(): return read_run(self.root,list_runs(self.root)[0])["individual_evidence"]["rotor"]
        stage=read()
        self.assertEqual([stage["tasks"][k][0] for k in ("capture","trial","coverage","stored")],
                         ["stopped","completed","rejected","retained"])
        self.assertNotIn("compare",stage["tasks"])
        self.assertEqual(stage["plots"][0]["series"][0]["y"],[0,3])
        self.result.pop("metrics");self.put("result.json",self.result)
        self.assertNotIn("tasks",read())

    def test_guided_archive_reopens_verification_and_original_step_outcomes(self):
        steps = [dict(id='rotor', label='Rotor map', state='retained', detail='Settling error increased')]
        verified = dict(generation=11, map_percent=100)
        self.result.update(guided=True, stage='sequence', state='completed', steps=steps,
                           elapsed_s=151, metrics={'device_readback': verified})
        self.put('result.json', self.result)
        report = read_run(self.root, list_runs(self.root)[0])
        self.assertTrue(report['guided'])
        self.assertEqual([{k:s[k] for k in steps[0]} for s in report['steps']],steps)
        self.assertEqual((report['device_readback'],report['elapsed_s']),(verified,151))

    def test_fixed_output_history_and_archive_use_the_same_receipts(self):
        def evidence():
            row,=list_runs(self.root,3,self.uid,include_stage_results=True)
            fixed=read_run(self.root,row)["individual_evidence"]["fixed_output"]
            return row.get("stage_results",{}).get("fixed_output",{}).get("state"),fixed
        self.put("experiment.json",dict(pwm_ceiling=20))
        fixed=dict(baseline_motor_span_counts=2,levels=[dict(pwm=10,pairs_motor_counts=[0,5,8]),
            dict(pwm=20,pairs_motor_counts=[4])])
        self.result.update(stage="fixed_output",state="completed",metrics=dict(fixed_output=fixed))
        self.put("result.json",self.result)
        state,stage=evidence()
        self.assertIsNone(state)
        self.assertNotIn("state",stage)
        self.assertNotIn("rest",stage["tasks"])
        self.assertEqual({k:v[0] for k,v in stage["tasks"].items()},
                         {"10":"completed","20":"partial","30":"skipped","40":"skipped"})
        fixed.update(baseline_output_span_counts=0)
        fixed["levels"][1]["pairs_motor_counts"]=[4,5,6]
        self.put("result.json",self.result)
        state,stage=evidence()
        self.assertEqual((state,stage["state"]),("completed","completed"))
        self.assertEqual(stage["tasks"]["rest"][0],"completed")
        self.put("experiment.json",{})
        self.assertIsNone(evidence()[0])

    def test_returns_with_an_incomplete_pair_does_not_become_completed(self):
        ret=dict(pairs=[dict(pair=1,signed_deg=.08),dict(pair=2),dict(pair=3,signed_deg=0)],
                 target_deg=.1,worst_gap_deg=.08)
        self.result.update(stage="returns",state="completed",metrics=dict(returns=ret))
        self.put("result.json",self.result)
        row,=list_runs(self.root,3,self.uid,include_stage_results=True)
        self.assertNotIn("returns",row.get("stage_results",{}))
        stage=read_run(self.root,row)["individual_evidence"]["returns"]
        self.assertEqual(set(stage["tasks"]),{"1","3"})
        self.assertNotIn("state",stage)

    def test_interrupted_pwm_uses_completed_blocks_even_without_a_model(self):
        from calibration_archive import _drive_progress
        from wizard_tasks import observations
        from drive_resume import schedule
        levels=list(range(50,61))
        plan=list(schedule(list(reversed(levels)),set(levels)))
        self.result.update(final_phase="drive",step=23,total=44,metrics=dict(drive_range=dict(
            levels=levels,capture_window=dict(mode="extended"))))
        groups={label+"-attempt-1":[dict(applied_pwm=level)] for _,level,_,label,_,_ in plan[:24]}
        counts=_drive_progress(self.result,groups,{})
        self.assertEqual((counts["completed"],counts["planned"]),(23,44))
        tasks=observations(dict(drive_blocks=counts))["drive"]
        self.assertEqual(tasks["record"],["partial","23/44 PWM blocks recorded."])
        self.assertEqual([tasks[k][0] for k in ("fit","holdout")],["not_run","not_run"])
        del groups[plan[11][3]+"-attempt-1"]
        self.assertEqual(_drive_progress(self.result,groups,{})["completed"],11)
        self.assertEqual(observations(dict(drive_blocks=dict(completed=0,planned=44)))["drive"]["record"][0],"not_run")
        blocked=observations(dict(motor_model=dict(status="rejected",recorded_levels=0,reason="Range failed.")))["drive"]
        self.assertEqual([blocked[k][0] for k in ("fit","holdout")],["not_run","not_run"])

    def test_preflight_and_readback_report_individual_observations_only(self):
        from wizard_evidence import individual
        data=individual("rotor",dict(preflight_checks={"identity":"UID and generation read."},
                        device_readback={"torque":0, "lock":0, "alarm":None},
                        rotor_acquisition=dict(profile_restored=True,incumbent_generation=12)))
        evidence=data["individual_evidence"]
        self.assertEqual(evidence["preflight"]["tasks"],{"identity":["verified","UID and generation read."]})
        self.assertEqual(evidence["verify"]["tasks"],{"torque":["verified","0"],"lock":["warning","0"]})
        data=individual("rotor",dict(device_readback=dict(generation=12),rotor_acquisition=dict(
            profile_restored=True,incumbent_generation=12)))
        self.assertNotIn("tasks",data["individual_evidence"]["rotor"])
        self.assertEqual(data["individual_evidence"]["verify"]["tasks"],{"profile":["verified","Generation 12"]})

    def test_preflight_reports_sources_of_drive_limits_before_motion(self):
        from wizard_evidence import attach
        limits=dict(wizard=120,native_max=1000,native_runtime=100,dual=80,guarded=100,direct_pulse=60)
        stage=dict(id="preflight",state="verified")
        facts=dict(attach([stage],dict(effort_limits=limits))[0]["facts"])
        self.assertEqual(facts["Wizard ceiling"],"12% PWM")
        self.assertEqual(facts["STS runtime torque setting"],"10% PWM")
        self.assertEqual(facts["Saved dual-feedback limit"],"8% PWM")
        self.assertEqual(facts["Direct-pulse limit"],"6% PWM")
        limits["dual"]=None
        self.assertNotIn("Saved dual-feedback limit",dict(attach([stage],dict(effort_limits=limits))[0]["facts"]))

    def test_unknown_or_unrelated_measurements_never_verify_suboperations(self):
        from wizard_tasks import observations
        moves=[dict(direction=1,motor_counts=2000,output_counts=3)]*2
        metrics=dict(encoder_health=dict(moves=moves),as5600=dict(state="retained",runs=[dict(usable=False)]),
            comparison=dict(active=[1],candidate=[1]),commissioning=dict(controller=dict(accepted=True)),
            rotor_acquisition=dict(attempts=[dict(prefix="rotor",state="captured",verified_segments=3)]),
            output_correction=dict(scores=dict(ascending=dict(active_deg=.3,candidate_deg=.2))))
        tasks=observations(metrics)
        self.assertEqual(tasks["encoders"]["moves"][0],"partial")
        self.assertEqual(tasks["output_filter"]["trial"][0],"partial")
        self.assertEqual(tasks["rotor"]["capture"][0],"partial")
        self.assertNotIn("compare",tasks["rotor"])
        self.assertNotIn("controller",tasks)
        self.assertEqual(tasks["output_map"]["travel"][0],"partial")
        metrics["encoder_health"]["moves"].append(dict(direction=-1,motor_counts=2000,output_counts=-3))
        self.assertEqual(observations(metrics)["encoders"]["moves"][0],"failed")

    def test_encoder_motion_failure_preserves_its_measured_rest_checks(self):
        from wizard_tasks import observations
        sensor=dict(state="inconclusive",reason="Reversal recording was incomplete.",
                    stationary_span_counts=1,
                    rest_check=dict(state="ok",reason="Fresh stationary samples within one code."))
        report=dict(state="failed",sensors=dict(output=sensor),
                    moves=[dict(direction=-1,motor_counts=-9000,output_counts=-6)])
        tasks=observations(dict(encoder_health=report))["encoders"]
        self.assertEqual(tasks["output"],["verified",sensor["rest_check"]["reason"]])
        self.assertEqual(tasks["moves"][0],"partial")
        self.assertEqual(report["state"],"failed")
        sensor["rest_check"]=dict(state="fault",reason="Stale stationary samples.")
        self.assertEqual(observations(dict(encoder_health=report))["encoders"]["output"][0],"failed")
        del sensor["rest_check"]
        self.assertEqual(observations(dict(encoder_health=report))["encoders"]["output"][0],"inconclusive")

    def test_encoder_rest_uses_the_successful_release_check(self):
        from wizard_evidence import attach
        # The drifting pulse can have a longer observation window than the
        # one with verified rest. Both pulses had measured signed effort.
        first=dict(applied_pwm=40,released_stop=dict(window_ms=153,stop_to_rest_ms=161))
        second=dict(applied_pwm=-60,released_stop=dict(window_ms=198))
        result=dict(method="timed_direct_pwm",pulses=[first,second])
        for archived in (False, True):
            def facts():
                return dict(attach([dict(id="encoders",state="failed")],dict(encoder_health=result),archived=archived)[0]["facts"])
            result["pulses"]=[first,second]
            self.assertEqual(facts()["Pulses with verified rest"],"1 of 2")
            self.assertEqual(facts()["Shortest verified rest"],"153 ms with torque released")
            result["pulses"]=[second]
            self.assertEqual(facts()["Pulses with verified rest"],"0 of 1")
            self.assertNotIn("Shortest verified rest",facts())

    def test_sparse_observer_graph_keeps_recorded_cadence_separate_from_physical_result(self):
        from wizard_evidence import attach
        band=dict(direction=1,low=50,high=53,candidate_rmse=.03,baseline_rmse=.02)
        metrics=dict(observer=dict(fit_state="trial_only",fit_reason="Requires a physical comparison.",
                                   state="retained",reason="The same endpoint error repeated.",
                                   validation=dict(native_prediction="unverified",capture=dict(median_interval_ms=4.0),bands=[band])))
        for archived in (False,True):
            step=attach([dict(id="observer",state="retained")],metrics,archived=archived)[0]
            self.assertIn("4.00 ms",step["plots"][0]["title"])
            self.assertIn("Unverified",dict(step["facts"])["Native-rate prediction"])
            self.assertEqual(step["tasks"]["holdout"][0],"inconclusive")

    def test_precision_predictions_label_their_actual_baseline_without_physical_trial(self):
        from wizard_evidence import attach
        band=dict(direction=1,low=50,high=53,candidate_rmse=.01,baseline_rmse=.02)
        for stage,reference in (("observer","Constant-speed prediction"),("trajectory_feedforward","Speed-only PWM estimate")):
            for archived in (False,True):
                step=attach([dict(id=stage,state="running")],{stage:dict(validation=dict(bands=[band]))},archived=archived)[0]
                curves=step["plots"][0]["series"]
                self.assertEqual((curves[0]["name"],curves[0]["y"]),(reference,[.02]))
                self.assertEqual(curves[1]["y"],[.01])
                self.assertNotIn("compare",step.get("tasks",{}))

    def test_precision_holdout_requires_recorded_directional_scores(self):
        from wizard_tasks import observations
        trial=dict(fit_state="proposed",parameters={"gain":1},validation={"capture":{"intervals":200}})
        def status(key):
            return observations({key:trial})[key]["holdout"][0]
        self.assertEqual(status("observer"),"not_run")
        validation=trial["validation"]
        scores=[dict(low=lo,high=lo+1,direction=sign,windows=24,candidate_rmse=.1,baseline_rmse=.2)
                for lo in (50,52,54) for sign in (-1,1)]
        validation["bands"]=scores[:-1]
        self.assertEqual(status("trajectory_feedforward"),"partial")
        validation["bands"]=scores
        self.assertEqual(status("observer"),"verified")
        scores[0]["candidate_rmse"]=.3
        self.assertEqual(status("observer"),"inconclusive")
        validation["comparisons"]=[dict(load_nm=moment,direction=side,elastic_only_rmse=.8,clearance_model_rmse=.2)
                                   for moment in (.03,.08) for side in ("ascending","descending")]
        self.assertEqual(status("backlash"),"inconclusive")
        validation["holdout_force"]=dict(decisions=100,incorrect=0)
        self.assertEqual(status("backlash"),"verified")
        validation["comparisons"].pop()
        self.assertEqual(status("backlash"),"partial")

    def test_stopped_archive_has_no_running_tasks_or_out_of_scope_evidence(self):
        from wizard_evidence import attach
        metrics=dict(encoder_health=dict(sensors=dict(motor=dict(name="MT6701",stationary_span_counts=0))),
                     rotor_acquisition=dict(attempts=[dict(prefix="rotor",verified_segments=3)]),
                     device_readback=dict(generation=12,map_percent=80,torque=0,lock=1,alarm=0),
                     commissioning=dict(controller=dict(accepted=True,generation=12)))
        steps=[dict(id="rotor",state="running",tasks={"coverage":["running","Recording"]}),
               dict(id="verify",state="not_run"),dict(id="encoders",state="completed")]
        live={s["id"]:s for s in attach(steps,metrics)}
        self.assertEqual(live["rotor"]["tasks"]["capture"][0],"running")
        self.assertNotIn("tasks",live["verify"])
        self.assertEqual(live["encoders"]["facts"],[["MT6701","Rest span 0 counts"]])
        self.result.update(stage="rotor",state="failed",test_stage="rotor",guided=True,metrics=metrics,steps=steps)
        self.put("result.json",self.result)
        archived={s["id"]:s for s in read_run(self.root,list_runs(self.root)[0])["steps"]}
        self.assertEqual(set(archived),{"rotor","verify","encoders"})
        self.assertEqual(archived["rotor"]["state"],"partial")
        self.assertEqual([t[0] for t in archived["rotor"]["tasks"].values()],["partial","partial"])
        self.assertNotIn("tasks",archived["verify"])
        self.assertNotIn("facts",archived["verify"])

    def test_progress_snapshot_exposes_partial_stage_without_claiming_a_final_readback(self):
        snapshot=dict(self.result,state="snapshot",stage="sequence",guided=True,current_stage="drive",
                      progress=.31,stage_progress=.12,message="Saved progress",steps=[
                          dict(id="range",state="completed",label="Range"),
                          dict(id="drive",state="running",label="Motor")])
        self.put("wizard-progress.json",snapshot)
        (self.path/"result.json").unlink()
        row,=list_runs(self.root)
        self.assertEqual(row["outcome"],"snapshot")
        result=read_run(self.root,row)
        self.assertEqual(result["current_stage"],"drive")
        self.assertEqual([s["state"] for s in result["steps"]],["completed","partial"])
        self.assertEqual(result["device_readback"],{})
        self.put("result.json",self.result)
        final,=list_runs(self.root)
        self.assertEqual(final["outcome"],"failed")

    def test_live_rotor_and_saved_rotor_have_the_same_directional_evidence(self):
        from wizard_evidence import attach
        steps=[dict(id="rotor",state="running")]
        metrics=dict(rotor_acquisition=dict(outer_bias_suspended=True,capture_map_percent=0),
                     rotor=dict(folds=[dict(active_pwm_rmse={-1:3.,1:4.},candidate_pwm_rmse={-1:2.,1:3.})]))
        live,=attach(steps,metrics)
        replay,=attach(steps,json.loads(json.dumps(metrics)))
        self.assertEqual(live["plots"],replay["plots"])
        self.assertEqual(live["facts"],replay["facts"])
        self.assertEqual(len(live["plots"][0]["series"]),4)
        self.assertIn(["Rotor map during capture","0%"],live["facts"])

    def test_legacy_grouped_steps_only_expand_when_a_checkpoint_supplies_evidence(self):
        self.result.update(guided=True,stage='sequence',steps=[
            dict(id='drive',label='Motor model',state='completed'),dict(id='rotor',label='Rotor',state='retained')],
            metrics={'drive_range':{'state':'qualified','working_pwm':[45,60]},
                     'commissioning':{'controller':dict(accepted=False,reason='Tracking increased.',generation=12,base_generation=12)}})
        self.put('result.json',self.result)
        def obs(error): return dict(mean_abs_counts=error,rms_pwm=12)
        self.put('controller-comparison.json',dict(accepted=False,generation=12,base_generation=12,
                 comparisons=dict(active=[{'above':obs(1),'below':obs(2.88475)}],
                                  candidate=[{'above':obs(.9),'below':obs(3.57852)}])))
        def stages(): return {s['id']:s for s in read_run(self.root,list_runs(self.root)[0])['steps']}
        s=stages()
        self.assertEqual(list(s),['range','drive','controller','rotor'])
        self.assertEqual(s['controller']['state'],'retained')
        self.assertIn('2.885 → 3.579',s['controller']['facts'][0][1])
        self.assertEqual(s['controller']['plots'][0]['title'],'Matched tracking error')
        del self.result['metrics']['commissioning']
        self.put('result.json',self.result)
        self.assertNotIn('controller',stages())

    def test_matched_sensor_windows_preserve_separate_clocks_zero_seam_and_gaps(self):
        modes = ('baseline', 'trial')
        runs = [dict(id=f'{mode}-{phase}', mode=mode, kind=phase, direction=direction, repeat=1)
                for mode in modes for phase, direction in [('rest', 0), ('reverse', -1)]]
        diagnostic = dict(state='restored', reason='Original verified', runs=runs)
        self.result.update(guided=True, stage='sequence', metrics={'as5600': diagnostic})
        self.put('result.json', self.result)
        with (self.path/'as5600-samples.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['segment', 'tick', 'angle_tick', 'raw', 'angle'])
            for run in runs:
                for i, dt in enumerate([0, 10, 20, 110]):
                    tick = (2**32 - 6 + dt) % 2**32
                    writer.writerow([run['id'], tick, (tick+2) % 2**32, (4095+i) % 4096, 100+i])
        record = list_runs(self.root)[0]
        report = read_run(self.root, record, segment=1)
        self.assertEqual(report['as5600'], diagnostic)
        self.assertEqual([item['samples'] for item in report['segments']], [8, 8])
        self.assertIn('Negative', report['segments'][1]['label'])
        original_raw, original_angle, trial_raw, trial_angle = report['plots'][0]['series']
        self.assertEqual(original_raw['x'], [0, .01, .02, None, .11])
        self.assertEqual(original_angle['x'], [.002, .012, .022, None, .112])
        self.assertEqual([curve['y'] for curve in (original_raw, original_angle, trial_raw, trial_angle)],
                         [[0, 1, 2, None, 3]] * 4)

    def test_legacy_health_evidence_survives_skipped_sensor_registers(self):
        health = {'sensors': {'output': {'state': 'ok'}, 'motor': {'state': 'warning'}}}
        skipped = {'state': 'skipped', 'reason': 'Register reads unavailable'}
        self.result.update(guided=True, stage='sequence', metrics={'encoder_health': health, 'as5600': skipped})
        self.put('result.json', self.result)
        report = read_run(self.root, list_runs(self.root)[0])
        self.assertEqual((report['encoder_health'], report['as5600'], report['plots']), (health, skipped, []))

    def test_interrupted_register_window_reopens_before_analysis_was_written(self):
        self.result.update(guided=True, stage='sequence', metrics={'as5600': {'state':'interrupted','runs':[]}})
        self.put('result.json', self.result)
        (self.path/'as5600-samples.csv').write_text(
            'segment,tick,raw,angle_tick,angle\nas5600-trial-2-rest,60,200,62,10\n', encoding='utf8')
        report = read_run(self.root, list_runs(self.root)[0])
        self.assertEqual(report['segments'], [dict(id=0,label='AS5600 · At rest · 2',samples=1)])
        self.assertEqual([s['name'] for s in report['plots'][0]['series']], ['HYST 1 · RAW ANGLE','HYST 1 · ANGLE'])
        self.assertEqual(report['as5600']['runs'], [])

    def test_rejected_archive_survives_address_change_and_keeps_measured_speed(self):
        self.put('motor-model-replay.json', dict(status='rejected', reason='Negative pole', invalid_poles=[{'pwm':40}]))
        with (self.path/'samples.csv').open('w',newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['stage','tick','motor_tick','rotor','pwm_seq','pwm_tick','applied_pwm'])
            for rep in (1,2):
                for i in range(3):
                    tick = (2**32-4+5*i) % 2**32
                    writer.writerow([f'drive-{rep}-40-attempt-1',tick,tick,110+2*i,i,tick,40 if i%2 else -40])
        self.assertFalse(list_runs(self.root,3,'b'*24))
        self.assertFalse(list_runs(self.root,3,None))
        self.assertEqual(len(list_runs(self.root,12,self.uid)),1)
        session = SimpleNamespace(devices={12:{'uid':self.uid}}, selected=12, analysis={}, lock=RLock(), revision=0)
        with self.assertRaises(ValueError):
            execute(session,'archive_open',{'run_id':'../../outside'},self.root)
        execute(session,'archive_open',{'run_id':self.run},self.root)
        deadline=time.monotonic()+3
        while session.analysis['state']=='running' and time.monotonic()<deadline:
            time.sleep(.01)
        report=session.analysis
        self.assertEqual(report['state'],'completed',report)
        self.assertEqual(report['archive']['outcome'],'failed')
        self.assertEqual(report['summary']['motor_model'],'Negative pole')
        self.assertEqual(report['pwm_levels'],[40])
        pwm,speed=report['plots']
        self.assertEqual(speed['series'][1]['y'],[240.,240.])
        self.assertEqual(pwm['series'][0]['y'],[-40,-40,40,40,-40,-40])

    def test_archived_return_and_measured_matched_comparison(self):
        self.result.update(stage='returns',state='completed',metrics={'returns':{
            'target_deg':.05,'worst_gap_deg':.08,'pairs':[{'pair':1,'signed_deg':-.08}]},
            'rotor':{'folds':[{'active_pwm_rmse':{'-1':3,'1':2},'candidate_pwm_rmse':{'-1':2,'1':1}}]}})
        self.put('result.json', self.result)
        pair=dict(above=dict(mean_abs_counts=2,rms_pwm=20),below=dict(mean_abs_counts=3,rms_pwm=40))
        self.put('matched-comparison.json',dict(active=[pair],candidate=[pair]))
        report=read_run(self.root,list_runs(self.root)[0])
        gap,error,pwm,fold=report['plots']
        self.assertEqual(gap['series'][0]['y'],[-.08])
        self.assertEqual(error['series'][0]['y'],[2])
        self.assertEqual(pwm['series'][1]['y'],[40])
        self.assertIn('earlier effort sign',fold['note'])

    def test_extended_drive_archive_keeps_blocks_and_excludes_aborted_attempt(self):
        fields = ['stage','tick','motor_tick','rotor','pwm_tick','pwm_seq','applied_pwm']
        with (self.path/'samples.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(fields)
            for rep,block,attempt in [(1,1,1),(1,1,2),(1,2,1),(2,1,1),(2,2,1)]:
                label = f'drive-{rep}-41-block-{block}-attempt-{attempt}'
                writer.writerows(([label,0,0,0,0,1,41],[label,94,94,100,94,2,-41]))
        self.put('motor-acquisition.json',dict(blocks=[
            dict(level=41,plateaus=[dict(pwm=41,ms=94),dict(pwm=-41,ms=96)])]))
        report = read_run(self.root,list_runs(self.root)[0])
        curves = report['plots'][0]['series']
        self.assertEqual(len(curves),4)
        self.assertEqual(curves[0]['name'],'Repeat 1 · block 1 · attempt 2')
        self.assertEqual(report['summary']['median_pwm_plateau'],'95.0 ms (2 measured intervals)')

    def test_fixed_output_partial_run_keeps_individual_pairs_and_output_span(self):
        fixed = dict(ratio=345, baseline_motor_span_counts=3, baseline_output_span_counts=1,
                     levels=[dict(pwm=10, pairs_motor_counts=[-16384, 8192], output_span_counts=1),
                             dict(pwm=20, pairs_motor_counts=[32768], output_span_counts=2),
                             dict(pwm=30, pairs_motor_counts=[], output_span_counts=0)])
        self.result.update(stage='fixed_output', metrics={'fixed_output': fixed}, message='Missing endpoint')
        self.put('result.json', self.result)
        report = read_run(self.root, list_runs(self.root)[0])
        motor, output = report['plots']
        self.assertEqual([s['x'] for s in motor['series']], [[1, 2], [1]])
        self.assertEqual([s['y'] for s in motor['series']], [[360/345, 720/345], [180/345]])
        self.assertEqual(output['series'][0]['y'], [1, 2])
        self.assertEqual(report['summary']['baseline_motor_span'], '3 MT6701 counts')

    def test_independent_dual_shaft_clocks_and_wrap(self):
        rows=[
            dict(tick=1000,motor_tick=999,output_tick=998,rotor=2**31-1,output_raw=4095,native=12,goal=13),
            dict(tick=1005,motor_tick=1004,output_tick=1002,rotor=-2**31+9,output_raw=1,native=14,goal=13)]
        angle=shaft_plot(rows,dict(clock_hz=1000,output_cpr=4096,motor_cpr=100,gear_ratio=10))
        output,motor,target=angle['series']
        self.assertEqual((angle['title'],angle['x_unit'],angle['y_unit']),('Shaft displacement','s','°'))
        self.assertEqual([s['name'] for s in angle['series']],['Output','Motor / 10','Target'])
        self.assertEqual(output['x'],[-.002,.002])
        self.assertEqual(motor['x'],[-.001,.004])
        self.assertEqual(output['y'],[0,720/4096])
        self.assertEqual(motor['y'][0],0)
        self.assertAlmostEqual(motor['y'][1],3.6)
        self.assertEqual(target['y'],[360/4096]*2)

    def test_rotor_curves_use_archived_readback_gain_and_periodic_wrap(self):
        self.result.update(stage="rotor", state="completed",metrics={"device_readback":{"generation":5}})
        self.put("result.json",self.result)
        profile=bytes([1,1,6,12,5,12,50,0,254,5])+bytes(252)+bytes([12,128])
        archive=dict(id=3,uid=self.uid,generation=5,crc32=zlib.crc32(profile),payload_hex=profile.hex())
        self.put("active-before.json",archive)
        self.put("active-after.json",archive)
        candidate=bytearray(profile)
        candidate[1]=0
        self.put("candidate.json",dict(uid=self.uid,base_generation=5,payload_hex=candidate.hex()))
        periodic, friction = read_run(self.root,list_runs(self.root)[0])["plots"]
        self.assertEqual([s["name"] for s in periodic["series"]],["Before = final · g5 · 50%","Candidate · off, 50% set"])
        self.assertEqual(periodic["series"][0]["y"][-2:],[6.,-1.])
        self.assertEqual(friction["series"][0]["y"][-2:],[-64.,2.5])
        self.assertEqual(periodic["series"][0]["x"][-1],360.)
        self.assertFalse(any(friction["series"][1]["y"]))
        self.put("active-after.json",dict(archive,generation=6))
        damaged=read_run(self.root,list_runs(self.root)[0])
        self.assertIn("Final",damaged["summary"]["profile_curves_unavailable"])
        self.assertEqual(damaged["plots"][0]["series"][0]["name"],"Before · g5 · 50%")

    def test_output_only_result_shows_both_independent_direction_scores(self):
        self.result.update(stage="output_map",metrics={"output_correction":{"scores":{
            "ascending":{"active_deg":.08,"candidate_deg":.03},
            "descending":{"active_deg":.07,"candidate_deg":.04}}}})
        self.put("result.json",self.result)
        chart, = read_run(self.root,list_runs(self.root)[0])["plots"]
        self.assertEqual(chart["y_unit"],"RMS error (deg)")
        self.assertEqual([s["y"] for s in chart["series"]],[[.07,.08],[.04,.03]])

    def test_full_turn_residuals_and_local_returns_have_separate_coordinates_and_units(self):
        scores={side:dict(active_deg=.08,candidate_deg=.04) for side in ("ascending","descending")}
        self.result.update(stage="output_map",guided=True,metrics={"output_correction":{"scores":scores}})
        self.put("result.json",self.result)
        phases=[(i+.5)*360/128 for i in range(128)]
        curves=dict(phase_deg=phases)
        for side,sign in (("ascending",1),("descending",-1)):
            before=[sign*(i-63.5)/128 for i in range(128)]
            curves[side]=dict(active_deg=before,candidate_deg=[v/2 for v in before])
        self.put("output-map-validation.json",curves)
        def pair(center,above,below):
            return {"above":{"final_counts":center+above},"below":{"final_counts":center-below}}
        positions=[dict(center_counts=c,accepted=ok,comparison={"active":[pair(c,1,2),pair(c,3,0)],
                    "candidate":[pair(c,4 if not ok else 1,0),pair(c,0,1)]})
                   for c,ok in ((2048,False),(1024,True))]
        self.put("output-return-positions.json",positions)
        archive=read_run(self.root,list_runs(self.root)[0])
        plots={p["title"]:p for p in archive["plots"]}
        for side in ("ascending","descending"):
            graph=plots["Full-turn encoder agreement · "+side]
            self.assertEqual(graph["y_unit"],"centered residual (deg)")
            self.assertEqual(graph["series"][0]["x"],phases)
            self.assertEqual([s["y"] for s in graph["series"]],list(curves[side].values()))
        local=plots["Local returns · peak final-window error"]
        self.assertEqual(local["series"][0]["x"],[90,180])
        self.assertEqual([s["y"] for s in local["series"]],[[3,3],[1,4]])
        self.assertIn("180.00°",local["note"])
        for position in positions:
            for group in position['comparison'].values():
                for trial in group:
                    for side in trial.values():side.update(settled=True,quiet_ms=180.)
        self.put('output-return-positions.json',positions)
        full=read_run(self.root,list_runs(self.root)[0])
        self.assertTrue(any(p['title']=='Local returns · peak settled error' for p in full['plots']))
        positions[0]['comparison']['candidate'][1]['above'].update(settled=False,quiet_ms=136.4)
        self.put('output-return-positions.json',positions)
        mixed=read_run(self.root,list_runs(self.root)[0])
        self.assertTrue(any(p['title']=='Local returns · peak final-window error' for p in mixed['plots']))

    def test_historical_single_target_evidence_stays_a_single_target(self):
        self.result.update(stage="output_map",guided=True,metrics={"output_correction":{"state":"retained"}})
        self.put("result.json",self.result)
        side={"mean_abs_counts":1,"rms_pwm":7}
        pair={"above":side,"below":side}
        self.put("matched-comparison.json",{"active":[pair],"candidate":[pair]})
        archive=read_run(self.root,list_runs(self.root)[0])
        self.assertEqual(archive["output_correction"]["local_returns"]["state"],"recorded")
        self.assertIn("single-target",archive["output_correction"]["local_returns"]["reason"])
        self.assertFalse(any(p["title"].startswith("Full-turn encoder agreement") for p in archive["plots"]))

    def test_archived_phase_replay_requires_the_recorded_candidate_rms_and_profile_identity(self):
        from profile_transactions import convert
        baseline=bytes([1,1,6,12,5,12,0,0])+bytes(256)
        proposed=bytearray(convert(baseline,3))
        proposed[7]=4
        self.put("active-before.json",dict(id=3,uid=self.uid,generation=5,
                 crc32=zlib.crc32(baseline),payload_hex=baseline.hex()))
        self.put("candidate.json",dict(uid=self.uid,base_generation=5,payload_hex=proposed.hex()))
        scores={side:dict(active_deg=.1,candidate_deg=.05) for side in ("ascending","descending")}
        self.result.update(stage="output_map",guided=True,metrics={"output_correction":
                           {"state":"retained","scores":scores}})
        self.put("result.json",self.result)
        (self.path/"output-map-records.csv").write_text("repeat\n0\n1\n",encoding="utf8")
        sector_data=dict(phase_deg=[(i+.5)*360/128 for i in range(128)])
        for side in scores:
            sector_data[side]=dict(active_deg=[0]*128,candidate_deg=[0]*128)
        fit=dict(knots_counts=[0]*128,scores=scores,sector_residuals=sector_data)
        record=list_runs(self.root)[0]
        with patch("calibration.output_map",return_value=fit) as replay:
            good=read_run(self.root,record)
            self.assertIn("reproduced",good["summary"]["output_phase_replay"])
            self.assertEqual(good["output_correction"]["state"],"retained")
            fit["knots_counts"][0]=.25
            self.assertIn("candidate table",read_run(self.root,record)["summary"]["output_phase_replay"])
            fit["knots_counts"][0]=0
            fit["scores"]["descending"]["candidate_deg"]=.08
            bad=read_run(self.root,record)
            self.assertIn("RMS scores",bad["summary"]["output_phase_replay"])
            self.assertFalse(any(p["title"].startswith("Full-turn encoder agreement") for p in bad["plots"]))
            replay.reset_mock()
            self.put("candidate.json",dict(uid="b"*24,base_generation=5,payload_hex=proposed.hex()))
            damaged=read_run(self.root,record)
            self.assertIn("UID mismatch",damaged["summary"]["profile_curves_unavailable"])
            replay.assert_not_called()

    def test_motor_fit_uses_only_the_archived_example_for_selected_level(self):
        model=dict(validation=[dict(level=v,model_rmse=2,sign_mean_rmse=4) for v in (30,40)],
                   examples=[dict(level=40,time_s=[0,.004],observed=[1,4],predicted=[1.5,3])])
        self.put("motor-model.json",model)
        record=list_runs(self.root)[0]
        curves=read_run(self.root,record,40)["plots"]
        fitted=curves[-1]
        self.assertEqual(fitted["y_unit"],"output counts/s")
        self.assertEqual([s["y"] for s in fitted["series"]],[[1,4],[1.5,3]])
        self.assertEqual([p["title"] for p in read_run(self.root,record,30)["plots"]],["Holdout motor speed error"])
        self.put("motor-model.json",dict(model,status="rejected"))
        self.assertEqual(read_run(self.root,record,40)["plots"],[])
        self.put("motor-model.json",dict(model,status="rejected",stable_on_levels=True,
            validation_method="free_running_pwm",validation_bands=[dict(pwm=[39,40],improves_baseline=False)]))
        result=read_run(self.root,record)
        self.assertEqual(result["summary"]["selected_pwm"],40)
        self.assertEqual(result["summary"]["independent_validation"],"Rejected")
        self.assertEqual(result["plots"][-1]["series"],fitted["series"])

    def test_offline_reanalysis_preserves_recorded_outcome_and_exposes_new_predictions(self):
        self.put("motor-model.json",dict(status="rejected", reason="Invalid pole"))
        self.put("motor-model-replay.json",dict(model=dict(validation=[
            dict(level=41,model_rmse=40.7,sign_mean_rmse=35.4)]),
            controller_tuning=dict(reason="Retained on the independent pass.")))
        report = read_run(self.root,list_runs(self.root)[0],41)
        self.assertEqual(report["archive"]["outcome"],"failed")
        self.assertEqual(report["summary"]["original_fit"],"Rejected")
        self.assertIn("Offline replay",report["summary"]["analysis_source"])
        self.assertEqual(report["plots"][0]["series"][0]["y"],[40.7])

    def test_state_defers_old_plots_and_opens_new_result_even_without_observing_start(self):
        session=studio.Session()
        self.addCleanup(session.close)
        session.view='calibration'
        session.analysis=dict(run_id='old',state='completed',method='demo',plots=['large curves'],summary={'big':True})
        flow=studio.calibration()
        with patch.object(flow,'busy',return_value=True), patch.object(flow,'status',return_value={
                'state':'running','metrics':{'bulk':[0]*200},'live_plot':{'points':[[0,1,1,0,0]]}}):
            snap=session.run('state',{'compact':True})
            self.assertTrue(snap['analysis']['deferred'])
            self.assertNotIn('plots',snap['analysis'])
            self.assertNotIn('metrics',snap['calibration'])
            self.assertFalse(snap['trace']['points'])
        with patch.object(studio,'session_file',return_value=self.root.parent/'session.json'), patch.object(
                flow,'status',return_value=self.result), patch('calibration_replay.execute') as replay:
            session.run('state',{})
            session.run('state',{})
            self.assertEqual(replay.call_count,1)
            self.assertEqual(replay.call_args.args[2],{'run_id':self.run})


if __name__ == '__main__':
    unittest.main()
