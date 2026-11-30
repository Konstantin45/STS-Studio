import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "host"))
from commissioning import calibrated_sequence
from output_returns import compare_positions, feedback_goal, local_regression, settling_evidence


def samples(error, effort=35):
    window=dict(samples=20,at_limit=0,reversals=0,minimum=effort,maximum=effort)
    return {side:dict(final_counts=100+error, mean_abs_counts=abs(error), rms_pwm=effort,peak_pwm=effort,settled=True,quiet_ms=180.,
                      tracking=dict(method="r67_common_positions_v1",from_counts=112 if side=="above" else 88,frame=dict(zero_counts=0),
                                    to_counts=100,outside_section=True,start_error=0,
                                    points=[dict(planned=101 if side=="above" else 99,elapsed_min_ms=0,elapsed_max_ms=10)],
                                    effort=dict(lower=effort,upper=effort,hold=effort),
                                    lower=max(0,abs(error)-.5),upper=abs(error)+.5),
                      terminal_effort={leg:dict(state="clear",limit_pwm=120,windows=[window,window]) for leg in ("departure","return")})
            for side in ("below","above")}


class OrderedCommissioningTests(unittest.TestCase):
    def test_moving_target_controller_compares_even_when_model_selects_the_same_gains(self):
        from commissioning import qualify_controller
        import measurement_profile
        from calibration.controller import GAIN_NAMES
        base=bytes((2,1,6,24,5,12,100,1))+bytes(256)+bytes((4,2,0,0,0,0,0,0))
        for accepted in (False,True):
            with self.subTest(accepted=accepted),tempfile.TemporaryDirectory() as temp:
                run=SimpleNamespace(args={},node=1,uid="board-id",id="live",fixture="bare",drive_model={},
                    directory=Path(temp),active=dict(payload_hex=base.hex(),max_profile_schema=4,
                                                      precision_mask=255,planner_velocity=True),
                    metrics=dict(rotor_firmware_identity=dict(id=1,uid="board-id",run_id="live",build_id="verified-041",
                                                               board=1,motor=1,output=2,timed=2,clock=6_000_000)),
                    tune_candidate=Mock(return_value=dict(state="retained",reason="Installed gains.",
                                        worst_discrete_pole=.99,baseline_worst_discrete_pole=.99)))
                def checkpoint(unit,name,candidate):
                    self.assertEqual(name,"controller")
                    self.assertEqual(candidate[2:7],base[2:7])
                    self.assertEqual(candidate[7],129)
                    self.assertEqual(unit.metrics["controller_tuning"]["candidate_gains"],dict(zip(GAIN_NAMES,base[2:5])))
                    if accepted:
                        unit.active["payload_hex"]=candidate.hex()
                    else:
                        unit.metrics.update(controller_health={s:dict(state="clear") for s in ("active","candidate")},
                                            commissioning=dict(controller=dict(reason="No physical improvement.")))
                    return accepted
                with patch.object(measurement_profile,"PLANNER_VELOCITY_BUILDS",{"verified-041"}), \
                        patch("calibration_models.drive_candidate",return_value=base), \
                        patch("commissioning.checkpoint",side_effect=checkpoint) as compare:
                    qualify_controller(run)
                compare.assert_called_once()
                self.assertEqual(bool(bytes.fromhex(run.active["payload_hex"])[7]&128),accepted)

    def test_feedback_goal_compares_worst_return_gap_across_seam(self):
        def pair(a,b):
            return {"above":{"final_counts":a,"settled":True,"quiet_ms":180},"below":{"final_counts":b,"settled":True,"quiet_ms":180}}
        runs={"active":[pair(4095,1),pair(100,100)],"candidate":[pair(4095,0),pair(100,101)]}
        result=feedback_goal(runs,.05)
        self.assertTrue(result["qualified"])
        self.assertEqual(result["candidate_deg"],360/4096)
        runs["candidate"]=[pair(4094,1),pair(4094,1)]
        self.assertFalse(feedback_goal(runs,.05)["qualified"])
        self.assertTrue(feedback_goal(runs,.3)["qualified"])

    def test_four_pose_policy_keeps_resolution_and_flags_repeated_worsening(self):
        runs=dict(active=[samples(0),samples(.5)], candidate=[samples(1),samples(1)])
        self.assertFalse(local_regression(runs,100))
        runs["candidate"]=[samples(2),samples(3)]
        self.assertIn("final-window position error",local_regression(runs,100))
        runs["candidate"]=[samples(0,39),samples(0,38)]
        self.assertIn("RMS drive",local_regression(runs,100))
        warnings=[]
        self.assertFalse(local_regression(runs,100,effort_warnings=warnings))
        self.assertEqual(warnings[0]["baseline_pwm"],[35,35])
        self.assertEqual(warnings[0]["candidate_pwm"],[39,38])
        self.assertIn("3.90%",warnings[0]["reason"])

    def test_output_independent_benefit_cannot_override_unsafe_or_unknown_returns(self):
        for problem in ("missing","hunting","pinned","unsettled","peak","cap","tracking"):
            for profile in ("active","candidate"):
                if profile=="active" and problem=="tracking":
                    continue
                with self.subTest(problem=problem,profile=profile):
                    runs=dict(active=[samples(0),samples(0)],candidate=[samples(0,40),samples(0,40)])
                    endpoint=runs[profile][1]["below"]
                    effort=endpoint["terminal_effort"]["departure"]
                    if problem=="missing":del endpoint["terminal_effort"]["departure"]
                    if problem=="hunting":effort["state"]="hunting"
                    if problem=="pinned":
                        for w in effort["windows"]:
                            w.update(at_limit=w["samples"],minimum=120,maximum=120)
                    if problem=="unsettled":endpoint.update(settled=False,quiet_ms=125.)
                    if problem=="peak":endpoint["peak_pwm"]=121
                    if problem=="cap":effort["limit_pwm"]=100
                    if problem=="tracking":
                        for pair in runs[profile]:pair["below"]["mean_abs_counts"]=2
                    self.assertTrue(local_regression(runs,100,effort_warnings=[]))

    def test_a_short_quiet_window_can_never_win_the_output_map_or_settled_gap_trial(self):
        runs=dict(active=[samples(4),samples(4)],candidate=[samples(0),samples(0)])
        for pair in runs['active']:
            pair['below']['final_counts']=100
        for pair in runs['candidate']:
            pair['below']['final_counts']=101
        # Measured symptoms of 219e5d26: on target, only 136.4 ms of quiet on one leg.
        runs['candidate'][0]['below'].update(settled=False,quiet_ms=136.4)
        self.assertIn('136.4 ms quiet',local_regression(runs,100))
        self.assertFalse(feedback_goal(runs,.1)['qualified'])
        runs['candidate'][0]['below'].update(settled=True,quiet_ms=150.)
        self.assertFalse(local_regression(runs,100))
        self.assertTrue(feedback_goal(runs,.05)['qualified'])
        runs['active'][0]['above'].update(settled=False,quiet_ms=136.4)
        self.assertFalse(feedback_goal(runs,.05)['qualified'])
        self.assertTrue(feedback_goal(runs,.1)['qualified'])
        self.assertEqual(settling_evidence(runs)['active']['settled'],3)
        del runs['candidate'][0]['above']['settled']
        self.assertIn('evidence unavailable',local_regression(runs,100))

    def test_controller_fixed_time_decision_keeps_complete_unsettled_attempt_and_only_stages_a_winner(self):
        import json
        import threading
        from calibration_workflow import Run
        base=bytes([2,1,6,24,5,12,100,1])+bytes(264)
        candidate=base[:2]+bytes([8])+base[3:]
        for case in ('candidate_unsettled','baseline_unsettled','legacy','equal','improved'):
            with self.subTest(case=case),tempfile.TemporaryDirectory() as folder:
                r=Run(SimpleNamespace(serial=None,lock=threading.RLock(),closed=threading.Event()),{},1,'a'*24,'sequence','bare',32)
                r.directory,r.center,r.comparison_stage=Path(folder),100,'controller'
                r.active=dict(payload_hex=base.hex(),generation=5)
                runs=dict(active=[samples(3),samples(3)],candidate=[samples(3 if case=='equal' else 0) for _ in range(2)])
                if case=='candidate_unsettled':runs['candidate'][0]['below'].update(settled=False,quiet_ms=136.4)
                if case=='baseline_unsettled':runs['active'][0]['above'].update(settled=False,quiet_ms=136.4)
                if case=='legacy':del runs['active'][0]['above']['settled']
                with patch('measurement_profile.compare_controllers',return_value=runs),patch('profile_transactions.stage_candidate',return_value=4) as stage:
                    r.compare_candidate(candidate)
                wins=case in ('baseline_unsettled','improved')
                self.assertEqual(r.candidate is not None,wins)
                self.assertEqual(stage.called,wins)
                self.assertEqual(json.loads((r.directory/'matched-comparison.json').read_text()),runs)
                proof=r.metrics['comparison_settling']['controller']
                if case=='candidate_unsettled':
                    self.assertEqual(proof['candidate']['settled'],3)
                    self.assertIn('136.4 ms quiet',r.metrics['profile_decision'])
                if case=='baseline_unsettled':self.assertEqual(proof['active']['settled'],3)
                if case=='equal':self.assertIn('No resolved improvement',r.metrics['profile_decision'])

    def test_completed_and_interrupted_map_checks_preserve_the_original_window(self):
        with tempfile.TemporaryDirectory() as folder:
            scores={side:dict(active_deg=.09,candidate_deg=.02) for side in ("ascending","descending")}
            run=SimpleNamespace(guide=True,fixture="bare",args=dict(full_turn_output=True),
                directory=Path(folder),metrics=dict(output_correction=dict(scores=scores,travel_improves_both=True)),
                center=1200,lo=1168,hi=1232,radius=32)
            def matched(*args):
                runs=dict(active=[samples(0,25),samples(0,25)],candidate=[samples(0,28),samples(0,29)])
                for name,pairs in runs.items():
                    for pair in pairs:
                        for side,point in pair.items():
                            point["final_counts"]=run.center+(side=="above" and name=="candidate")
                return runs
            run.matched_returns=matched
            with patch("output_returns.visit") as visit:
                run.metrics["output_correction"]["scores"]["descending"]["candidate_deg"]=.10
                self.assertFalse(compare_positions(run))
                visit.assert_not_called()
                run.metrics["output_correction"]["scores"]["descending"]["candidate_deg"]=.02
            with patch("output_returns.visit") as visit:
                self.assertTrue(compare_positions(run))
                self.assertEqual([c.args[1] for c in visit.call_args_list],[1200,2224,3248,176,1200])
            self.assertEqual(len(run.metrics["output_return_positions"]),4)
            import json
            archive=json.loads((run.directory/"output-return-positions.json").read_text())
            self.assertEqual(len(run.metrics["map_effort_warnings"]["output_map"]),8)
            self.assertEqual(archive[0]["effort_warnings"][0]["limit_pwm"],120)
            run.args["return_gap_target_deg"]=.05
            with patch("output_returns.visit"):
                self.assertFalse(compare_positions(run))
            self.assertIn("return gap",run.metrics["profile_decision"])
            run.matched_returns=Mock(side_effect=ValueError("Encoder stopped"))
            with patch("output_returns.visit"),self.assertRaisesRegex(ValueError,"Encoder stopped"):
                compare_positions(run)
            self.assertEqual((run.center,run.lo,run.hi),(1200,1168,1232))
            self.assertEqual(run.metrics["output_correction"]["local_returns"]["state"],"incomplete")

    def test_next_acquisition_uses_the_verified_controller_or_stops(self):
        old=bytes([2,1,6,24,5,12,100,1])+bytes(264)
        gains=dict(position_gain=8,velocity_kp=18,velocity_ki=7)
        target=old[:2]+bytes(gains.values())+old[5:]
        for qualified, stable_baseline in ((True, True), (False, False), (False, True)):
            with tempfile.TemporaryDirectory() as folder:
                run=SimpleNamespace(args={}, metrics={}, gui_stage=Mock(), directory=Path(folder), active={"payload_hex":old.hex()},
                    drive_model={},tune_candidate=Mock(return_value=dict(state="proposed",reason="candidate",
                        worst_discrete_pole=.99,baseline_worst_discrete_pole=.98 if stable_baseline else 1.01,
                        candidate_gains=gains)),rotor_candidate=Mock(return_value=target if qualified else old))
                run.perform=lambda key,operation:operation()
                def decide(r,name,payload):
                    self.assertEqual((name,payload),("controller",target))
                    if qualified:
                        r.active["payload_hex"]=target.hex()
                    else:
                        r.metrics["commissioning"]={"controller":{"reason":"settled error increased"}}
                        r.metrics["controller_health"]={name:dict(state="clear") for name in ("active","candidate")}
                    return qualified
                with patch("commissioning.checkpoint",side_effect=decide), \
                     patch("calibration_models.drive_candidate",return_value=old):
                    if qualified:
                        calibrated_sequence(run)
                        run.rotor_candidate.assert_called_once_with(target)
                    elif stable_baseline:
                        calibrated_sequence(run)
                        run.rotor_candidate.assert_called_once_with(old)
                        self.assertTrue(run.metrics["commissioning"]["controller"]["using_baseline"])
                    else:
                        with self.assertRaisesRegex(ValueError,"before rotor"):
                            calibrated_sequence(run)
                        run.rotor_candidate.assert_not_called()

    def test_factory_native_earns_dual_only_after_model_and_physical_comparison(self):
        native=bytes((1,0,6,12,5,12))+bytes(258)
        for outcome in ("pass","no_gain","unstable","wrong_ratio","no_support"):
            with self.subTest(outcome=outcome),tempfile.TemporaryDirectory() as folder:
                active=dict(payload_hex=native.hex(),max_profile_schema=3,precision_mask=int(outcome!="no_support"))
                moves=[dict(direction=1,ratio=345),dict(direction=-1,ratio=40 if outcome=="wrong_ratio" else 345)]
                run=SimpleNamespace(args={},active=active,fixture="bare",directory=Path(folder),
                    metrics=dict(encoder_health=dict(moves=moves)),drive_model={},rotor_candidate=Mock(),
                    tune_candidate=Mock(return_value=dict(state="retained",reason="Seed gains selected.",
                        worst_discrete_pole=1.01 if outcome=="unstable" else .99,baseline_worst_discrete_pole=.99)))
                run.perform=lambda key,operation:operation()
                def compare(_,name,trial):
                    self.assertEqual(name,"controller")
                    self.assertEqual(run.active["payload_hex"],native.hex())
                    self.assertEqual(trial[:8],bytes((2,1,6,12,5,12,0,1)))
                    if outcome=="pass":
                        run.active["payload_hex"]=trial.hex()
                        run.rotor_candidate.return_value=trial
                        return True
                    run.metrics["commissioning"]={"controller":{"reason":"Tracking error increased."}}
                    run.metrics["controller_health"]={name:dict(state="clear") for name in ("active","candidate")}
                    return False
                with patch("commissioning.checkpoint",side_effect=compare) as checkpoint,patch(
                        "calibration_models.drive_candidate",side_effect=lambda _,model,payload:payload):
                    if outcome=="pass":
                        calibrated_sequence(run)
                        run.rotor_candidate.assert_called_once_with(bytes.fromhex(active["payload_hex"]))
                        self.assertEqual(run.metrics["controller_tuning"]["baseline_mode"],"Native")
                    else:
                        with self.assertRaises(ValueError):
                            calibrated_sequence(run)
                        run.rotor_candidate.assert_not_called()
                        self.assertEqual(active["payload_hex"],native.hex())
                    self.assertEqual(checkpoint.call_count,int(outcome in ("pass","no_gain")))
