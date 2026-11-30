"""Rotor phase coverage uses the fit's signed bins and only its selected series."""
import unittest
import zlib
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
from unittest.mock import patch

from rotor_coverage_replay import replay,verify_independent_legs
from calibration.analysis import rotor_coverage


class RotorCoverageTests(unittest.TestCase):
    def test_supplement_cannot_reuse_recorded_clocks_and_counters_even_under_a_new_name(self):
        def ds(t,m,o):
            return dict(tick=t%2**32,motor_tick=(t-100)%2**32,output_tick=(t-200)%2**32,
                        motor_sample_count=m%2**32,output_sample_count=o%2**32)
        start=2**32-5_000
        first=[ds(start,2**32-2,900),ds(start+6000,0,901)]
        fresh=[ds(start+36000,10,906),ds(start+42000,12,907)]
        verify_independent_legs([("first",first),("supplement",fresh)])
        for replacement in (first,[dict(r,motor_sample_count=0) for r in fresh],
                            [fresh[0],dict(fresh[1],output_tick=fresh[0]["output_tick"])]):
            with self.assertRaisesRegex(ValueError,"repeated or reversed"):
                verify_independent_legs([("first",first),("supplement",replacement)])
    def test_verified_profile_cannot_replace_a_missing_rotor_measurement(self):
        from guided_calibration import stage_failure
        coverage=dict(source="live",passed=False,reason="Sparse phase bins.")
        capture=dict(verified_segments=8,incumbent_map_percent=100,profile_restored=True,sensor_settings_verified=True)
        self.assertEqual(stage_failure("rotor",dict(rotor_coverage=coverage,rotor_acquisition=capture)),"Sparse phase bins.")
        for stage in ("encoders","range","drive","rotor","output_map"):
            self.assertTrue(stage_failure(stage,{}),stage)
        for key,value in (("verified_segments",7),("profile_restored",False),("sensor_settings_verified",False),
                          ("incumbent_map_percent",0)):
            metrics=dict(rotor_coverage=coverage,rotor_acquisition={**capture,key:value})
            self.assertEqual(stage_failure("rotor",metrics),"Sparse phase bins.")
        self.assertFalse(coverage["passed"])

    def test_reanalysis_never_changes_the_original_run_decision(self):
        from wizard_tasks import observations
        retro=dict(source="replayed CSV",passed=False,reason="PWM timing was ambiguous.")
        scores={"-1":4.2,"1":5.2}
        recorded=dict(rotor=dict(folds=[dict(active_pwm_rmse=scores,candidate_pwm_rmse=scores) for _ in range(4)]),
                      rotor_coverage=retro)
        self.assertEqual(observations(recorded)["rotor"]["coverage"][0],"completed")
        recorded["rotor"]["folds"][0]={}
        self.assertEqual(observations(recorded)["rotor"]["coverage"][0],"partial")
        recorded["rotor_coverage"]={**retro,"source":"live"}
        self.assertEqual(observations(recorded)["rotor"]["coverage"][0],"rejected")

    def test_incomplete_coverage_is_archived_before_fit_and_preserves_original(self):
        from calibration_workflow import Run
        from rotor_acquisition import SWEEP_SPEEDS
        old = bytes((2,1,6,24,5,12,100,1)) + bytes(264)
        with tempfile.TemporaryDirectory() as temp:
            run=SimpleNamespace(directory=Path(temp), metrics=dict(rotor_acquisition=dict(
                sweep_speeds=SWEEP_SPEEDS,fit_recording_prefix="rotor-trial")))
            with patch('rotor_acquisition.acquire',return_value=[[]]*4), patch('rotor_acquisition.held_out') as fit:
                self.assertEqual(Run.rotor_candidate(run,old),old)
            fit.assert_not_called()
            archived=json.loads((run.directory/"rotor-coverage.json").read_bytes())
            self.assertEqual(archived,run.metrics["rotor_coverage"])
            self.assertFalse(archived["passed"])
            self.assertEqual(archived["recording_prefix"],"rotor-trial")
            self.assertIn("decreasing",run.metrics["profile_decision"])

    def test_halfway_ties_and_phase_wrap_match_fit_in_every_split(self):
        rows = [dict(motor_raw=p,direction=1) for p in (512,1536,16383)]
        report = rotor_coverage([rows, rows[:1], [], []], [24,32,40,24])
        increasing = report["pooled"]["increasing"]
        self.assertEqual((increasing[0],increasing[2],sum(increasing)), (3,1,4))
        self.assertEqual(report["folds"][0]["holdout"]["increasing"][0],2)
        self.assertEqual(report["folds"][0]["training"]["increasing"][0],1)
        self.assertFalse(report["passed"])
        self.assertIn("decreasing",report["reason"])

    def test_three_per_signed_bin_each_fold_including_independent_holdouts(self):
        base = [dict(motor_raw=i*1024,direction=s) for i in range(16) for s in (-1,1) for _ in range(3)]
        report = rotor_coverage([base]*4,[24,32,40,24])
        self.assertTrue(report["passed"])
        report = rotor_coverage([base[:-1],base,base,base],[24,32,40,24])
        self.assertFalse(report["passed"])
        self.assertIn("increasing at 337.5°",report["folds"][0]["reason"])
        self.assertTrue(all(f["passed"] for f in report["folds"][1:]))

    def test_replay_requires_ordered_completed_counted_series_and_matching_profile(self):
        old = bytes((2,1,6,24,5,12,100,1))+bytes(256)+bytes((4,2,0,0,0,0,0,0))
        captured = bytearray(old)
        captured[6]=0
        captured[2:5]=bytes((9,4,7))
        active = dict(id=1,uid="test",generation=5,payload_hex=old.hex())
        capture = dict(prefix="rotor-trial",state="captured",verified_segments=8,gains=[9,4,7],
                       capture_crc32=zlib.crc32(captured))
        aq = dict(fit_recording_prefix="rotor-trial",verified_segments=8,profile_restored=True,
                  attempts=[capture],analysis_pwm_ceiling=120,incumbent_crc32=zlib.crc32(old),
                  capture_crc32=zlib.crc32(captured),incumbent_generation=5)
        result = dict(id=1,uid="test",metrics=dict(rotor_acquisition=aq))
        experiment = dict(id=1,uid="test",clock_hz=6_000_000,motor_cpr=16384,output_cpr=4096,
                          pwm_ceiling=120,gear_ratio=345)
        parts=[("rotor-1-1",[]),("rotor-trial-recenter",[])]
        for i in range(1,5):
            for repeat in ("","-repeat"):
                for leg in (1,2,3,4):
                    parts.append((f"rotor-trial-{i}{repeat}-{leg}",["before",dict(motor_raw=1024*i,direction=1)]))
        with patch('rotor_coverage_replay.rotor_pass',side_effect=lambda legs,speed,cap,counts: [r for leg in legs for r in leg]):
            report=replay(result,experiment,active,parts)
            self.assertEqual(sum(report["pooled"]["increasing"]),32)
            self.assertEqual(report["source"],"replayed CSV")
            self.assertEqual(report["recording_prefix"],"rotor-trial")
            with self.assertRaisesRegex(ValueError,"distinct legs"):
                replay(result,experiment,active,parts+parts[-1:])
            with self.assertRaisesRegex(ValueError,"distinct legs"):
                replay(result,experiment,active,parts[:-1])
            first,complete=parts[2]
            replacement=first+"-recapture"
            aq["reference"]={first:dict(recording=replacement,state="captured")}
            capture["leg_recaptures"]=[dict(leg=first,recording=replacement,state="captured",
                                            evidence=dict(released_stop=dict(window_ms=151)))]
            corrected=parts[:2]+[(first,["incomplete"]),(replacement,complete)]+parts[3:]
            self.assertEqual(replay(result,experiment,active,corrected)["pooled"],report["pooled"])
            with self.assertRaisesRegex(ValueError,"complete replacement"):
                replay(result,experiment,active,parts[:2]+corrected[3:])
            capture["leg_recaptures"][0]["evidence"]["released_stop"]["window_ms"]=149
            with self.assertRaisesRegex(ValueError,"verified release"):
                replay(result,experiment,active,corrected)
            again=first+"-recapture-2"
            interrupted,recovered=dict(capture["leg_recaptures"][0]),dict(capture["leg_recaptures"][0])
            interrupted.update(start=1000,state="interrupted",evidence=dict(released_stop=dict(window_ms=156)))
            recovered.update(start=1000,recording=again,interrupted_recording=replacement,
                             evidence=dict(released_stop=dict(window_ms=160)))
            capture["leg_recaptures"]=[interrupted,recovered]
            aq["reference"][first]["recording"]=again
            twice=parts[:2]+[(first,["incomplete"]),(replacement,["incomplete again"]),(again,complete)]+parts[3:]
            self.assertEqual(replay(result,experiment,active,twice)["pooled"],report["pooled"])
            for broken in (twice[:3]+twice[4:],twice[:3]+[twice[4],twice[3]]+twice[5:]):
                with self.assertRaisesRegex(ValueError,"complete replacement"):
                    replay(result,experiment,active,broken)
            recovered["start"]=1500
            with self.assertRaisesRegex(ValueError,"complete replacement"):
                replay(result,experiment,active,twice)
            del capture["leg_recaptures"],aq["reference"]
            reference={}
            legs=[]
            for i,(name,rows) in enumerate(parts[2:]):
                speed=(6,8,10,6)[i//8]
                reference[name]=dict(origin=1000,goal=1023,speed=speed,windows=[[200,300]])
                legs.append((name,[dict(tick=100,native=1000,goal=1023),dict(rows[-1],tick=400)]))
            capture.update(capture_flags=1,rotor_percent=0)
            aq.update(sweep_speeds=[6,8,10,6],sample_selection="native_planner_central_travel_v1",reference=reference,
                      capture_flags=1,lease_opcode=6)
            with patch('rotor_coverage_replay.rotor_pass',return_value=[]) as select:
                replay(result,experiment,active,legs)
                self.assertEqual(len(select.call_args_list),8)
                self.assertEqual([r for call in select.call_args_list[4:6] for r in call.args[-1]],
                                 [reference[name] for name,_ in legs[16:24]])
                reference[legs[-1][0]]["windows"]=[[50,300]]
                with self.assertRaisesRegex(ValueError,"planner windows"):
                    replay(result,experiment,active,legs)
                from calibration.analysis import ROTOR_SPEED_SELECTION
                aq["sample_selection"]=ROTOR_SPEED_SELECTION
                for name,_ in legs:
                    reference[name].update(windows=[],observations=[[100,96,400]])
                replay(result,experiment,active,legs)
                reference[legs[-1][0]]["windows"]=[[200,300]]
                with self.assertRaisesRegex(ValueError,"command and shaft speeds"):
                    replay(result,experiment,active,legs)
                reference[legs[-1][0]].update(windows=[],observations=[[101,96,400]])
                with self.assertRaisesRegex(ValueError,"two shaft snapshots"):
                    replay(result,experiment,active,legs)
                from calibration.analysis import ROTOR_PLANNER_BUILD,ROTOR_PLANNER_SELECTION
                aq.update(sample_selection=ROTOR_PLANNER_SELECTION,reference_build=ROTOR_PLANNER_BUILD)
                result["run_id"]="example-run"
                identity=dict(id=1,uid="test",run_id=result["run_id"],build_id=ROTOR_PLANNER_BUILD,
                              board=1,motor=1,output=2,timed=2,clock=6_000_000)
                result["metrics"]["rotor_firmware_identity"]=identity
                for ref in reference.values():
                    ref.update(state="captured",planner_observations=[[100,1001,400]],
                               observations=[],command_windows=[],windows=[])
                self.assertEqual(replay(result,experiment,active,legs)["sample_selection"],ROTOR_PLANNER_SELECTION)
                import profile_transactions as profiles
                crc=zlib.crc32(profiles.with_planner_velocity(captured))
                with patch.dict(identity,build_id="verified-041"),patch.dict(aq,capture_flags=129,
                        capture_crc32=crc,planner_velocity_enabled=True,planner_velocity_readback=True,reference_build="verified-041"), \
                        patch.dict(capture,capture_flags=129,capture_crc32=crc), \
                        patch.dict(active,max_profile_schema=4,precision_mask=255,planner_velocity=True), \
                        patch("rotor_coverage_replay.ROTOR_PLANNER_BUILDS",{"verified-041"}), \
                        patch("rotor_coverage_replay.PLANNER_VELOCITY_BUILDS",{"verified-041"}):
                    self.assertEqual(replay(result,experiment,active,legs)["sample_selection"],ROTOR_PLANNER_SELECTION)
                    with patch.dict(active,precision_mask=127),self.assertRaisesRegex(ValueError,"support"):
                        replay(result,experiment,active,legs)
                identity["build_id"]="older"
                with self.assertRaisesRegex(ValueError,"firmware identity"):
                    replay(result,experiment,active,legs)
                identity["build_id"]=ROTOR_PLANNER_BUILD
                reference[legs[-1][0]]["planner_observations"]=[[104,1001,400]]
                with self.assertRaisesRegex(ValueError,"native planner reads"):
                    replay(result,experiment,active,legs)
                reference[legs[-1][0]]["planner_observations"]=[[100,1001,400]]
                reference[legs[-1][0]]["command_windows"]=[[100,400]]
                with self.assertRaisesRegex(ValueError,"native planner intervals"):
                    replay(result,experiment,active,legs)
            capture["capture_crc32"]+=1
            with self.assertRaisesRegex(ValueError,"capture profile"):
                replay(result,experiment,active,parts)
