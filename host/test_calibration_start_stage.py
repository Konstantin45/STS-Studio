"""Selected-stage commissioning through the same request/worker path as Studio."""
import os
import json
from pathlib import Path
import tempfile
import threading
import time
import uuid
import zlib
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import calibration_workflow as flow
import commissioning
import encoder_health
from guided_calibration import validate_request


UID = "0123456789abcd0123456789"
_PAYLOAD=bytes((1,1,6,24,5,12,100,0))+bytes(256)
PROFILE = dict(uid=UID, generation=14, crc32=zlib.crc32(_PAYLOAD), payload_hex=_PAYLOAD.hex())


class SelectedStageTests(unittest.TestCase):
    def setUp(self):
        self.calls = []
        self.bad_range = False
        self.bad_coverage = False
        self.sensor_conf=4
        self.basis=dict(version=1,build="test-build",native_settings="test-settings",sensors=[1,1,2,2,6000000])
        self.session = SimpleNamespace(
            serial=object(), selected=1, lock=threading.RLock(), closed=threading.Event(), scanning=False,
            devices={1:dict(uid=UID, timed=2, clock=6_000_000, caps=63, board=1, motor=1, output=2,
                            output_correction=True,as5600_diagnostics=True)})
        tmp = self.enterContext(tempfile.TemporaryDirectory())
        # Windows CI can expose TEMP through its 8.3 alias; use one spelling
        # for generated archive messages and paths read back from the archive.
        self.enterContext(patch.dict(os.environ,STS_STUDIO_HOME=str(Path(tmp).resolve())))
        self.enterContext(patch.object(flow.step_control,"read_boundary",side_effect=lambda run:dict(run.active)))
        # This fixture models wizard stage dispatch. Register-level CRC and
        # torque-off verification are exercised in test_measurement_profile.
        self.enterContext(patch.object(flow.measurement_profile,"stage_released"))
        self.enterContext(patch("calibration_center.prepare_stage"))
        for method in ("preflight","prepare_drive_range","record_drive_model","measure_filter",
                       "return_report","finish","interrupted_readback"):
            def call(run,*args,op=method):
                return getattr(self,op)(run,*args)
            self.enterContext(patch.object(flow.Run,method,call))
        self.enterContext(patch.object(encoder_health,"measure_guided",side_effect=self.encoders))
        self.enterContext(patch.object(flow.Run,"sensor_conf",lambda run:self.sensor_conf))
        self.enterContext(patch.object(flow.Run,"measure_output",lambda run:self.qualify_output(run)))
        for method in ("qualify_controller","qualify_rotor","qualify_output"):
            self.enterContext(patch.object(commissioning,method,side_effect=getattr(self,method)))

    def args(self,**options):
        return dict(id=1,uid=UID,ready=True,guided=True,request_id="run") | options

    def launch(self,**options):
        flow.execute(self.session,"calibrate",self.args(**options))
        run=self.session.calibration_run
        self.addCleanup(self.stop_run,run)
        return run

    @staticmethod
    def stop_run(run):
        run.stop.set()
        run.thread.join(5)

    def finish_run(self,run):
        run.thread.join(5)
        self.assertFalse(run.thread.is_alive())
        return flow.status(self.session)

    def preflight(self,run):
        self.calls.append("preflight")
        run.active = dict(PROFILE)
        flow._save(run.directory/"active-before.json",run.active)
        run.metrics["commissioning_basis"]=dict(self.basis)
        run.lo, run.center, run.hi = 1968,2000,2032
        run.native_limits=(0,4095)
        run.cap=120

    def encoders(self,run):
        self.calls.append("encoders")
        run.metrics["encoder_health"]=dict(state="ok",reason="Signed reversals qualified.",
            moves=[dict(direction=i,ratio=345) for i in (-1,1)],
            sensors={"output":{"conf":self.sensor_conf,"state":"ok"},"motor":{"state":"ok"}})

    def measure_filter(self,run):
        self.calls.append("output_filter")
        run.metrics["as5600"]=dict(state="retained",active_conf=self.sensor_conf,reason="Original verified sensor setup retained.")

    def prepare_drive_range(self,run):
        self.calls.append("range")
        if self.bad_range:
            run.metrics["drive_range"]=dict(state="rejected",reason="No qualified common working interval.")
            return
        levels=list(range(45,61))
        probes=[dict(level=n,repeat=i+1,physical_sign=sign,working=True,late_increments_motor_counts=[20,25])
                for n,count in ((45,4),(60,2)) for i in range(count) for sign in (-1,1)]
        run.metrics["drive_range"]=dict(state="qualified",working_pwm=[45,60],levels=levels,probes=probes,
            pwm_ceiling=60,start_method="released_direct_pwm_v1")
        flow._save(run.directory/"drive-range.json",run.metrics["drive_range"])
        return levels[::-1],set(),None

    def record_drive_model(self,run,levels,longs,source):
        self.calls.append("drive")
        self.assertEqual(levels,list(range(60,44,-1)))
        self.assertIsNone(source)
        self.assertEqual(longs,set(levels) if run.metrics["drive_range"].get("capture_window",{}).get("mode")=="extended" else set())
        self.assertEqual("qualified",run.metrics["drive_range"]["state"])
        run.drive_model={"status":"fitted","qualified_for_control":True,"improved":3,"levels":3}
        run.metrics["motor_model"]=run.drive_model

    def qualify_controller(self,run):
        self.calls.append("controller")
        self.assertTrue(run.drive_model["qualified_for_control"])
        run.metrics["controller_tuning"]=dict(state="retained",reason="Active gains qualified.",
            baseline_worst_discrete_pole=.98,baseline_gains=dict(position_gain=6,velocity_kp=24,velocity_ki=5))
        window=dict(samples=20,at_limit=0,reversals=0,minimum=4,maximum=5)
        result=dict(settled=True,quiet_ms=180.,terminal_effort={
            leg:dict(state="clear",limit_pwm=120,windows=[window,window]) for leg in ("departure","return")})
        pairs=[dict(above=result,below=result) for _ in range(2)]
        flow._save(run.directory/"controller-standing.json",dict(base=PROFILE["payload_hex"],generation=PROFILE["generation"],
                   comparisons=dict(active=pairs,candidate=pairs)))

    def qualify_rotor(self,run):
        self.calls.append("rotor")
        self.assertEqual(run.active,PROFILE)
        run.metrics["rotor_coverage"]={"passed":not self.bad_coverage,"reason":"Missing directional phase samples."}
        run.metrics["profile_decision"]="Retained existing map."

    def qualify_output(self,run):
        self.calls.append("output_map")
        self.assertTrue(run.args["full_turn_output"])
        run.metrics["output_correction"]=dict(state="retained",reason="Existing map qualified.")

    def return_report(self,run):
        self.calls.append("returns")
        run.metrics["returns"]=dict(worst_gap_deg=.08789)

    def finish(self,run):
        self.calls.append("verify")
        flow._save(run.directory/"active-after.json",run.active)
        run.metrics["device_readback"]=dict(torque=0,lock=1,alarm=0,generation=14,map_percent=100)

    def interrupted_readback(self,run):
        self.calls.append("interrupted_readback")
        run.metrics["device_readback"]=dict(torque=0,lock=1,alarm=0,generation=14,map_percent=100)

    def complete_baseline(self):
        run=self.launch(request_id="baseline")
        result=self.finish_run(run)
        self.assertEqual(result["state"],"completed",result["message"])
        self.calls.clear()
        return run.directory

    def test_automatic_start_at_rotor_runs_remaining_stages_only(self):
        self.complete_baseline()
        end=self.finish_run(self.launch(start_stage="rotor"))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(end["start_stage"],"rotor")
        self.assertEqual(end["message"], "Calibration complete. Verified profile generation 14. Kept existing settings for rotor map.")
        self.assertEqual(self.calls,["preflight","rotor","returns","verify"])
        self.assertEqual([s["id"] for s in end["steps"]],["preflight","rotor","returns","verify"])
        self.assertNotIn("backlash",end["metrics"])
        self.assertNotIn("motor_model",end["metrics"])
        self.assertEqual(end["metrics"]["device_readback"]["generation"],14)

    def test_selected_stage_verifies_profile_commits_in_the_recorded_topology(self):
        from guided_calibration import ROTOR_FIRST_SEQUENCE,SEQUENCE
        folder=self.complete_baseline()
        recorded=json.loads((folder/"result.json").read_bytes())
        stages={s["id"]:s for s in recorded["steps"]}
        guide=flow.Guide(None,start_stage="range")
        guide.use_rotor_first()
        run=SimpleNamespace(directory=folder.parent/("0"*32),uid=UID,node=1,args={"start_stage":"range"},
                            guide=guide,sensor_conf=lambda:self.sensor_conf,gui_stage=lambda key:None)
        for order in (ROTOR_FIRST_SEQUENCE,SEQUENCE):
            with self.subTest(order=order):
                run.metrics={"commissioning_basis":dict(self.basis)}
                recorded["sequence"]=list(order)
                recorded["steps"]=[stages[k] for k in order if k in stages]
                metrics=recorded["metrics"]
                metrics["commissioning"]={}
                payload=_PAYLOAD
                generation=PROFILE["generation"]
                for key in (k for k in order if k in ("rotor","controller")):
                    changed=bytearray(payload)
                    changed[8 if key=="rotor" else 3]+=1
                    decision=dict(accepted=True,base_generation=generation,generation=generation+1,reason="Passed")
                    metrics["commissioning"][key]=decision
                    flow._save(folder/(key+"-comparison.json"),dict(decision,base=payload.hex(),
                               proposed=changed.hex(),stored=changed.hex()))
                    payload=bytes(changed)
                    generation+=1
                run.active=dict(PROFILE,generation=generation,crc32=zlib.crc32(payload),payload_hex=payload.hex())
                flow._save(folder/"active-after.json",run.active)
                metrics["device_readback"]["generation"]=generation
                flow._save(folder/"result.json",recorded)
                flow.step_control.require_prerequisites(run)
                self.assertEqual(run.metrics["prerequisite_source"]["stages"],["encoders","output_filter"])
                without_manifest={k:v for k,v in recorded.items() if k!="sequence"}
                self.assertTrue(flow.step_control._profile_chain(folder,metrics,PROFILE,run.active,without_manifest))
                for mismatch in ("receipt_order","base_bytes","external_change"):
                    with self.subTest(mismatch=mismatch):
                        wrong=json.loads(json.dumps(recorded))
                        candidate=dict(run.active)
                        receipt=json.loads((folder/"rotor-comparison.json").read_bytes())
                        if mismatch=="receipt_order":
                            wrong["sequence"]=list(SEQUENCE if order==ROTOR_FIRST_SEQUENCE else ROTOR_FIRST_SEQUENCE)
                        elif mismatch=="base_bytes":
                            flow._save(folder/"rotor-comparison.json",dict(receipt,base=_PAYLOAD[::-1].hex()))
                        else:
                            unrelated=bytearray(payload)
                            unrelated[2]+=1
                            candidate.update(payload_hex=unrelated.hex(),crc32=zlib.crc32(unrelated))
                        previous=run.active
                        try:
                            run.active=candidate
                            flow._save(folder/"result.json",wrong)
                            flow._save(folder/"active-after.json",candidate)
                            with self.assertRaises(flow.step_control.RangeRejected):
                                flow.step_control.require_prerequisites(run)
                        finally:
                            run.active=previous
                            flow._save(folder/"rotor-comparison.json",receipt)

    def test_resumed_controller_uses_its_own_verified_parent_to_retry_rotor(self):
        import copy
        import shutil
        import drive_resume
        folder=self.complete_baseline()
        parent=json.loads((folder/"result.json").read_bytes())
        child=copy.deepcopy(parent)
        child_dir=folder.parent/("f"*32)
        shutil.copytree(folder,child_dir)
        before=parent["metrics"]
        gap="The planner crossing lacks a bounded pair of device-time shaft observations."
        parent.update(state="failed",current_stage="controller",message=gap)
        before.update(drive_park={"state":"verified"},profile_decision="Previous profile retained and verified.",
                      discarded_returns=[dict(recording="compare-controller-1-active-attempt-3",reason=gap)])
        before.pop("commissioning",None)
        for s in parent["steps"]:
            if s["id"]=="controller": s["state"]="failed"
            elif s["id"] not in ("preflight","encoders","output_filter","range","drive"): s["state"]="not_run"
        flow._save(folder/"result.json",parent)
        flow._save(folder/"experiment.json",dict(center=2000))
        stamped=time.time()-40
        os.utime(folder/"result.json",(stamped,stamped))
        child.update(run_id=child_dir.name,start_stage="controller",current_stage="rotor",state="failed")
        child["steps"]=[s for s in child["steps"] if s["id"] not in ("encoders","output_filter")]
        for s in child["steps"]:
            if s["id"]=="rotor": s["state"]="failed"
            elif s["id"] in ("backlash","returns","verify"): s["state"]="not_run"
        metrics=child["metrics"]
        for k in ("as5600","encoder_health"): metrics.pop(k)
        key=folder.name
        proof=dict(source_run=key,source_generation=14,working_pwm=[45,60],
                   controller_window=[1968,2000,2032],confirmed_by="capture_receipt",clock={"elapsed_s":10})
        metrics.update(resumed_drive=proof,prerequisite_source=dict(run_id=key,stages=["encoders","output_filter"],
            output_sensor_configuration=4),profile_decision="Previous profile retained and verified.")
        flow._save(child_dir/"resumed-drive.json",proof)
        flow._save(child_dir/"experiment.json",dict(center=2000,resume_drive_run=key))
        flow._save(child_dir/"drive-range.json",metrics["drive_range"])
        (child_dir/"resumed-drive-samples.csv").write_text("mocked receipt copy",encoding="utf8")
        flow._save(child_dir/"result.json",child)
        waves=dict(mtime=(child_dir/"resumed-drive.json").stat().st_mtime-10,measured=metrics["drive_range"],
                   controller_window=(1968,2000,2032))
        run=SimpleNamespace(uid=UID,node=1,args={"start_stage":"rotor"},guide=flow.Guide(None,start_stage="rotor"),
            directory=folder.parent/"new",metrics={"commissioning_basis":self.basis},active=PROFILE,
            gui_stage=lambda key:None,sensor_conf=lambda:self.sensor_conf)
        with patch.object(drive_resume,"load",return_value=waves) as read,patch.object(drive_resume,"verify_waveform_copy") as compare:
            flow.step_control.require_prerequisites(run)
            sources=run.metrics["prerequisite_source"]["stage_sources"]
            self.assertEqual(sources,{"encoders":key,"output_filter":key,"range":child_dir.name,
                                      "drive":child_dir.name,"controller":child_dir.name})
            self.assertEqual(read.call_args.args[1],key)
            compare.assert_called_once()
            self.sensor_conf=0
            with self.assertRaisesRegex(ValueError,"live output sensor"):
                flow.step_control.require_prerequisites(run)
            self.sensor_conf=4
            with patch.object(flow.step_control,"_controller_proven",return_value=False):
                with self.assertRaisesRegex(ValueError,"Gains did not pass"):
                    flow.step_control.require_prerequisites(run)
            # An intervening physical test invalidates this chain even if the
            # same sensor and stored profile are now seen again.
            middle=folder.parent/("e"*32)
            middle.mkdir()
            flow._save(middle/"result.json",dict(uid=UID,id=1,metrics={},steps=[dict(id="encoders",state="failed")]))
            os.utime(middle/"result.json",(stamped+1,stamped+1))
            with self.assertRaisesRegex(ValueError,"supersedes"):
                flow.step_control.require_prerequisites(run)
            (middle/"result.json").unlink()
            metrics["prerequisite_source"]["run_id"]=child_dir.name
            flow._save(child_dir/"result.json",child)
            with self.assertRaisesRegex(ValueError,"original sensor"):
                flow.step_control.require_prerequisites(run)

    def test_controller_reuses_latest_identification_then_runs_suffix_with_enabled_output(self):
        self.complete_baseline()
        separate=self.launch(test_stage="drive",request_id="measure-motor")
        self.assertEqual(self.finish_run(separate)["state"],"completed")
        self.calls.clear()
        model=dict(qualified_for_control=True,qualified_pwm=[45,60])
        with patch.object(flow.step_control,"_refit_model",return_value=(model,(.0005,.001))) as replay:
            end=self.finish_run(self.launch(start_stage="controller",full_turn_output=True))
        self.assertEqual(replay.call_args.args[1],separate.directory.resolve())
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(self.calls,["preflight","controller","rotor","output_map","returns","verify"])
        self.assertEqual(end["metrics"]["prerequisite_source"]["model_run_id"],separate.id)
        self.assertEqual([s["id"] for s in end["steps"]],["preflight","controller","observer",
                         "trajectory_feedforward","rotor","output_map","returns","verify"])

    def test_solo_model_imports_actual_range_and_rebuilds_geometry_at_this_servo(self):
        self.assertEqual(flow.status(self.session)["test_plans"]["drive"],["drive"])
        origin=self.launch(request_id=uuid.uuid4().hex,test_stage="range")
        self.assertEqual(self.finish_run(origin)["state"],"completed")
        self.calls.clear()
        run=self.launch(request_id=uuid.uuid4().hex,test_stage="drive")
        end=self.finish_run(run)
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(self.calls,["preflight","drive","verify"])
        self.assertEqual([s["id"] for s in end["steps"]],["drive"])
        self.assertEqual([s["id"] for s in end["execution_steps"]],["preflight","drive","verify"])
        self.assertEqual(end["metrics"]["prerequisite_source"]["stage_sources"],{"range":origin.id})
        archived=json.loads((run.directory/"drive-range.json").read_bytes())
        original=json.loads((origin.directory/"drive-range.json").read_bytes())
        self.assertEqual({k:v for k,v in archived.items() if k!="capture_window"},original)
        self.assertEqual(archived["capture_window"]["origin_policy"],"released_pose_v1")
        self.assertEqual((archived["capture_window"]["allowed_low"],archived["capture_window"]["allowed_high"]),(1900,2100))
        self.assertNotIn("capture_window",original)

    def test_start_motor_model_consumes_new_range_without_restarting_sensors(self):
        baseline=self.complete_baseline()
        measured=self.launch(test_stage="range",request_id="new-range")
        self.assertEqual(self.finish_run(measured)["state"],"completed")
        record=json.loads((measured.directory/"result.json").read_bytes())
        current=record["metrics"]["drive_range"]
        current.update(working_pwm=[55,60],levels=list(range(55,61)))
        for probe in current["probes"]:
            if probe["level"]==45:probe["level"]=55
        flow._save(measured.directory/"drive-range.json",current)
        flow._save(measured.directory/"result.json",record)
        # Keep the original qualified model domain and consume its intersection
        # with the newer accepted range; no invented extrapolation is needed.
        model=dict(qualified_for_control=True,qualified_pwm=[45,60])
        with patch.object(flow.step_control,"_refit_model",return_value=(model,(.0005,.001))) as replay:
            reused=self.finish_run(self.launch(test_stage="controller",request_id="old-model-new-range"))
        self.assertEqual(reused["state"],"completed",reused["message"])
        replay.assert_called_once()
        self.assertEqual(reused["metrics"]["model_operating_domain"]["operating_pwm"],[55,60])
        self.assertEqual(model["qualified_pwm"],[45,60])
        with patch.object(flow.step_control,"_refit_model",return_value=(dict(model,qualified_pwm=[30,40]),(.0005,.001))):
            outside=self.finish_run(self.launch(test_stage="controller",request_id="no-model-domain"))
        self.assertEqual(outside["state"],"rejected")
        self.assertIn("no shared duty interval",outside["message"])
        self.calls.clear()
        def record_new(run,levels,longs,source):
            self.calls.append("drive")
            self.assertEqual(levels,list(range(60,54,-1)))
            self.assertEqual(run.metrics["drive_range"]["working_pwm"],[55,60])
            run.drive_model=dict(status="fitted",qualified_for_control=True,improved=6,levels=6)
            run.metrics["motor_model"]=run.drive_model
        with patch.object(flow.Run,"record_drive_model",record_new):
            ended=self.finish_run(self.launch(start_stage="drive",request_id="new-model-after-range"))
        self.assertEqual(ended["state"],"completed",ended["message"])
        self.assertEqual(self.calls,["preflight","drive","controller","rotor","returns","verify"])
        sources=ended["metrics"]["prerequisite_source"]["stage_sources"]
        self.assertEqual(sources,{"encoders":baseline.name,"output_filter":baseline.name,"range":measured.id})

    def test_new_calculation_uses_latest_accepted_model_receipt_without_old_coefficient_equality(self):
        baseline=self.complete_baseline()
        fresh=self.launch(test_stage="drive",request_id="updated-model")
        self.assertEqual(self.finish_run(fresh)["state"],"completed")
        flow._save(baseline/"motor-model.json",dict(continuous_a=100,qualified_pwm=[45,60]))
        flow._save(fresh.directory/"motor-model.json",dict(continuous_a=130,qualified_pwm=[45,60]))
        ended=self.finish_run(self.launch(start_stage="rotor",request_id="consume-updated-model"))
        self.assertEqual(ended["state"],"completed",ended["message"])
        receipt=ended["metrics"]["prerequisite_source"]
        self.assertEqual(receipt["model_run_id"],fresh.id)
        self.assertEqual(receipt["stage_sources"]["drive"],fresh.id)
        self.assertEqual(receipt["stage_sources"]["encoders"],baseline.name)

    def test_local_model_preserves_other_compatible_stage_results_with_details(self):
        source=self.complete_baseline()
        run=self.launch(test_stage="drive",request_id="local-model-with-history")
        end=self.finish_run(run)
        self.assertEqual(end["state"],"completed",end["message"])
        prior={row["id"]:row for row in end["metrics"]["prerequisite_steps"]}
        self.assertEqual(prior["encoders"]["source_run"],source.name)
        self.assertEqual(prior["output_filter"]["source_run"],source.name)
        self.assertEqual(prior["range"]["source_run"],source.name)
        self.assertEqual(prior["preflight"]["source_run"],source.name)
        self.assertEqual(prior["verify"]["source_run"],source.name)
        self.assertTrue(prior["encoders"]["tasks"])
        self.assertTrue(prior["output_filter"]["facts"])
        self.assertEqual(end["metrics"]["prerequisite_source"]["stages"],["range"])
        # A more recent real sensor failure must not resurrect the earlier pass.
        bad=self.launch(test_stage="encoders",request_id="new-sensor-failure")
        self.finish_run(bad)
        failed=json.loads((bad.directory/"result.json").read_bytes())
        next(row for row in failed["steps"] if row["id"]=="encoders")["state"]="failed"
        flow._save(bad.directory/"result.json",failed)
        end=self.finish_run(self.launch(test_stage="drive",request_id="local-model-after-failure"))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertNotIn("encoders",{row["id"] for row in end["metrics"]["prerequisite_steps"]})

    def test_local_worker_exposes_only_selected_stage_during_checks_measurement_and_errors(self):
        self.complete_baseline()
        for failure in (None,"preflight","record_drive_model","finish"):
            with self.subTest(failure=failure):
                snapshots=[]
                def intercept(name):
                    original=getattr(flow.Run,name)
                    def operation(run,*args):
                        snapshots.append(flow.status(self.session))
                        result=original(run,*args)
                        if name==failure:
                            raise OSError("Injected "+name+" failure")
                        return result
                    return operation
                with patch.object(flow.Run,"preflight",intercept("preflight")), \
                        patch.object(flow.Run,"record_drive_model",intercept("record_drive_model")), \
                        patch.object(flow.Run,"finish",intercept("finish")):
                    run=self.launch(test_stage="drive",request_id="local-lifecycle-"+str(failure))
                    result=self.finish_run(run)
                archive=json.loads((run.directory/"result.json").read_bytes())
                for snapshot in [*snapshots,result,archive]:
                    self.assertEqual(snapshot["current_stage"],"drive")
                    self.assertEqual([step["id"] for step in snapshot["steps"]],["drive"])
                    self.assertEqual([step["id"] for step in snapshot["execution_steps"]],["preflight","drive","verify"])
                self.assertEqual(result["state"],"failed" if failure else "completed")
                self.assertEqual(result["steps"][0]["state"],result["state"])
                self.assertEqual(result["final_phase"],"drive")
                if not failure:
                    self.assertEqual([s["execution_stage"] for s in snapshots],["preflight","drive","verify"])
                    self.assertTrue(result["message"].startswith("Motor model test complete."),result["message"])

    def test_solo_filter_needs_measured_encoders_only_for_a_physical_comparison(self):
        self.assertEqual(flow.status(self.session)["test_plans"]["output_filter"],["output_filter"])
        for conf,keep,expected in ((4,False,"completed"),(0,True,"completed"),(0,False,"rejected")):
            self.sensor_conf=conf
            self.calls.clear()
            end=self.finish_run(self.launch(request_id=uuid.uuid4().hex,test_stage="output_filter",keep_sensor_settings=keep))
            self.assertEqual(end["state"],expected,end["message"])
            self.assertNotIn("encoders",self.calls)
            if expected=="rejected":
                self.assertNotIn("output_filter",self.calls)
                self.assertIn("Run Encoders first",end["message"])
        origin=self.launch(request_id=uuid.uuid4().hex,test_stage="encoders")
        self.assertEqual(self.finish_run(origin)["state"],"completed")
        self.calls.clear()
        end=self.finish_run(self.launch(request_id=uuid.uuid4().hex,test_stage="output_filter"))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(self.calls,["preflight","output_filter","verify"])
        self.assertEqual(end["metrics"]["prerequisite_source"]["stage_sources"],{"encoders":origin.id})

    def test_separate_sensor_range_and_model_tests_supply_their_actual_sources_to_gains(self):
        self.sensor_conf=0
        recordings={}
        for key in ("encoders","output_filter","range","drive"):
            run=self.launch(test_stage=key,request_id=key)
            end=self.finish_run(run)
            self.assertEqual(end["state"],"completed",end["message"])
            recordings[key]=run.id
        self.calls.clear()
        with patch.object(flow.step_control,"_refit_model",return_value=({"qualified_for_control":True,"qualified_pwm":[45,60]},(.0005,.001))):
            end=self.finish_run(self.launch(test_stage="controller",request_id="gains"))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(self.calls,["preflight","controller","verify"])
        self.assertEqual(end["metrics"]["prerequisite_source"]["stage_sources"],recordings)

    def test_solo_model_rejects_missing_changed_or_incomplete_evidence_before_motion(self):
        end=self.finish_run(self.launch(request_id=uuid.uuid4().hex,test_stage="drive"))
        self.assertIn("Run PWM range first",end["message"])
        self.assertNotIn("range",self.calls)
        self.assertNotIn("drive",self.calls)
        origin=self.launch(request_id=uuid.uuid4().hex,test_stage="range")
        self.assertEqual(self.finish_run(origin)["state"],"completed")
        self.calls.clear()
        self.sensor_conf=0
        end=self.finish_run(self.launch(request_id=uuid.uuid4().hex,test_stage="drive"))
        self.assertIn("sensor settings",end["message"])
        self.sensor_conf=4
        path=origin.directory/"drive-range.json"
        report=json.loads(path.read_bytes())
        report["probes"].pop()
        flow._save(path,report)
        end=self.finish_run(self.launch(request_id=uuid.uuid4().hex,test_stage="drive"))
        self.assertIn("Run PWM range first",end["message"])
        self.assertNotIn("range",self.calls)
        self.assertNotIn("drive",self.calls)

    def test_standalone_gains_uses_saved_fit_without_silent_motor_pulses(self):
        origin=self.complete_baseline()
        with patch.object(flow.step_control,"_refit_model",return_value=(dict(qualified_for_control=True,qualified_pwm=[45,60]),(.0005,.001))):
            end=self.finish_run(self.launch(test_stage="controller"))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(self.calls,["preflight","controller","verify"])
        self.assertEqual(end["metrics"]["prerequisite_source"]["model_run_id"],origin.name)

    def test_local_gains_reuses_direct_model_after_verified_full_run_map_commit(self):
        folder=self.complete_baseline()
        recorded=json.loads((folder/"result.json").read_bytes())
        payload=bytearray.fromhex(PROFILE["payload_hex"])
        payload[8]=1
        active=dict(PROFILE,generation=15,payload_hex=payload.hex(),crc32=zlib.crc32(payload))
        receipt=dict(accepted=True,base_generation=14,generation=15,reason="Verified rotor map")
        metrics=recorded["metrics"]
        metrics["commissioning"]={"rotor":receipt}
        metrics["device_readback"]["generation"]=15
        metrics["measurement_profiles"]={key:[dict(drive_path="A5 direct PWM with released starts",restored=True,
            leases=1,generation=14,base_crc32=PROFILE["crc32"],crc32=PROFILE["crc32"])] for key in ("range","drive")}
        physical=dict(receipt,base=PROFILE["payload_hex"],proposed=payload.hex(),stored=payload.hex())
        flow._save(folder/"rotor-comparison.json",physical)
        flow._save(folder/"active-after.json",active)
        flow._save(folder/"result.json",recorded)
        def run():
            return SimpleNamespace(uid=UID,node=1,args={"test_stage":"controller"},guide=flow.Guide(None,test_stage="controller"),
                directory=folder.parent/("0"*32),metrics={"commissioning_basis":self.basis},active=active,
                sensor_conf=lambda:self.sensor_conf,gui_stage=lambda key:None)
        current=run()
        self.assertTrue(flow.step_control._source(current,folder)[1])
        with patch.object(flow.step_control,"_refit_model",return_value=({"qualified_for_control":True,"qualified_pwm":[45,60]},(.0005,.001))) as refit:
            flow.step_control.require_prerequisites(current)
            self.assertEqual(current.metrics["prerequisite_source"]["model_run_id"],folder.name)
            refit.assert_called_once()
            for change in ("direct","receipt","sensor","build","failed"):
                with self.subTest(change=change):
                    data=json.loads(json.dumps(recorded))
                    if change=="direct": data["metrics"]["measurement_profiles"]["drive"][0].pop("drive_path")
                    if change=="sensor": data["metrics"]["as5600"]["active_conf"]=0
                    if change=="build": data["metrics"]["commissioning_basis"]["build"]="other"
                    if change=="failed": next(s for s in data["steps"] if s["id"]=="drive")["state"]="failed"
                    flow._save(folder/"result.json",data)
                    flow._save(folder/"rotor-comparison.json",dict(physical,base=payload.hex()) if change=="receipt" else physical)
                    with self.assertRaises(flow.step_control.RangeRejected):
                        flow.step_control.require_prerequisites(run())

    def test_applied_filter_links_its_original_encoder_setup_for_local_gains(self):
        self.sensor_conf=0
        encoder=self.launch(test_stage="encoders",request_id="encoders-before-filter")
        self.assertEqual(self.finish_run(encoder)["state"],"completed")
        trial=self.launch(test_stage="output_filter",request_id="filter-commit")
        self.assertEqual(self.finish_run(trial)["state"],"completed")
        folder=trial.directory
        recorded=json.loads((folder/"result.json").read_bytes())
        from as5600_trial import with_preference,decision
        payload=with_preference(bytes.fromhex(PROFILE["payload_hex"]))
        active=dict(PROFILE,generation=15,payload_hex=payload.hex(),crc32=zlib.crc32(payload))
        runs=[]
        for repeat in (1,2):
            for mode,rms in (("baseline",.5),("trial",.25)):
                runs.append(dict(mode=mode,kind="rest",direction=0,repeat=repeat,usable=True,
                    raw_rate_hz=100,angle_rate_hz=100,raw_rms_counts=rms,rotor_center_counts=100,raw_center_counts=100))
                for sign in (-1,1):
                    runs.append(dict(mode=mode,kind="reverse",direction=sign,repeat=repeat,usable=True,
                        settled_error_counts=.1,lag_raw_earliest_ms=0,lag_angle_earliest_ms=0,
                        lag_raw_latest_ms=1,lag_angle_latest_ms=1))
        self.assertEqual(decision(runs)[0],"qualified")
        metrics=recorded["metrics"]
        metrics["as5600"].update(state="applied",baseline_conf=0,trial_conf=4,active_conf=4,generation=15,runs=runs,
            filter_commit=dict(tx=1,filter_only=True,before_generation=14,before_crc32=PROFILE["crc32"],crc32=active["crc32"]))
        metrics["device_readback"]["generation"]=15
        next(s for s in recorded["steps"] if s["id"]=="output_filter")["state"]="verified"
        flow._save(folder/"sensor-profile.json",active)
        flow._save(folder/"active-after.json",active)
        flow._save(folder/"result.json",recorded)
        def run():
            return SimpleNamespace(uid=UID,node=1,args={"test_stage":"controller"},guide=flow.Guide(None,test_stage="controller"),
                directory=folder.parent/("0"*32),metrics={"commissioning_basis":self.basis},active=active,
                sensor_conf=lambda:4,gui_stage=lambda key:None)
        with patch.object(flow.step_control,"_saved_model",return_value=(folder,{"qualified_for_control":True,"qualified_pwm":[45,60]},(.0005,.001))):
            current=run()
            flow.step_control.require_prerequisites(current)
            self.assertEqual(current.metrics["prerequisite_source"]["stage_sources"]["encoders"],encoder.id)
            for change in ("trial","commit","parent"):
                with self.subTest(change=change):
                    data=json.loads(json.dumps(recorded))
                    if change=="trial": data["metrics"]["as5600"]["runs"][0]["usable"]=False
                    if change=="commit": data["metrics"]["as5600"]["filter_commit"]["before_crc32"]+=1
                    if change=="parent": data["metrics"]["prerequisite_source"]["stage_sources"]["encoders"]="f"*32
                    flow._save(folder/"result.json",data)
                    with self.assertRaises(flow.step_control.RangeRejected):
                        flow.step_control.require_prerequisites(run())
            flow._save(folder/"result.json",recorded)
            failed=json.loads((encoder.directory/"result.json").read_bytes())
            next(s for s in failed["steps"] if s["id"]=="encoders")["state"]="failed"
            flow._save(encoder.directory/"result.json",failed)
            with self.assertRaisesRegex(flow.step_control.RangeRejected,"did not pass"):
                flow.step_control.require_prerequisites(run())

    def test_archive_failure_before_filter_measurement_preserves_the_qualified_prefix(self):
        import csv
        from calibration_motion import CSV_FIELDS
        source=self.complete_baseline()
        attempt=self.launch(test_stage="output_filter",request_id="filter-boundary")
        self.assertEqual(self.finish_run(attempt)["state"],"completed")
        folder=attempt.directory
        saved=json.loads((folder/"result.json").read_bytes())
        # Reproduce the older archive format that this narrow recovery recognizes.
        saved["steps"]=saved.pop("execution_steps")
        saved.update(state="failed",current_stage="output_filter",
            message="[WinError 5] Access is denied: "+repr(str(folder/"wizard-progress.tmp"))+" -> "+repr(str(folder/"wizard-progress.json")))
        saved["metrics"].pop("as5600")
        saved["metrics"]["selected_stage_sensor_conf"]=4
        saved["metrics"]["profile_decision"]="Previous profile retained and verified."
        for row in saved["steps"]:
            if row["id"]=="output_filter": row.update(state="failed",fraction=0,detail=saved["message"])
            if row["id"]=="verify": row.update(state="not_run",fraction=0)
        flow._save(folder/"result.json",saved)
        with (folder/"samples.csv").open("w",newline="") as stream:
            csv.writer(stream).writerow(CSV_FIELDS)
        self.calls.clear()
        end=self.finish_run(self.launch(start_stage="rotor",request_id="continue-after-archive-error"))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(end["metrics"]["prerequisite_source"]["run_id"],source.name)
        self.assertEqual(end["metrics"]["unmeasured_prerequisite_attempts"][0]["run_id"],folder.name)
        self.assertEqual(self.calls,["preflight","rotor","returns","verify"])
        # The failed attempt itself stays failed; only the verified earlier evidence is used.
        self.assertEqual(json.loads((folder/"result.json").read_bytes())["state"],"failed")
        latest=self.session.calibration_run
        self.assertTrue(flow.step_control._unmeasured_filter_archive_failure(latest,folder,saved,4))
        for change in ("sensor","measurement","preparation","result","other_error","nonzero_progress","release"):
            with self.subTest(change=change):
                wrong=json.loads(json.dumps(saved))
                if change=="sensor": wrong["metrics"]["selected_stage_sensor_conf"]=0
                if change=="measurement": wrong["metrics"]["measurement_profiles"]={"output_filter":[{}]}
                if change=="preparation": wrong["metrics"]["stage_preparation"]={"output_filter":[{}]}
                if change=="result": wrong["metrics"]["as5600"]={"state":"failed"}
                if change=="other_error": wrong["message"]="Encoder acquisition failed"
                if change=="nonzero_progress": wrong["steps"][1]["fraction"]=.1
                if change=="release": wrong["metrics"]["device_readback"]["torque"]=1
                self.assertFalse(flow.step_control._unmeasured_filter_archive_failure(latest,folder,wrong,4))
        with (folder/"samples.csv").open("a",newline="") as stream:
            csv.writer(stream).writerow(["output-filter",*([0]*(len(CSV_FIELDS)-1))])
        self.assertFalse(flow.step_control._unmeasured_filter_archive_failure(latest,folder,saved,4))

    def test_sensor_filter_continues_without_repeating_qualified_encoders(self):
        source=self.complete_baseline()
        end=self.finish_run(self.launch(start_stage="output_filter"))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(self.calls,["preflight","output_filter","range","drive","controller","rotor","returns","verify"])
        previous=end["metrics"]["prerequisite_steps"]
        self.assertEqual([s["id"] for s in previous],["encoders"])
        self.assertEqual(previous[0]["source_run"],source.name)
        self.assertTrue(previous[0]["tasks"])

    def test_model_continues_without_remeasuring_the_qualified_range(self):
        source=self.complete_baseline()
        end=self.finish_run(self.launch(start_stage="drive"))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(self.calls,["preflight","drive","controller","rotor","returns","verify"])
        previous={s["id"]:s for s in end["metrics"]["prerequisite_steps"]}
        self.assertEqual(set(previous),{"encoders","output_filter","range"})
        self.assertTrue(all(s["source_run"]==source.name for s in previous.values()))
        self.assertTrue(previous["range"]["facts"])

    def test_continuation_cannot_import_an_incompatible_prefix_as_passed(self):
        self.complete_baseline()
        self.basis["build"]="replacement-build"
        end=self.finish_run(self.launch(start_stage="drive"))
        self.assertEqual(end["state"],"rejected")
        self.assertEqual(self.calls,["preflight","interrupted_readback"])
        self.assertNotIn("prerequisite_steps",end["metrics"])

    def test_supported_mounted_returns_run_only_returns_and_readback(self):
        self.complete_baseline()
        end=self.finish_run(self.launch(start_stage="returns",fixture="mounted",supported_load=True,radius_counts=18))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(end["fixture"],"mounted")
        self.assertEqual(self.calls,["preflight","returns","verify"])

    def test_insufficient_range_stops_before_controller_or_profile_write(self):
        self.complete_baseline()
        self.bad_range=True
        self.finish_run(self.launch(test_stage="range",request_id="failed-range"))
        self.calls.clear()
        with patch.object(flow.profiles,"commit_candidate") as commit:
            end=self.finish_run(self.launch(start_stage="controller"))
            commit.assert_not_called()
        self.assertEqual(end["state"],"rejected",end["message"])
        self.assertEqual(self.calls,["preflight","interrupted_readback"])
        self.assertIn("measured again",end["message"])
        self.assertEqual(end["metrics"]["device_readback"]["generation"],14)

    def test_rejected_rotor_stops_before_output_mapping_and_returns(self):
        self.complete_baseline()
        self.bad_coverage=True
        end=self.finish_run(self.launch(start_stage="rotor",full_turn_output=True))
        self.assertEqual(end["state"],"rejected",end["message"])
        self.assertEqual(self.calls,["preflight","rotor","interrupted_readback"])
        self.assertEqual({s["id"]:s["state"] for s in end["steps"]}["returns"],"not_run")

    def test_individual_rotor_does_not_run_following_stages(self):
        end=self.finish_run(self.launch(test_stage="rotor"))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(self.calls,["preflight","rotor","verify"])

    def test_modern_rotor_standalone_and_sequence_reuse_the_full_run_model(self):
        from calibration.tests.test_controller import measured_motor
        from rotor_acquisition import measurement_gains
        from test_profile_schemas import extended
        model=dict(measured_motor(),status="fitted",qualified_for_control=True,improved=11,levels=11)
        # This mocked fit must cover the same duties as prepare_drive_range;
        # the real fit rejects validation levels outside its measured schedule.
        model["qualified_pwm"]=[45,60]
        model["validation"]=[dict(model["validation"][0],level=level) for level in range(45,61)]
        periods=(.0005,.001)
        captures=[]
        def modern_preflight(run):
            self.preflight(run)
            from rotor_acquisition import supports_prior_measurement
            payload=extended()
            run.active.update(payload_hex=payload.hex(),crc32=zlib.crc32(payload),loaded_output_sweep=True)
            run.metrics["rotor_firmware_identity"]=dict(run_id=run.id,uid=run.uid,id=run.node,
                build_id="8329aef5be0d28f6b5aa5114cabdb4d3",board=1,motor=1,output=2,timed=2,clock=6_000_000)
            flow._save(run.directory/"active-before.json",run.active)
            run.rotor_first=supports_prior_measurement(run)
            self.assertTrue(run.rotor_first)
            run.guide.use_rotor_first()
        def record_model(run,*args):
            self.record_drive_model(run,*args)
            run.metrics["motor_model"]=run.drive_model=dict(model)
            run.drive_periods=periods
        def rotor(run):
            self.calls.append("rotor")
            temporary=bytearray.fromhex(run.active["payload_hex"])
            temporary[6:8]=bytes((0,1))
            record={}
            measurement_gains(run,temporary,record)
            captures.append(record)
            run.metrics["rotor_coverage"]={"passed":True}
        self.enterContext(patch.object(flow.Run,"preflight",modern_preflight))
        self.enterContext(patch.object(flow.Run,"record_drive_model",record_model))
        self.enterContext(patch.object(flow.Run,"sample_periods",return_value=periods))
        self.enterContext(patch.object(commissioning,"qualify_rotor",side_effect=rotor))
        original=self.complete_baseline()
        # The physical measurements preceding an interrupted rotor capture are reusable.
        previous=json.loads((original/"result.json").read_bytes())
        previous.update(state="failed",current_stage="rotor")
        previous["metrics"]["profile_decision"]="Previous profile retained and verified."
        next(s for s in previous["steps"] if s["id"]=="rotor")["state"]="failed"
        flow._save(original/"result.json",previous)
        with patch.object(flow.step_control,"_refit_model",return_value=(dict(model),periods)) as refit:
            result=self.finish_run(self.launch(test_stage="rotor",request_id="repeat-rotor"))
        self.assertEqual(result["state"],"completed",result["message"])
        self.assertEqual(self.calls,["preflight","rotor","verify"])
        self.assertEqual(refit.call_args.args[1],original)
        self.assertEqual(captures[0],captures[1])
        self.assertNotEqual(captures[1]["acquisition_gains"],list(extended()[2:5]))
        source=result["metrics"]["prerequisite_source"]
        self.assertEqual(source["stages"],["encoders","output_filter","range","drive"])
        self.assertEqual(set(source["stage_sources"].values()),{original.name})
        self.assertEqual(source["model_run_id"],original.name)
        for case in ("uid","firmware","failed-drive"):
            with self.subTest(case=case):
                bad=json.loads(json.dumps(previous))
                if case=="uid":
                    bad["uid"]="ff"*12
                elif case=="firmware":
                    bad["metrics"]["commissioning_basis"]["build"]="different-build"
                else:
                    next(s for s in bad["steps"] if s["id"]=="drive")["state"]="failed"
                flow._save(original/"result.json",bad)
                self.calls.clear()
                result=self.finish_run(self.launch(test_stage="rotor",request_id=case))
                self.assertEqual(result["state"],"rejected",result["message"])
                self.assertEqual(self.calls,["preflight","interrupted_readback"])

        # Starting a sequence at Rotor recalculates its entire tail after reading
        # the actual owner's build; a similarly named single-test request stops at readback.
        import precision_commissioning
        flow._save(original/"result.json",previous)
        self.calls.clear()
        def precision(run,key):
            self.assertEqual(run.metrics["prerequisite_source"]["model_run_id"],original.name)
            self.calls.append(key)
            run.metrics[key]=dict(state="retained",reason="Measured profile retained.")
        with patch.object(flow.step_control,"_refit_model",return_value=(dict(model),periods)), \
                patch.object(precision_commissioning,"qualify",side_effect=precision):
            result=self.finish_run(self.launch(start_stage="rotor",full_turn_output=True,request_id="continue-from-rotor"))
        self.assertEqual(result["state"],"completed",result["message"])
        expected=["preflight","rotor","controller","observer","trajectory_feedforward","output_map","returns","verify"]
        self.assertEqual(self.calls,expected)
        self.assertEqual([s["id"] for s in result["steps"]],expected)
        self.assertEqual(result["test_plans"]["rotor"],["rotor"])

    def test_individual_success_cannot_qualify_a_missing_commissioning_prefix(self):
        self.finish_run(self.launch(test_stage="encoders",request_id="diagnostic"))
        self.calls.clear()
        end=self.finish_run(self.launch(start_stage="rotor"))
        self.assertEqual(self.calls,["preflight","interrupted_readback"])
        self.assertEqual(end["state"],"rejected")
        self.assertIn("Start calibration from Preflight",end["message"])
        self.assertEqual(next(s["state"] for s in end["steps"] if s["id"]=="rotor"),"rejected")

    def test_successful_independent_encoder_check_preserves_exact_qualified_chain(self):
        parent=self.complete_baseline()
        independent=self.launch(test_stage="encoders",request_id="remeasure")
        self.finish_run(independent)
        self.calls.clear()
        end=self.finish_run(self.launch(start_stage="rotor",request_id="old-foundation"))
        self.assertEqual(end["state"],"completed",end["message"])
        source=end["metrics"]["prerequisite_source"]
        self.assertEqual(source["run_id"],parent.name)
        self.assertEqual(source["confirming_runs"],{"encoders":independent.directory.name})
        self.assertEqual(self.calls,["preflight","rotor","returns","verify"])

    def test_newer_bad_encoder_result_or_changed_settings_block_older_green(self):
        self.complete_baseline()
        independent=self.launch(test_stage="encoders",request_id="remeasure")
        self.finish_run(independent)
        folder=independent.directory
        original=json.loads((folder/"result.json").read_bytes())
        saved=json.loads((folder/"active-after.json").read_bytes())
        for case in ("failed","sensor","generation","release","native","firmware","readback"):
            with self.subTest(case=case):
                recorded=json.loads(json.dumps(original))
                after=dict(saved)
                if case=="failed": next(s for s in recorded["steps"] if s["id"]=="encoders")["state"]="failed"
                if case=="sensor": recorded["metrics"]["encoder_health"]["sensors"]["output"]["conf"]+=1
                if case=="generation": after["generation"]+=1
                if case=="release": recorded["metrics"]["device_readback"]["torque"]=1
                if case=="native": recorded["metrics"]["commissioning_basis"]["native_settings"]="modified"
                if case=="firmware": recorded["metrics"]["commissioning_basis"]["build"]="another-build"
                flow._save(folder/"result.json",recorded)
                flow._save(folder/"active-after.json",after)
                if case=="readback": (folder/"active-after.json").unlink()
                self.calls.clear()
                end=self.finish_run(self.launch(start_stage="rotor",request_id=case))
                self.assertEqual(end["state"],"rejected",end["message"])
                self.assertEqual(self.calls,["preflight","interrupted_readback"])

    def test_later_failure_does_not_block_an_earlier_stage_and_a_newer_good_sensor_check_wins(self):
        origin=self.complete_baseline()
        self.bad_coverage=True
        self.finish_run(self.launch(test_stage="rotor",request_id="rotor-fail"))
        self.bad_coverage=False
        with patch.object(flow.step_control,"_refit_model",return_value=(dict(qualified_for_control=True,qualified_pwm=[45,60]),(.0005,.001))):
            self.calls.clear()
            end=self.finish_run(self.launch(test_stage="controller",request_id="independent-gains"))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(self.calls,["preflight","controller","verify"])
        self.assertEqual(end["metrics"]["prerequisite_source"]["model_run_id"],origin.name)
        failed=self.launch(test_stage="encoders",request_id="failed-sensor")
        self.finish_run(failed)
        data=json.loads((failed.directory/"result.json").read_bytes())
        next(s for s in data["steps"] if s["id"]=="encoders")["state"]="failed"
        flow._save(failed.directory/"result.json",data)
        passed=self.launch(test_stage="encoders",request_id="confirmed-sensors")
        self.finish_run(passed)
        self.calls.clear()
        with patch.object(flow.step_control,"_refit_model",return_value=(dict(qualified_for_control=True,qualified_pwm=[45,60]),(.0005,.001))):
            end=self.finish_run(self.launch(test_stage="controller",request_id="try-gains"))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(end["metrics"]["prerequisite_source"]["confirming_runs"]["encoders"],passed.id)

    def test_archived_model_poles_without_physical_controller_evidence_do_not_unlock_rotor(self):
        folder=self.complete_baseline()
        (folder/"controller-standing.json").unlink()
        end=self.finish_run(self.launch(start_stage="rotor",request_id="unchecked-controller"))
        self.assertEqual(end["state"],"rejected")
        self.assertEqual(self.calls,["preflight","interrupted_readback"])

    def test_native_fingerprint_covers_overload_and_current_gains_but_excludes_the_live_goal(self):
        with tempfile.TemporaryDirectory() as temp:
            from pathlib import Path
            run=SimpleNamespace(args=dict(test_stage='encoders'),directory=Path(temp),stage='encoders',
                session=self.session,node=1,uid=UID,metrics={})
            self.session.devices[1].update(clock=6_000_000,max_profile_schema=3)
            regs=bytearray(71)
            with patch.object(flow.device,'read_registers',return_value=b'SF\1\0'+bytes(12)+bytes(range(16))):
                flow.step_control.record_basis(run,regs)
                original=dict(run.metrics['commissioning_basis'])
                regs[42]=20
                flow.step_control.record_basis(run,regs)
                self.assertEqual(original,run.metrics['commissioning_basis'])
                for address in (16,26,35,39,48,50,53):
                    regs[address]=1
                    flow.step_control.record_basis(run,regs)
                    self.assertNotEqual(original,run.metrics['commissioning_basis'])
                    regs[address]=0

    def test_firmware_configuration_profile_and_order_must_match(self):
        path=self.complete_baseline()
        result=json.loads((path/"result.json").read_bytes())
        saved=json.loads((path/"active-after.json").read_bytes())
        for index,change in enumerate(("build","controls","sensor","basis-missing","profile","order","model","controller","scope","resume")):
            with self.subTest(change=change):
                recorded=json.loads(json.dumps(result))
                stored=dict(saved)
                if change=="build": recorded["metrics"]["commissioning_basis"]["build"]="different"
                if change=="controls": recorded["metrics"]["commissioning_basis"]["native_settings"]="other"
                if change=="basis-missing": recorded["metrics"].pop("commissioning_basis")
                if change=="sensor": recorded["metrics"]["as5600"]["active_conf"]+=1
                if change=="profile": stored["generation"]+=1
                if change=="order": recorded["steps"]=list(reversed(recorded["steps"]))
                if change=="model": recorded["metrics"]["motor_model"]["qualified_for_control"]=False
                if change=="controller": recorded["metrics"]["controller_tuning"]["baseline_worst_discrete_pole"]=1.1
                if change=="scope": recorded["test_stage"]="controller"
                flow._save(path/"result.json",recorded)
                flow._save(path/"active-after.json",stored)
                args=(dict(resume_drive_run=path.name,keep_sensor_settings=True) if change=="resume"
                      else dict(start_stage="rotor"))
                end=self.finish_run(self.launch(request_id=f"mismatch-{index}",**args))
                self.assertEqual(end["state"],"rejected")
                self.assertEqual(self.calls,["preflight","interrupted_readback"])
                self.calls.clear()

    def test_output_suffix_requires_explicit_clearance_and_runs_returns(self):
        self.complete_baseline()
        with self.assertRaises(ValueError):
            validate_request(self.args(start_stage="output_map"),UID)
        end=self.finish_run(self.launch(start_stage="output_map",full_turn_output=True))
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(self.calls,["preflight","output_map","returns","verify"])

    def test_incompatible_fixture_and_conflicting_launch_are_rejected_before_any_motion(self):
        invalid=[
            dict(start_stage="rotor",test_stage="rotor"),
            dict(start_stage="rotor",output_only=True,full_turn_output=True),
            dict(start_stage="fixed_output"),
            dict(start_stage="rotor",fixture="mounted",radius_counts=20,supported_load=True),
            dict(start_stage="output_map",full_turn_output=True,loaded_output=True,load_mass_g=200,
                 pulley_radius_mm=30,release_supported=True),
            dict(start_stage="returns",fixture="mounted",radius_counts=20),
            dict(start_stage="unknown"),dict(start_stage=[]),
        ]
        for options in invalid:
            with self.subTest(options=options),self.assertRaises(ValueError):
                self.launch(**options)
        self.assertFalse(self.calls)
        self.assertFalse(hasattr(self.session,"calibration_run"))

    def test_manual_mode_waits_before_first_and_each_following_physical_operation(self):
        self.complete_baseline()
        run=self.launch(start_stage="returns",step_mode="manual")
        for current,expected in (("preflight",["preflight"]),("returns",["preflight","returns"])):
            deadline=time.monotonic()+4
            while time.monotonic()<deadline:
                state=flow.status(self.session)
                pending=state.get("waiting_step")
                if pending and pending["stage"]==current:
                    break
                if state["state"]!="running":
                    self.fail(state.get("message"))
                time.sleep(.01)
            else:
                self.fail(f"Missing {current} checkpoint")
            self.assertEqual(self.calls,expected)
            self.assertTrue(pending["can_continue"])
            flow.execute(self.session,"calibrate_step",{**pending,"action":"continue"})
        self.assertEqual(self.finish_run(run)["state"],"completed")
        self.assertEqual(self.calls,["preflight","returns","verify"])

    def test_fresh_returns_after_firmware_update_does_not_import_old_model_or_passes(self):
        folder=self.complete_baseline()
        original=(folder/'result.json').read_bytes()
        self.basis['build']='new-firmware-048'
        for option in ('test_stage','start_stage'):
            with self.subTest(option=option):
                self.calls.clear()
                end=self.finish_run(self.launch(**{option:'returns','chain_id':folder.name,'request_id':option+'-returns'}))
                self.assertEqual(end['state'],'completed',end['message'])
                self.assertEqual(self.calls,['preflight','returns','verify'])
                fresh=end['metrics']['installed_profile_assessment']
                self.assertEqual(fresh['commissioning_basis']['build'],'new-firmware-048')
                self.assertEqual(fresh['profile']['crc32'],PROFILE['crc32'])
                self.assertEqual(fresh['output_sensor_configuration'],self.sensor_conf)
                self.assertEqual(fresh['imported_stages'],[])
                self.assertNotIn('prerequisite_source',end['metrics'])
                self.assertNotIn('motor_model',end['metrics'])
                self.assertEqual([s['id'] for s in end['steps']],['returns'] if option=='test_stage' else ['preflight','returns','verify'])
                self.assertEqual((folder/'result.json').read_bytes(),original)
        self.calls.clear()
        dependent=self.finish_run(self.launch(start_stage='rotor',chain_id=folder.name,request_id='new-firmware-rotor'))
        self.assertEqual(dependent['state'],'rejected')
        self.assertEqual(self.calls,['preflight','interrupted_readback'])
        self.assertIn('firmware',dependent['message'])

    def test_fresh_returns_still_requires_current_released_profile_boundary(self):
        folder=self.complete_baseline()
        self.basis['build']='new-firmware-048'
        for reason in ('Servo identity or durable profile changed','Torque or motion owner changed'):
            with self.subTest(reason=reason):
                self.calls.clear()
                with patch.object(flow.step_control,'read_boundary',side_effect=ValueError(reason)):
                    end=self.finish_run(self.launch(test_stage='returns',chain_id=folder.name,request_id=reason))
                self.assertEqual(end['state'],'failed')
                self.assertEqual(self.calls,['preflight','interrupted_readback'])
                self.assertIn(reason,end['message'])

    def test_explicit_returns_center_request_is_validated_for_both_entry_routes(self):
        for route in ('test_stage','start_stage'):
            for center in (0,2527,4095):
                args=self.args(**{route:'returns','center_counts':center,'radius_counts':12})
                validate_request(args,UID)
                self.assertEqual(args['center_counts'],center)
            for center in (-1,4096,True,2527.0,'2527',None):
                with self.subTest(route=route,center=center),self.assertRaisesRegex(ValueError,'integer native count'):
                    validate_request(self.args(**{route:'returns','center_counts':center}),UID)
            for stage in ('preflight','drive','controller','rotor','output_map','verify'):
                args=self.args(**{route:stage,'center_counts':2527})
                with self.subTest(route=route,stage=stage),self.assertRaises(ValueError):
                    validate_request(args,UID)
        with self.assertRaises(ValueError):validate_request(self.args(center_counts=2527),UID)
