"""Resolver tests for explicitly validated wizard chains, without hardware."""
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import calibration_workflow as flow
import test_calibration_start_stage as fixture


class ChainInputsTests(unittest.TestCase):
    def setUp(self):
        # Reuse the physical-operation fixture, not its test cases. Request/root
        # validation is tested separately by the workflow metadata tests.
        self.fixture=fixture.SelectedStageTests("runTest")
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.chain="a"*32
        self.records={}

    def record(self,key,chain=None):
        run=self.fixture.launch(test_stage=key,request_id=key+str(len(self.records)))
        end=self.fixture.finish_run(run)
        self.assertEqual(end["state"],"completed",end["message"])
        data=json.loads((run.directory/"result.json").read_bytes())
        data["chain_id"]=chain or self.chain
        if key=="output_filter" and "encoders" in self.records:
            data["metrics"]["prerequisite_source"]={"stage_sources":{"encoders":self.records["encoders"].name}}
        flow._save(run.directory/"result.json",data)
        self.records[key]=run.directory
        return run.directory

    def current(self,stage,*,sequence=False):
        folder=next(iter(self.records.values()))
        args={"chain_id":self.chain,"start_stage" if sequence else "test_stage":stage}
        guide=flow.Guide(None,**{"start_stage" if sequence else "test_stage":stage})
        return SimpleNamespace(uid=fixture.UID,node=1,args=args,chain_id=self.chain,guide=guide,
            directory=folder.parent/("0"*32),metrics={"commissioning_basis":self.fixture.basis},active=fixture.PROFILE,
            cap=120,sensor_conf=lambda:4,gui_stage=lambda key:None)

    def test_local_prefix_supplies_new_model_and_controller_without_full_run(self):
        for key in ("encoders","output_filter","range"):
            self.record(key)
        for sequence in (False,True):
            with self.subTest(sequence=sequence):
                current=self.current("drive",sequence=sequence)
                flow.step_control.require_prerequisites(current)
                self.assertEqual(current.metrics["drive_range"]["working_pwm"],[45,60])
                self.assertEqual(current.metrics["prerequisite_source"]["stage_sources"],
                                 {key:folder.name for key,folder in self.records.items()})
        self.record("drive")
        current=self.current("controller")
        with patch.object(flow.step_control,"_refit_model",return_value=({"qualified_for_control":True,"qualified_pwm":[45,60]},(.0005,.001))):
            flow.step_control.require_prerequisites(current)
        self.assertEqual(current.metrics["prerequisite_source"]["stage_sources"],
                         {key:folder.name for key,folder in self.records.items()})
        self.assertEqual(current.drive_model["operating_pwm"],[45,60])
        # An earlier stage can be retaken after HYST/model; retain the other
        # receipts, while attributing this input to its newest accepted source.
        self.record("encoders")
        current=self.current("controller")
        with patch.object(flow.step_control,"_refit_model",return_value=({"qualified_for_control":True,"qualified_pwm":[45,60]},(.0005,.001))):
            flow.step_control.require_prerequisites(current)
        self.assertEqual(current.metrics["prerequisite_source"]["stage_sources"],
                         {key:folder.name for key,folder in self.records.items()})

    def test_worker_builds_chain_from_local_preflight_through_model(self):
        root=self.fixture.launch(test_stage="preflight",request_id="chain-root")
        end=self.fixture.finish_run(root)
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(end["chain_id"],root.id)
        origins={}
        for key in ("encoders","output_filter","range","drive"):
            run=self.fixture.launch(test_stage=key,chain_id=root.id,request_id="chain-"+key)
            end=self.fixture.finish_run(run)
            self.assertEqual(end["state"],"completed",end["message"])
            self.assertEqual(end["chain_id"],root.id)
            origins[key]=run.id
        with patch.object(flow.step_control,"_refit_model",return_value=({"qualified_for_control":True,"qualified_pwm":[45,60]},(.0005,.001))):
            run=self.fixture.launch(test_stage="controller",chain_id=root.id,request_id="chain-gains")
            end=self.fixture.finish_run(run)
        self.assertEqual(end["state"],"completed",end["message"])
        self.assertEqual(end["metrics"]["prerequisite_source"]["stage_sources"],origins)

    def test_local_future_stage_requires_the_current_chain_prefix(self):
        root=self.fixture.launch(test_stage="preflight",request_id="empty-chain")
        self.fixture.finish_run(root)
        self.fixture.complete_baseline()
        self.fixture.calls.clear()
        run=self.fixture.launch(test_stage="range",chain_id=root.id,request_id="cannot-skip")
        end=self.fixture.finish_run(run)
        self.assertEqual(end["state"],"rejected",end["message"])
        self.assertNotIn("range",self.fixture.calls)
        self.assertIn("Encoders",end["message"])

    def test_legacy_full_root_supplies_its_recorded_prefix_and_display_facts(self):
        root=self.fixture.complete_baseline()
        data=json.loads((root/"result.json").read_bytes())
        data.pop("chain_id",None)
        flow._save(root/"result.json",data)
        self.chain=root.name
        self.records["root"]=root
        current=self.current("rotor",sequence=True)
        flow.step_control.require_prerequisites(current)
        self.assertEqual(set(current.metrics["prerequisite_source"]["stage_sources"].values()),{root.name})
        self.assertTrue(current.metrics["prerequisite_steps"])
        self.assertTrue(all(row["source_run"]==root.name for row in current.metrics["prerequisite_steps"]))

    def test_mcp_schema_exposes_chain_identity(self):
        import mcp_server
        field=mcp_server.SPECS["calibrate"][1]["chain_id"]
        self.assertEqual(field["type"],"string")
        self.assertEqual(field["pattern"],"^[0-9a-f]{32}$")

    def test_foreign_history_cannot_fill_or_supersede_current_chain(self):
        self.record("encoders")
        foreign=self.fixture.complete_baseline()
        current=self.current("range")
        with self.assertRaisesRegex(flow.step_control.RangeRejected,"Hysteresis"):
            flow.step_control.require_prerequisites(current)
        self.record("output_filter")
        data=json.loads((foreign/"result.json").read_bytes())
        next(row for row in data["steps"] if row["id"]=="encoders")["state"]="failed"
        flow._save(foreign/"result.json",data)
        current=self.current("range")
        flow.step_control.require_prerequisites(current)
        sources=current.metrics["prerequisite_source"]["stage_sources"]
        self.assertNotIn(foreign.name,sources.values())
        self.assertTrue(all(row["source_run"]!=foreign.name for row in current.metrics["prerequisite_steps"]))

    def test_measured_failure_inside_chain_still_blocks_prior_pass(self):
        self.record("encoders")
        self.record("output_filter")
        failed=self.record("encoders")
        data=json.loads((failed/"result.json").read_bytes())
        next(row for row in data["steps"] if row["id"]=="encoders")["state"]="failed"
        flow._save(failed/"result.json",data)
        with self.assertRaisesRegex(flow.step_control.RangeRejected,"did not pass"):
            flow.step_control.require_prerequisites(self.current("range"))

    def test_foreign_range_and_model_cannot_feed_local_consumers(self):
        for key in ("encoders","output_filter"):
            self.record(key)
        self.record("range",chain="b"*32)
        with self.assertRaisesRegex(flow.step_control.RangeRejected,"PWM range"):
            flow.step_control.require_prerequisites(self.current("drive"))
        self.record("drive",chain="b"*32)
        with patch.object(flow.step_control,"_refit_model") as refit:
            with self.assertRaisesRegex(flow.step_control.RangeRejected,"Motor model prerequisite"):
                flow.step_control.require_prerequisites(self.current("controller"))
            refit.assert_not_called()
        current=self.current("controller")
        current.args["resume_drive_run"]=self.records["drive"].name
        with self.assertRaisesRegex(flow.step_control.RangeRejected,"motor recording lacks"):
            flow.step_control.require_prerequisites(current)


if __name__=="__main__":
    unittest.main()
