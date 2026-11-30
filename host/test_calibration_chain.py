import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import calibration_archive
import calibration_workflow as workflow
from guided_calibration import validate_request


class CalibrationChainTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.env=patch.dict(os.environ,{"STS_STUDIO_HOME":self.temp.name})
        self.env.start()
        self.addCleanup(self.env.stop)
        self.uid="1234567890abcdef12345678"
        self.root="a"*32
        self.folder=Path(self.temp.name)/"sts-studio"/"calibrations"/self.uid/"id-1"/self.root
        self.folder.mkdir(parents=True)
        self.record=dict(id=1,uid=self.uid,run_id=self.root,guided=True,stage="sequence",
            state="failed",start_stage=None,test_stage=None,sequence=["preflight","range","rotor","verify"],
            steps=[dict(id="preflight",state="completed",tasks={key:["verified","Measured here"]
                for key in ("identity","range","guard")}),dict(id="range",state="failed")])
        self.write()

    def write(self,record=None,name="result.json"):
        (self.folder/name).write_text(json.dumps(self.record if record is None else record),encoding="utf8")

    def run_object(self,**args):
        return workflow.Run(SimpleNamespace(serial=None),{"guided":True,**args},1,self.uid,"sequence","bare",32)

    def test_new_full_run_gets_its_own_chain_but_unrelated_local_run_does_not(self):
        run=self.run_object()
        self.assertEqual(run.chain_id,run.id)
        self.assertEqual(run.view["chain_id"],run.id)
        self.assertIsNone(self.run_object(test_stage="range").chain_id)

    def test_legacy_full_root_supports_local_and_suffix_continuation_without_motion(self):
        for args in ({"test_stage":"range"},{"start_stage":"rotor"}):
            run=self.run_object(chain_id=self.root,**args)
            self.assertEqual(run.chain_id,self.root)
            self.assertFalse(run.thread.is_alive())
            run.directory.mkdir()
            run.save_wizard_progress()
            saved=json.loads((run.directory/"wizard-progress.json").read_text())
            self.assertEqual(saved["chain_id"],self.root)
        root=Path(self.temp.name)/"sts-studio"/"calibrations"
        records=calibration_archive.list_runs(root,uid=self.uid,include_stage_results=True)
        self.assertEqual(len([r for r in records if r.get("chain_id")==self.root]),2)
        legacy=next(r for r in records if r["run_id"]==self.root)
        pre=next(s for s in legacy["chain_steps"] if s["id"]=="preflight")
        self.assertEqual(pre["tasks"]["identity"][0],"verified")
        self.assertEqual(legacy["sequence"],self.record["sequence"])

    def test_chain_must_be_a_full_root_on_the_same_device(self):
        for change in ({"uid":"other"},{"id":2},{"run_id":"b"*32},{"guided":False},
                       {"stage":"rotor"},{"test_stage":"range"},{"start_stage":"rotor"},
                       {"chain_id":"b"*32}):
            with self.subTest(change=change):
                self.write({**self.record,**change})
                with self.assertRaisesRegex(ValueError,"Preflight on this servo"):
                    self.run_object(chain_id=self.root,test_stage="range")
        self.write([])
        with self.assertRaises(ValueError):
            self.run_object(chain_id=self.root,test_stage="range")
        with self.assertRaisesRegex(ValueError,"unavailable"):
            self.run_object(chain_id="f"*32,test_stage="range")

    def test_request_rejects_invalid_chain_identifiers_before_archive_access(self):
        for value in ("../elsewhere","A"*32,"f"*31,True,None):
            with self.subTest(value=value),self.assertRaisesRegex(ValueError,"calibration chain"):
                validate_request({"guided":True,"ready":True,"uid":self.uid,"chain_id":value},self.uid)

    def test_local_preflight_starts_a_chain_for_later_individual_tests(self):
        root=workflow.Run(SimpleNamespace(serial=None),{"guided":True,"test_stage":"preflight"},
                          1,self.uid,"preflight","bare",32)
        self.assertEqual(root.chain_id,root.id)
        root.directory.mkdir()
        root.save_wizard_progress()
        for stage in ("encoders","output_filter","range","drive","rotor"):
            child=self.run_object(chain_id=root.id,test_stage=stage)
            self.assertEqual(child.chain_id,root.id)
            self.assertEqual(child.guide.visible_plan,[stage])
            self.assertFalse(child.thread.is_alive())


if __name__=="__main__":
    unittest.main()
