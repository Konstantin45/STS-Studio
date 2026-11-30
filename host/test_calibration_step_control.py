import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import calibration_step_control as steps
import calibration_workflow as flow
from calibration_motion import Cancelled


class ManualCalibration(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        session = SimpleNamespace(lock=threading.RLock(), serial=object(), selected=1, closed=threading.Event())
        self.run = run = flow.Run(session,{"guided":True,"step_mode":"manual"},1,"unit","sequence","bare",32)
        session.calibration_run = run
        run.directory = Path(self.folder.name)
        run.stream = (run.directory/"samples.csv").open("w",encoding="utf8",newline="")
        self.addCleanup(run.stream.close)
        run.stream.write("stage,tick\nprior,100\n")
        run.active = dict(uid="unit",generation=7,crc32=55,payload_hex=(bytes((1,1,6,24,5,12,0,0))+bytes(256)).hex())
        self.errors, self.results = [], []

    def start(self, stage, operation):
        def call():
            try:
                self.results.append(self.run.perform(stage,operation))
            except Exception as error:
                self.errors.append(error)
        self.job = threading.Thread(target=call,daemon=True)
        self.job.start()
        self.addCleanup(self.end_job)

    def end_job(self):
        self.run.stop.set()
        self.job.join(2)

    def pending(self, attempt=1):
        deadline=time.monotonic()+4
        while time.monotonic()<deadline:
            with self.run.session.lock:
                value=self.run.view.get("waiting_step",{})
                if value.get("attempt")==attempt:
                    return dict(value)
            if self.errors:
                raise self.errors[0]
            time.sleep(.01)
        self.fail("No pending checkpoint")

    def submit(self, request, action, **override):
        return flow.execute(self.run.session,"calibrate_step",{**request,"action":action,**override})

    def test_rejected_repeat_splits_samples_restores_inputs_and_cannot_continue(self):
        run = self.run
        (run.directory/"existing.json").write_text("original",encoding="utf8")
        visits=[]
        def measure():
            visits.append(run.metrics.copy())
            n=len(visits)
            evidence=run.directory/"output-map-records.csv"
            with evidence.open("x") as file:
                file.write(str(n))
            self.assertEqual("original",(run.directory/"existing.json").read_text())
            (run.directory/"existing.json").write_text(str(n))
            run.stream.write(f"range,{100+n}\n")
            run.metrics["drive_range"] = (dict(state="rejected",reason="Missing direction") if n==1
                                         else dict(state="qualified",working_pwm=[20,60]))
            return (n,20,60)
        with patch.object(steps,"read_boundary",side_effect=lambda run:dict(run.active)) as check:
            self.start("range",measure)
            first=self.pending()
            self.assertFalse(first["can_continue"])
            self.assertTrue(first["can_repeat"])
            for override in ({"stage":"other"},{"uid":"wrong"},{"token":"old"},{"run_id":"other"},{"attempt":9},{"id":2}):
                with self.assertRaises(ValueError):
                    self.submit(first,"repeat",**override)
            with self.assertRaises(ValueError):
                self.submit(first,"continue")
            self.submit(first,"repeat")
            second=self.pending(2)
            self.assertNotEqual(first["token"],second["token"])
            with self.assertRaises(ValueError):
                self.submit(first,"repeat")
            self.assertTrue(second["can_repeat"])
            self.submit(second,"repeat")
            third=self.pending(3)
            self.submit(third,"continue")
            self.job.join(3)
            self.assertEqual(check.call_count,6)
        self.assertFalse(self.errors)
        self.assertEqual(self.results,[(3,20,60)])
        self.assertEqual(visits,[{},{},{}])
        self.assertEqual((run.directory/"samples.csv").read_text().splitlines(),["stage,tick","prior,100","range,103"])
        self.assertEqual((run.directory/"attempts/range/2/samples.csv").read_text().splitlines(),["stage,tick","range,102"])
        old=run.directory/"attempts"/"range"/"1"
        self.assertEqual((old/"samples.csv").read_text().splitlines(),["stage,tick","range,101"])
        self.assertEqual((old/"output-map-records.csv").read_text(),"1")
        self.assertEqual((old/"existing.json").read_text(),"1")
        self.assertEqual(json.loads((old/"status.json").read_text())["base"],run.active)
        self.assertTrue(json.loads((old/"status.json").read_text())["superseded"])

    def test_committed_generation_disallows_repeating_and_changed_readback_aborts(self):
        run=self.run
        def model():
            run.active={**run.active,"generation":8}
            run.metrics["drive_range"]=dict(state="qualified",working_pwm=[20,60])
        with patch.object(steps,"read_boundary",side_effect=[{**run.active,"generation":8},{**run.active,"generation":9}]):
            self.start("range",model)
            request=self.pending()
            self.assertFalse(request["can_repeat"])
            with self.assertRaises(ValueError):
                self.submit(request,"repeat")
            self.submit(request,"continue")
            self.job.join(2)
        self.assertIsInstance(self.errors[0],ValueError)
        self.assertFalse(self.results)

    def test_stop_wakes_released_worker_without_new_action(self):
        with patch.object(steps,"read_boundary",return_value=self.run.active):
            self.start("preflight",lambda:None)
            request=self.pending()
            self.assertFalse(request["can_repeat"])
            flow.cancel(self.run.session)
            self.job.join(2)
            with self.assertRaises(ValueError):
                self.submit(request,"continue")
        self.assertIsInstance(self.errors[0],Cancelled)
        self.assertNotIn("waiting_step",self.run.view)

    def test_verify_completes_without_requesting_an_extra_click(self):
        run=self.run
        def verified():
            run.metrics["device_readback"]=dict(generation=7,map_percent=25)
            return 7
        with patch.object(steps,"read_boundary",return_value=run.active):
            self.assertEqual(run.perform("verify",verified),7)
        self.assertNotIn("waiting_step",run.view)
        self.assertEqual(json.loads((run.directory/"attempts/verify/1/status.json").read_text())["result"],"completed")

    def test_guard_requires_release_profile_and_idle_transaction(self):
        r=self.run
        regs=bytearray(67)
        regs[55]=1
        guard=bytearray(32)
        guard[:3]=b"SM\1"
        dual=bytearray(40)
        dual[:3]=b"DF\1"
        stat=dict(flags=0,crc32=55,generation=7)
        with patch.object(steps.profiles,"_read",return_value=r.active),patch.object(steps.profiles,"_status",return_value=stat),patch.object(
                steps.device,"read_registers",side_effect=lambda p,n,a,l:{0xa5:guard,0xa0:dual,0:regs}[a]):
            self.assertEqual(steps.read_boundary(r),r.active)
            for buffer,key,value in ((guard,10,2),(dual,9,1),(regs,40,1),(regs,65,8),(stat,"flags",8),(stat,"flags",3),(stat,"generation",8)):
                old=buffer[key]
                buffer[key]=value
                with self.assertRaises(ValueError):
                    steps.read_boundary(r)
                buffer[key]=old

    def test_automatic_continues_on_pass_and_blocks_rejection(self):
        run=self.run
        run.args.pop("step_mode")
        run.metrics["drive_range"]=dict(state="qualified",working_pwm=[20,60])
        self.assertEqual(run.perform("range",lambda:5),5)
        run.metrics["drive_range"]=dict(state="rejected",reason="No travel")
        with self.assertRaisesRegex(steps.RangeRejected,"No travel"):
            run.perform("range",lambda:None)
        self.assertNotIn("waiting_step",run.view)
        self.assertFalse((run.directory/"attempts").exists())
