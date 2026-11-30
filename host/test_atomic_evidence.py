"""Transient Windows readers must not discard a completed calibration boundary."""
import json
from pathlib import Path
import tempfile
import threading
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch

from calibration_workflow import _save


def windows_error(code):
    error=PermissionError("replacement denied")
    error.winerror=code
    return error


class AtomicEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.folder=tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.path=Path(self.folder.name)/"wizard-progress.json"
        self.old={"stage":"encoders","state":"passed"}
        self.new={"stage":"output_filter","state":"running"}
        self.path.write_text(json.dumps(self.old),encoding="utf8")

    def test_transient_windows_sharing_recovers_with_complete_new_json(self):
        original=Path.replace
        for code in (5,32):
            with self.subTest(code=code):
                self.path.write_text(json.dumps(self.old),encoding="utf8")
                attempts=[]
                def replace(source,target):
                    attempts.append(source)
                    self.assertEqual(json.loads(source.read_text(encoding="utf8")),self.new)
                    self.assertEqual(json.loads(target.read_text(encoding="utf8")),self.old)
                    if len(attempts)<3:
                        raise windows_error(code)
                    return original(source,target)
                with patch.object(Path,"replace",replace), patch("calibration_workflow.time.sleep") as sleep:
                    _save(self.path,self.new)
                self.assertEqual([call.args[0] for call in sleep.call_args_list],[.02,.05])
                self.assertEqual(len(set(attempts)),1)
                self.assertEqual(json.loads(self.path.read_text(encoding="utf8")),self.new)
                self.assertFalse(list(self.path.parent.glob("*.tmp")))

    def test_persistent_error_is_bounded_and_preserves_both_documents(self):
        error=windows_error(5)
        with patch.object(Path,"replace",side_effect=error) as replace, patch("calibration_workflow.time.sleep") as sleep:
            with self.assertRaises(PermissionError) as caught:
                _save(self.path,self.new)
        self.assertIs(caught.exception,error)
        self.assertEqual(replace.call_count,5)
        self.assertEqual([call.args[0] for call in sleep.call_args_list],[.02,.05,.1,.2])
        self.assertEqual(json.loads(self.path.read_text(encoding="utf8")),self.old)
        pending=list(self.path.parent.glob("*.tmp"))
        self.assertEqual(len(pending),1)
        self.assertEqual(json.loads(pending[0].read_text(encoding="utf8")),self.new)
        self.assertIn(str(pending[0]),error.__notes__[0])

    def test_non_windows_and_other_windows_errors_do_not_retry(self):
        for error in (PermissionError("permanent permission failure"),windows_error(2)):
            with self.subTest(error=error), patch.object(Path,"replace",side_effect=error) as replace, patch("calibration_workflow.time.sleep") as sleep:
                with self.assertRaises(PermissionError) as caught:
                    _save(self.path,self.new)
                self.assertIs(caught.exception,error)
                self.assertEqual(replace.call_count,1)
                sleep.assert_not_called()

    def test_unverified_preflight_never_waits(self):
        with patch.object(Path,"replace",side_effect=windows_error(32)) as replace, patch("calibration_workflow.time.sleep") as sleep:
            with self.assertRaises(PermissionError):
                _save(self.path,self.new,retry=False)
        self.assertEqual(replace.call_count,1)
        sleep.assert_not_called()

    def test_concurrent_writers_use_distinct_complete_temporary_files(self):
        original=Path.replace
        rendezvous=threading.Barrier(2)
        names=[]
        contents=[]
        def replace(source,target):
            if source not in names:
                names.append(source)
                contents.append(json.loads(source.read_text(encoding="utf8")))
                rendezvous.wait(timeout=5)
            return original(source,target)
        with patch.object(Path,"replace",replace), ThreadPoolExecutor(max_workers=2) as pool:
            jobs=[pool.submit(_save,self.path,value) for value in (self.old,self.new)]
            for job in jobs:
                job.result(timeout=10)
        self.assertEqual(len(set(names)),2)
        self.assertCountEqual(contents,[self.old,self.new])
        self.assertIn(json.loads(self.path.read_text(encoding="utf8")),(self.old,self.new))
        self.assertFalse(list(self.path.parent.glob("*.tmp")))

    def test_invalid_json_does_not_touch_existing_evidence(self):
        with self.assertRaises(ValueError):
            _save(self.path,{"value":float("nan")})
        self.assertEqual(json.loads(self.path.read_text(encoding="utf8")),self.old)
        self.assertFalse(list(self.path.parent.glob("*.tmp")))


if __name__=="__main__":
    unittest.main()
