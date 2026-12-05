"""Report restoration is read-only and follows the selected receipt, not history order."""
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import studio
import report_selection


class SelectedReportTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.uid, self.other = "a" * 24, "b" * 24
        self.old, self.new = "1" * 32, "2" * 32
        self.flow = SimpleNamespace(status=Mock(return_value={"state": "idle"}),
                                    busy=Mock(return_value=False))
        for target, value in (("studio.session_file", self.root / "session.json"),
                              ("studio.calibration", self.flow)):
            patcher = patch(target, return_value=value)
            patcher.start()
            self.addCleanup(patcher.stop)
        patcher = patch.object(studio.Session, "poll")
        patcher.start()
        self.addCleanup(patcher.stop)
        self.saved = self.root / "selected-report.json"
        for run in (self.old, self.new):
            self.write_run(self.uid, run)

    def write_run(self, uid, run):
        directory = self.root / "calibrations" / uid / "id-1" / run
        directory.mkdir(parents=True, exist_ok=True)
        result = dict(id=1, uid=uid, run_id=run, state="completed", stage="sequence",
                      guided=True, message="Recorded result", steps=[dict(id="rotor", state="retained")])
        (directory / "result.json").write_text(json.dumps(result), encoding="utf8")
        return directory

    def session(self):
        session = studio.Session()
        self.addCleanup(session.close)
        return session

    def wait(self, session):
        deadline = time.monotonic() + 3
        while session.analysis.get("state") == "running" and time.monotonic() < deadline:
            time.sleep(.001)
        self.assertEqual(session.analysis.get("state"), "completed", session.analysis)

    def select(self, session, uid):
        session.selected = 1
        session.devices = {1: dict(id=1, uid=uid)}

    def test_restart_and_reload_keep_exact_selected_archive_and_view_options(self):
        first = self.session()
        self.select(first, self.uid)
        first.run("archive_open", dict(run_id=self.old, pwm_level=55, segment=2))
        self.wait(first)
        self.assertEqual(json.loads(self.saved.read_text())["run_id"], self.old)
        # A newer receipt exists. A new host and repeated page-state loads still
        # select the older explicit choice, without opening a device.
        with patch("calibration_archive.read_run", return_value=dict(summary={}, plots=[])) as reader:
            second = self.session()
            self.wait(second)
            self.assertEqual(reader.call_args.args[2:], (55, 2))
        for _ in range(2):
            state = second.state({})
            self.assertEqual(state["analysis"]["archive"]["run_id"], self.old)
            self.assertEqual(state["view"], "calibration")
            self.assertEqual(state["calibration"]["state"], "idle")
            self.assertIsNone(second.serial)

    def test_uid_switch_never_exposes_foreign_passes_or_substitutes_history(self):
        first = self.session()
        first.run("archive_open", dict(run_id=self.old))
        self.wait(first)
        self.select(first, self.other)
        self.assertEqual(first.state({})["analysis"], {})
        with self.assertRaises(ValueError):
            first.run("archive_open", dict(run_id=self.old))
        self.select(first, self.uid)
        self.assertEqual(first.state({})["analysis"]["archive"]["run_id"], self.old)

    def test_recorded_manual_run_replaces_old_error_and_survives_restart(self):
        session=self.session();self.select(session,self.uid)
        session.run('archive_open',dict(run_id=self.old));self.wait(session)
        path=self.root/'calibrations'/self.uid/'id-1'/self.new/'result.json'
        result=json.loads(path.read_text());result['state']='recorded'
        path.write_text(json.dumps(result),encoding='utf8')
        self.flow.status.return_value=dict(state='recorded',run_id=self.new,uid=self.uid)
        session.state({});self.wait(session)
        self.assertEqual(session.report_selection['run_id'],self.new)
        self.flow.status.return_value={'state':'idle'}
        restarted=self.session();self.wait(restarted)
        self.assertEqual(restarted.analysis['archive']['run_id'],self.new)
        self.assertEqual(restarted.analysis['archive']['outcome'],'recorded')
        self.assertIsNone(restarted.serial)

    def test_cancelled_unstarted_manual_run_preserves_independent_reports_on_restart(self):
        path=self.root/'calibrations'/self.uid/'id-1'/self.old/'result.json'
        result=json.loads(path.read_text())
        result.update(state='recorded',manual_measurement=True,manual_result=dict(
            id='fixed_output',uid=self.uid,state='recorded',profile_generation=96,
            trial_report=dict(rows=[['measured']]),plot_artifact=None))
        path.write_text(json.dumps(result))
        session=self.session();self.select(session,self.uid)
        session.run('archive_open',dict(run_id=self.old));self.wait(session)
        self.flow.status.return_value=dict(state='stopped',run_id=self.new,uid=self.uid,
            manual_measurement=True,current_stage='lever_load',manual_result=None)
        session.state({})
        self.assertEqual(session.report_selection['run_id'],self.old)
        self.assertEqual(session.manual_reports[self.uid]['fixed_output']['source_run'],self.old)
        restarted=self.session()
        self.assertEqual(restarted.manual_reports[self.uid]['fixed_output']['trial_report']['rows'],[['measured']])
        self.assertNotIn(self.other,restarted.manual_reports)

    def test_empty_cancel_cannot_replace_same_manual_test_but_partial_measurement_can(self):
        reports={};base=dict(uid=self.uid,run_id=self.old)
        record=dict(id='fixed_output',uid=self.uid,trial_report=dict(rows=[['old']]),plot_artifact=None)
        report_selection.remember_manual(reports,dict(base,manual_result=record))
        report_selection.remember_manual(reports,dict(base,run_id=self.new,
            manual_result=dict(record,trial_report=dict(rows=[]))))
        self.assertEqual(reports[self.uid]['fixed_output']['source_run'],self.old)
        report_selection.remember_manual(reports,dict(base,run_id=self.new,
            manual_result=dict(record,state='failed',trial_report=dict(rows=[['partial']]))))
        self.assertEqual(reports[self.uid]['fixed_output']['source_run'],self.new)

    def test_reset_survives_host_restart_and_suppresses_same_finished_run(self):
        first = self.session()
        self.select(first, self.uid)
        first.run("archive_open", dict(run_id=self.old))
        self.wait(first)
        self.flow.status.return_value = dict(state="completed", run_id=self.new, uid=self.uid)
        first.run("archive_reset", dict(uid=self.uid))
        self.assertEqual(first.state({})["analysis"], {})
        second = self.session()
        self.assertEqual(second.state({})["analysis"], {})
        self.assertEqual(second.report_selection["state"], "reset")
        # Reset retains all receipts; explicit selection replaces the tombstone.
        second.run("archive_open", dict(run_id=self.old))
        self.wait(second)
        self.assertEqual(second.report_selection["state"], "selected")

    def test_reset_during_restore_cannot_be_undone_by_late_worker(self):
        report_selection.save(self.saved, dict(version=1, state="selected", uid=self.uid, run_id=self.old))
        entered, release, finished = threading.Event(), threading.Event(), threading.Event()
        def delayed(*args):
            entered.set()
            self.assertTrue(release.wait(3))
            finished.set()
            return dict(summary={}, plots=[])
        before = set(threading.enumerate())
        with patch("calibration_archive.read_run", side_effect=delayed):
            session = self.session()
            self.assertTrue(entered.wait(3))
            self.assertTrue(session.state({})["analysis"]["restoring"])
            session.run("archive_reset", dict(uid=self.uid))
            release.set()
            self.assertTrue(finished.wait(3))
        # Wait for publication, not just completion of the read function.
        for worker in set(threading.enumerate()) - before:
            worker.join(3)
            self.assertFalse(worker.is_alive())
        with session.lock:
            self.assertEqual(session.analysis, {})
        self.assertEqual(report_selection.load(self.saved)["state"], "reset")

    def test_missing_or_mismatched_receipt_reports_failure_without_newest_fallback(self):
        for uid, run in ((self.uid, "9" * 32), (self.other, self.old)):
            with self.subTest(uid=uid, run=run):
                report_selection.save(self.saved, dict(version=1, state="selected", uid=uid, run_id=run))
                session = self.session()
                self.assertEqual(session.analysis["state"], "failed")
                self.assertTrue(session.analysis["restoring"])
                self.assertEqual(session.analysis["archive"]["run_id"], run)

    def test_restoration_scopes_identity_before_matching_run_identifier(self):
        self.write_run(self.other, self.old)
        report_selection.save(self.saved, dict(version=1, state="selected", uid=self.uid, run_id=self.old))
        session = self.session()
        self.wait(session)
        self.assertEqual(session.analysis["archive"]["uid"], self.uid)

    def test_reset_requires_same_uid_and_no_running_calibration(self):
        session = self.session()
        self.select(session, self.uid)
        for uid, busy in ((self.other, False), (self.uid, True)):
            self.flow.busy.return_value = busy
            with self.assertRaises(ValueError):
                session.run("archive_reset", dict(uid=uid))
        self.flow.busy.return_value = False
        self.assertFalse(self.saved.exists())

    def test_corrupt_pointer_never_selects_any_archive(self):
        self.saved.write_text('{"state":', encoding="utf8")
        session = self.session()
        self.assertEqual(session.analysis, {})
        self.assertEqual(session.report_selection, {})


if __name__ == "__main__":
    unittest.main()
