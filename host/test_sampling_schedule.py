"""Presentation and archive work must not hold up an owned A5 lease."""
import io
import struct
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import calibration_workflow as flow
import studio
from bare_sweep import BareSweep
from calibration_motion import Motion, PositionLeaseExpired
from traces import Trace


def snapshot(tick=60_000):
    return b"DS\2\0"+struct.pack("<14IIIh",6_000_000,tick,12,0,tick-10,0,6,0,tick-20,0,
                                 100,20*65536+100,0,0,0,0,0)


class SamplingScheduleTests(unittest.TestCase):
    def guard(self, stream=None, cls=Motion):
        session=SimpleNamespace(serial=None,lock=threading.RLock(),trace=Trace(2048))
        run=SimpleNamespace(session=session,node=1,lo=0,hi=100,metrics={},plot_sample=Mock())
        guard=cls(run,stream or io.StringIO())
        guard.origin=guard.raw_origin=20
        guard.segment="sample"
        return guard

    def test_blocked_status_formatter_does_not_block_a5_owner(self):
        self.check_blocked_formatter(flow.wizard_evidence,"individual","state")

    def test_blocked_trace_formatter_does_not_block_sample_or_a5_owner(self):
        self.check_blocked_formatter(Trace,"view","state")

    def test_blocked_csv_export_does_not_block_sample_or_a5_owner(self):
        self.check_blocked_formatter(Trace,"csv","export")

    def check_blocked_formatter(self,target,attribute,command):
        session=studio.Session()
        self.addCleanup(session.close)
        run=flow.Run(session,{},1,"unit","returns","bare",32)
        session.calibration_run=run
        formatter_entered=threading.Event()
        finish_formatting=threading.Event()
        acknowledged=threading.Event()
        failures=[]
        guard=Motion(run,io.StringIO())
        run.lo,run.hi=0,100
        guard.origin=guard.raw_origin=20
        guard.archive_deferred=True
        guard.check=Mock()
        guard.seq=1
        reply=struct.pack("<3sBIHBBIIHHIHH",b"SM\1",0,guard.token,1,2,0,
                          10_000,1_510_000,20,20,0,0,100)
        def format_status(*args,**kwargs):
            formatter_entered.set()
            self.assertTrue(finish_formatting.wait(2))
            return {}
        def exchange(packet):
            guard.guard_io=dict(host_write_start_ns=1,host_read_end_ns=2)
            return reply
        def status():
            try:session.run(command,{"compact":True})
            except BaseException as error:failures.append(error)
        def renew():
            try:
                guard.sample("leg",25,49)
                guard._command(struct.pack("<BIH",4,guard.token,guard.seq),2)
                acknowledged.set()
            except BaseException as error:failures.append(error)
        with patch.object(target,attribute,side_effect=format_status),patch.object(
                guard,"_exchange_guard",side_effect=exchange),patch(
                "calibration_motion.device.read_calibration_snapshot",return_value=snapshot()):
            display=threading.Thread(target=status)
            display.start()
            try:
                self.assertTrue(formatter_entered.wait(1))
                owner=threading.Thread(target=renew)
                owner.start()
                try:
                    # The formatter is still explicitly blocked. No sleeps or
                    # machine-speed assumptions decide whether the lock is free.
                    self.assertTrue(acknowledged.wait(1),"status formatting held the serial-owner lock")
                finally:
                    finish_formatting.set()
                    owner.join(2)
            finally:
                finish_formatting.set()
                display.join(2)
        self.assertFalse(failures,failures)
        self.assertEqual(len(guard.sample_rows),1)

    def test_contended_publication_drops_only_ui_point_and_preserves_all_measurements(self):
        stream=io.StringIO()
        guard=self.guard(stream)
        guard.archive_deferred=True
        held=threading.Event()
        release=threading.Event()
        recorded=threading.Event()
        failures=[]
        def reader():
            with guard.session.lock:
                held.set()
                release.wait(2)
        def sample():
            try:
                guard.record(snapshot(),"leg",25,49)
                guard.record(snapshot(66_000),"leg",25,49)
                recorded.set()
            except BaseException as error:failures.append(error)
        display=threading.Thread(target=reader)
        owner=threading.Thread(target=sample)
        display.start()
        try:
            self.assertTrue(held.wait(1))
            owner.start()
            self.assertTrue(recorded.wait(1),"UI publication waited for the reader")
            self.assertEqual(guard.session.trace.count,0)
            guard.run.plot_sample.assert_not_called()
            self.assertTrue(all(t["publish_skipped"] and t["publish_lock_acquired_ns"] is None
                                for t in guard.sample_timings))
            self.assertEqual(guard.last_good_sample["tick"],66_000)
        finally:
            release.set()
            owner.join(2)
            display.join(2)
        self.assertFalse(failures,failures)
        guard.record(snapshot(72_000),"leg",25,49)
        self.assertEqual(guard.session.trace.count,1)
        guard.run.plot_sample.assert_called_once()
        self.assertFalse(guard.sample_timings[-1]["publish_skipped"])
        # Every raw timestamp remains in the complete archive, even when two
        # UI points were skipped. Nothing is interpolated or backdated.
        self.assertEqual([row[3] for row in guard.sample_rows],[60_000,66_000,72_000])
        guard.flush_samples()
        self.assertEqual([line.split(",")[3] for line in stream.getvalue().splitlines()],
                         ["60000","66000","72000"])

    def test_trace_snapshot_remains_consistent_after_source_append(self):
        trace=Trace(2)
        trace.append((60_000,59_990,100,59_980,20),output_zero=10)
        detached=trace.snapshot()
        before=detached.view()
        archived=detached.csv()
        for tick in (66_000,72_000):
            trace.append((tick,tick-10,200,tick-20,21),output_zero=10)
        self.assertEqual(detached.view(),before)
        self.assertEqual(detached.csv(),archived)
        self.assertEqual(trace.count,3)

    def test_active_samples_survive_error_without_touching_disk_before_release(self):
        active=[True]
        class Disk(io.StringIO):
            def write(self,text):
                if active[0]:raise AssertionError("filesystem write while lease active")
                return super().write(text)
        disk=Disk()
        guard=self.guard(disk)
        guard.archive_deferred=True
        guard.record(snapshot(),"leg",25,0)
        broken=bytearray(snapshot(66_000))
        struct.pack_into("<I",broken,16,1)
        with self.assertRaisesRegex(ValueError,"counters changed"):
            guard.record(bytes(broken),"leg",25,0)
        self.assertEqual(disk.getvalue(),"")
        self.assertEqual(len(guard.sample_rows),2)
        guard.release=lambda:active.__setitem__(0,False)
        guard.__exit__(ValueError,ValueError("failed acquisition"),None)
        self.assertEqual(len(disk.getvalue().splitlines()),2)
        self.assertEqual(guard.sample_rows,[])
        self.assertEqual(guard.run.metrics["sample_archive_writes"][0]["rows"],2)

    def test_bare_sweep_archives_after_immediate_released_rest(self):
        guard=self.guard(cls=BareSweep)
        guard.endpoint=None
        guard.archive_deferred=True
        guard.sample_rows=[["motion"]]
        order=[]
        guard.release=lambda:order.append("stop")
        guard.writer=SimpleNamespace(writerows=lambda rows:order.append("archive"))
        guard.endpoint={"arrived":True}
        guard.leg="rotor"
        # Use a real temporary directory for the context-managed endpoint file.
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as folder:
            guard.run.directory=Path(folder)
            guard._released_rest=lambda:order.append("released rest")
            guard.__exit__(None,None,None)
        self.assertEqual(order,["stop","released rest","archive"])

    def test_passive_reader_still_archives_immediately_and_expiry_keeps_evidence(self):
        stream=io.StringIO()
        guard=self.guard(stream)
        guard.record(snapshot(),"released","",0,passive=True)
        self.assertEqual(len(stream.getvalue().splitlines()),1)
        evidence={"token":19,"sequence":4}
        self.assertIs(PositionLeaseExpired("expired",evidence).event,evidence)
        self.assertIsNone(PositionLeaseExpired("legacy message").event)

    def test_sample_timing_separates_lock_wait_from_wire_and_publication(self):
        guard=self.guard()
        guard.check=Mock()
        with patch("calibration_motion.device.read_calibration_snapshot",return_value=snapshot()):
            guard.sample("leg",25,0)
        timing=guard.sample_timings[-1]
        names=("host_sample_start_ns","read_lock_requested_ns","read_lock_acquired_ns", "host_read_start_ns",
               "host_read_end_ns","host_buffered_ns","publish_lock_requested_ns","publish_lock_acquired_ns","host_sample_end_ns")
        values=[timing[name] for name in names]
        self.assertEqual(values,sorted(values))

    def test_live_nested_publication_resizing_uses_bounded_snapshot_then_retries(self):
        class Starts(dict):
            changed=False
            def values(self):
                for item in super().values():
                    yield item
                    if not self.changed:
                        self.changed=True
                        self["new block"]=dict(qualified=True,first_edge_delay_ms=2)
        session=SimpleNamespace(lock=threading.RLock())
        run=flow.Run(session,{},1,"unit","returns","bare",32)
        session.calibration_run=run
        run.metrics["motor_start_conditions"]=Starts({"first block":dict(qualified=True,first_edge_delay_ms=1)})
        pending=flow.status(session)
        self.assertTrue(pending["evidence_pending"])
        self.assertEqual(pending["state"],"running")
        next_poll=flow.status(session)
        self.assertNotIn("evidence_pending",next_poll)
        self.assertIn("individual_evidence",next_poll)
        with patch.object(flow.wizard_evidence,"individual",side_effect=RuntimeError("unrelated fault")):
            with self.assertRaisesRegex(RuntimeError,"unrelated fault"):
                flow.status(session)


if __name__ == "__main__":
    unittest.main()
