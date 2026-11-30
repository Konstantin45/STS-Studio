import io
import csv
import struct
import tempfile
import threading
import unittest
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import device
from calibration_motion import Motion, PositionLeaseExpired
from calibration_workflow import Run


class QueuedGuardWire:
    """Ordered UART writes with a Win32-like 50 ms transmit-drain poll."""
    def __init__(self, *, short=False, foreign=False):
        self.ns=1_000_000_000
        self.flushes=0
        self.instructions=[]
        self.rx=b""
        self.short,self.foreign=short,foreign

    def flush(self):
        self.flushes+=1
        self.ns+=50_000_000

    def reset_input_buffer(self):
        self.rx=b""

    def write(self, frame):
        self.instructions.append(frame[4])
        self.ns+=300_000
        if self.short:
            return len(frame)-1
        if frame[4]==3:
            if frame[5]==0xA5:
                _,self.token,self.sequence,_,duration=struct.unpack("<BIHhH",frame[6:-1])
                self.deadline=self.ns+duration*1_000_000
        else:
            self.ns+=3_700_000
            state,reason=(3,0) if self.ns<self.deadline else (4,2)
            data=struct.pack("<3sBIHBBIIHHIHH",b"SM\1",0,self.token+int(self.foreign),self.sequence,
                             state,reason,1,300_001,1000,1086,0,980,1020)
            body=bytes([frame[2],len(data)+2,0])+data
            self.rx=b"\xff\xff"+body+bytes([~sum(body)&255])
        return len(frame)

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self,size):
        result,self.rx=self.rx[:size],self.rx[size:]
        return result


class MotionGuardStatus(unittest.TestCase):
    def setUp(self):
        self.run=SimpleNamespace(session=SimpleNamespace(serial=object(),lock=threading.RLock()),node=1,
                                 lo=1600,hi=1690,metrics={})
        self.motion=Motion(self.run,io.StringIO())
        self.motion.token=23
        self.motion.origin=1651
        self.motion.arm_deadline=1_500_000
        self.motion._command=Mock()
        self.clock=0.

    def final_status(self,reason=2,*,token=23,seq=None,deadline=2_000_000,stop=None,signature=b"SM\1"):
        if stop is None:
            stop=deadline
        return struct.pack("<3sBIHBBIIHHIHH",signature,0,token,self.motion.seq if seq is None else seq,
                           4,reason,(stop+200_000)&device.MASK,deadline,1651,1736,stop,1600,1690)

    def move(self,read):
        # A host scheduling gap takes us past the observation window; the
        # final reply contains the only direct evidence of the stop reason.
        def sample(*_):
            self.clock+=1.2
            return dict(native=1651,output_raw=1736,output_tick=600_000)
        self.motion.sample=sample
        self.motion.read=read
        with patch("calibration_motion.time.monotonic",side_effect=lambda:self.clock):
            self.motion.move(1645,32,"recenter")

    def test_device_classifies_expiry_without_inferring_it_from_the_host_pause(self):
        for kwargs,retry in (({},True),({"reason":3},False),({"reason":4},False),
                             ({"token":22},False),({"seq":0},False),({"signature":b"XX\0"},False),
                             ({"deadline":72_100_000,"stop":72_000_000},False),
                             ({"deadline":2_000_000,"stop":1_999_000},False)):
            with self.subTest(**kwargs):
                self.clock=0.
                def read(*_):
                    self.reply=self.final_status(**kwargs)
                    return self.reply
                with self.assertRaises(ValueError) as caught:
                    self.move(read)
                self.assertEqual(isinstance(caught.exception,PositionLeaseExpired),retry)
                event=self.run.metrics["motion_guard_events"][-1]
                self.assertEqual(event["status_hex"],self.reply.hex())
                self.assertEqual(event["segment"],"recenter")

    def test_command_deadline_and_stop_time_survive_clock_wrap(self):
        self.motion.arm_deadline=(device.MASK-80_000)&device.MASK
        self.motion.seq=1
        reply=self.final_status(deadline=123_000,stop=123_001)
        _,event=self.motion._guard_event(reply,"position end")
        self.assertEqual(event["deadline_kind"],"command")
        self.assertEqual(event["hard_deadline_tick"],(self.motion.arm_deadline+70_500_000)&device.MASK)

    def test_empty_observation_window_keeps_its_guard_diagnostic(self):
        self.motion.sample=Mock(return_value=dict(native=1651))
        reply=bytearray(self.final_status(seq=1))
        reply[10:12]=b'\2\0'
        self.motion.read=Mock(return_value=bytes(reply))
        with patch('calibration_motion.time.monotonic',side_effect=[0,2]):
            with self.assertRaisesRegex(ValueError,'No shaft observations'):
                self.motion.move(1651,32,'empty')
        self.assertEqual(self.run.metrics['motion_guard_events'][-1]['operation'],'position end without observations')

    def test_delayed_ack_consumes_the_host_keepalive_budget(self):
        self.motion.check=Mock()
        self.motion.seq=1
        sent=b"\x02move"
        reply=bytearray(self.final_status())
        reply[10:12]=b"\x02\0"
        def read(*_):
            self.clock+=.11
            return bytes(reply)
        with patch("calibration_motion.time.monotonic",side_effect=lambda:self.clock),patch.object(
                device,"send_write"),patch.object(device,"read_registers",side_effect=read):
            Motion._command(self.motion,sent,2)
        self.assertGreaterEqual(self.clock-self.motion.last_renewal,.08)
        _,event=self.motion._guard_event(self.final_status(),"position end")
        self.assertEqual(event["previous_A5_hex"],reply.hex())
        self.assertLessEqual(event["previous_request_ns"],event["previous_reply_ns"])

    def test_foreign_owner_is_confirmed_before_any_device_wide_stop(self):
        self.motion.armed=True
        self.motion._guard_event(self.final_status(token=7),"position end")
        with patch.object(device,"read_registers",return_value=self.final_status(token=7)),patch.object(device,"send_write") as write:
            self.motion.release()
        write.assert_not_called()
        self.assertFalse(self.motion.armed)

    def test_verified_guard_exchange_removes_win32_drain_and_archives_each_pulse(self):
        packet=struct.pack("<BIHhH",3,self.motion.token,1,-60,50)
        normal=QueuedGuardWire()
        device.send_write(normal,1,0xA5,packet)
        self.assertEqual(device.read_registers(normal,1,0xA5,32)[10:12],bytes([4,2]))
        self.assertEqual(normal.flushes,1)
        device.send_write(normal,1,40,b"\0")
        self.assertEqual(normal.flushes,2)
        for wire in (QueuedGuardWire(),QueuedGuardWire(foreign=True),QueuedGuardWire(short=True)):
            with self.subTest(short=wire.short,foreign=wire.foreign),tempfile.TemporaryDirectory() as folder:
                self.run.directory=Path(folder)
                self.run.session.serial=wire
                motion=Motion(self.run,io.StringIO())
                motion.check=Mock()
                motion.token,motion.seq,motion.segment=self.motion.token,1,"threshold-60"
                with patch("calibration_motion.perf_counter_ns",side_effect=lambda:wire.ns):
                    if wire.short or wire.foreign:
                        with self.assertRaises((OSError,ValueError)):
                            motion._command(packet,3)
                        event=self.run.metrics["motion_guard_events"][-1]
                        self.assertIsNotNone(event["host_write_end_ns"])
                        self.assertEqual(event["host_read_start_ns"] is None,wire.short)
                    else:
                        response=motion._command(packet,3)
                        self.assertEqual(struct.unpack_from("<IH",response,4),(motion.token,1))
                    motion.__exit__(None,None,None)
                self.assertEqual(wire.flushes,0)
                self.assertEqual(wire.instructions,[3] if wire.short else [3,2])
                with (Path(folder)/"a5-pulse-timing.csv").open() as stream:
                    row,=csv.DictReader(stream)
                self.assertEqual((row["segment"],int(row["token"]),int(row["sequence"])),("threshold-60",motion.token,1))
                self.assertEqual(int(row["host_write_end_ns"])-int(row["host_write_start_ns"]),300_000)
                if wire.short:
                    self.assertIn("Incomplete",row["error"])
                    self.assertEqual(row["host_read_start_ns"],"")
                else:
                    self.assertEqual(int(row["host_read_end_ns"])-int(row["host_read_start_ns"]),4_000_000)

    def test_open_loop_acquisition_checks_release_before_any_corrective_pulse(self):
        import drive_range
        self.run.center=1645
        self.run.metrics['drive_range']=dict(state='qualified',levels=[50],
            probes=[dict(level=50,working=True,late_increments_motor_counts=[500]) for _ in range(4)])
        self.run.recenter=Mock()
        self.run.drive_total=2
        self.run.progress=Mock()
        self.run.check_drive_release=Mock(side_effect=ValueError("foreign owner"))
        guard=Mock(origin=1685)
        guard.excitation.side_effect=drive_range.LaunchPositionMiss("outside")
        self.run.arm=Mock(return_value=nullcontext(guard))
        with patch.object(drive_range,"prepare_launch") as prepare:
            with self.assertRaisesRegex(ValueError,"foreign owner"):
                Run.drive_level(self.run,50,[1],"block",0)
            prepare.assert_not_called()
        self.run.check_drive_release.assert_called_once_with(1600,1690)
        self.run.recenter.assert_not_called()
        guard.move.assert_not_called()
