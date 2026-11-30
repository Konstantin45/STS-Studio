"""Wire contract for the opt-in loaded output-encoder segment."""
import io
import json
from pathlib import Path
import struct
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import device
from calibration_motion import Motion
from loaded_output_sweep import LoadedOutputSweep


class LoadedOutputSweepTests(unittest.TestCase):
    def setUp(self):
        self.uid = bytes(range(12))
        caps = bytearray(40)
        caps[:4] = b'SC\1\0'
        caps[4:16] = self.uid
        caps[20:23] = bytes((1, 1, 2))
        caps[35], caps[38] = 5, 63
        self.caps = caps
        session = SimpleNamespace(selected=5, serial=object(), closed=threading.Event(), lock=threading.RLock())
        run = SimpleNamespace(node=5, session=session, uid=self.uid.hex(), stop=threading.Event(),
                              lo=400, hi=525, cap=50)
        self.segment = LoadedOutputSweep(run, io.StringIO())
        self.commands = []
        self.extended_active = 1
        self.status = bytearray(32)
        self.status[:3] = b'SM\1'
        self.enterContext(patch.object(device, 'read_registers', side_effect=self.read))
        self.enterContext(patch.object(device, 'send_write', side_effect=self.write))

    def read(self, port, node, address, length):
        self.assertEqual(node, 5)
        if address == 0xA2:
            return bytes(self.caps)
        if (address, length) == (40, 1):
            return b'\0'
        self.assertEqual(address, 0xA5)
        return bytes(self.status) + (bytes((self.extended_active,)) if length == 33 else b'')

    def write(self, port, node, address, packet, *, guard_readback):
        self.assertTrue(guard_readback)
        self.assertEqual((node, address), (5, 0xA5))
        op = packet[0]
        self.commands.append(op)
        self.status[4:8] = packet[1:5]
        if op == 6:
            self.assertEqual(packet[5:], self.uid + struct.pack('<HHB', 400, 525, 50))
            self.status[10] = 1
            struct.pack_into('<HH', self.status, 20, 451, 776)
        elif op == 5:
            self.status[10] = 4
        else:
            self.fail(f"Unexpected opcode {op}")

    def test_readback_and_stop_use_the_same_lease(self):
        with self.segment as segment:
            self.assertEqual((segment.origin, segment.raw_origin), (451, 776))
            with self.assertRaisesRegex(ValueError, 'position moves only'):
                segment._command(b'\x03', 3)
        self.assertEqual(self.commands, [6, 5])

    def test_unconfirmed_accepted_arm_releases(self):
        self.extended_active = 0
        with self.assertRaisesRegex(ValueError, 'did not confirm'):
            with self.segment:
                self.fail('unconfirmed lease was exposed')
        self.assertEqual(self.commands, [6, 5])

    def test_old_firmware_or_different_hardware_rejected_before_arm(self):
        for field in (4, 20, 21, 22, 35, 38):
            with self.subTest(field=field):
                self.caps[field] ^= 32
                with self.assertRaisesRegex(ValueError, 'does not advertise'):
                    with self.segment:
                        self.fail('unsupported unit was exposed')
                self.caps[field] ^= 32
        self.assertEqual(self.commands, [])

    def endpoint(self, *, gap=6 * 1380, reference=6, native=494, rotor_delta=0, saturated=0,
                 bias=0, age=0, counter_error=0, spaced=True, jitter=0, planned=500, present=None):
        raw = bytearray(70)
        raw[:4] = b'DS\2\0'
        times = [((1 << 32) - 780000 + i * 80000) & device.MASK for i in range(15)]
        end = times[-1]
        clock = (end + 2500 + age) & device.MASK
        fields = [device.TICK_HZ, clock, 180, counter_error, (end + 2000) & device.MASK, 3000,
                  90, 0, (end + 1500) & device.MASK, 6000, 1000, native << 16, 500, 0]
        struct.pack_into('<14I', raw, 4, *fields)
        mp = bytearray(24)
        mp[:7] = b'MP\1\0' + bytes((1, 1, saturated))
        struct.pack_into('<iii', mp, 8, gap, bias, reference)
        regs = bytearray(13)
        struct.pack_into('<H', regs, 0, native if present is None else present)
        struct.pack_into('<H', regs, 11, planned)
        self.segment.origin = self.segment.raw_origin = 500
        self.segment.errors = dict(motor_errors=0, output_errors=0)
        rows = [dict(tick=t,motor_tick=t if spaced else 0,output_tick=t,
                     rotor=1000 + rotor_delta * (i == 1),native=native + (jitter if i % 2 else 0),
                     applied_pwm=30) for i,t in enumerate(times)]
        packets = {0xA8: mp, 56: regs, 0xA1: raw}
        with patch.object(self.segment, 'read', side_effect=lambda a,n: bytes(packets[a])):
            return self.segment.settled(rows, 500)

    def test_independent_motor_endpoint_permits_static_output_deflection(self):
        self.assertTrue(self.endpoint())  # Fixture bends by six counts; inner motor error is zero.
        self.assertTrue(self.endpoint(jitter=1))
        self.assertFalse(self.endpoint(planned=499))
        self.assertIn("planner is at 499", self.segment.settle_failure)
        self.assertFalse(self.endpoint(gap=2 * 1380))  # Four counts of motor error.
        self.assertFalse(self.endpoint(rotor_delta=400))
        self.assertFalse(self.endpoint(jitter=2))
        self.assertFalse(self.endpoint(spaced=False))
        self.assertFalse(self.endpoint(age=310_000))
        self.assertFalse(self.endpoint(saturated=1))
        self.assertFalse(self.endpoint(bias=1))

    def test_drive_monitor_receives_actual_endpoint_packet_even_when_target_missed(self):
        samples=[]
        self.segment.observe_endpoint_effort=samples.append
        self.assertFalse(self.endpoint(planned=499))
        self.assertEqual(len(samples),1)
        self.assertEqual((samples[0]["native"],samples[0]["rotor"],samples[0]["applied_pwm"]),(494,1000,0))
        self.assertEqual(samples[0]["tick"],self.segment.endpoint["tick"]+self.segment.endpoint["bracket_ticks"])
        self.assertFalse(self.endpoint(age=310000))
        self.assertEqual(len(samples),1)

    def test_raw_travel_origin_and_filtered_encoder_disagree_after_reversal(self):
        # Stationary DS2 is one count away from the native readback. The
        # controller has reached its trajectory and its small motor error is real.
        self.assertTrue(self.endpoint(native=501, present=502, reference=-2, gap=-2*1380+80))
        self.assertEqual(self.segment.endpoint["motor_error"], -80)
        self.assertEqual(self.segment.endpoint["lease_native"], 501)
        self.assertEqual(self.segment.endpoint["planned"], 500)
        self.assertFalse(self.endpoint(native=501, present=502, reference=-2, gap=1380))
        self.assertIn("motor error -4140", self.segment.settle_failure)

    def test_bare_arrival_keeps_planner_tracking_feedback_and_guard_checks(self):
        from bare_sweep import BareSweep
        self.segment=BareSweep(self.segment.run,io.StringIO())
        self.assertTrue(self.endpoint(rotor_delta=565))
        self.assertFalse(self.segment.endpoint["accepted"])  # release has not happened
        for kw in (dict(planned=499),dict(gap=0),dict(age=310000),dict(bias=16),dict(saturated=1)):
            with self.subTest(kw=kw):
                self.assertFalse(self.endpoint(**kw))
        with self.assertRaisesRegex(ValueError,"outside the armed range"):
            self.endpoint(native=399)

    def test_only_complete_healthy_stationary_endpoint_checks_can_request_different_gains(self):
        self.assertFalse(self.endpoint(saturated=1, rotor_delta=565, reference=2, gap=1201))
        self.assertEqual(self.segment.endpoint["motor_error"], 1559)
        self.assertEqual(self.segment.endpoint["failure_kind"], "effort_saturation")
        self.assertEqual(self.segment.endpoint["encoder_errors"], {"motor_errors": 0, "output_errors": 0})
        self.assertFalse(self.endpoint(rotor_delta=565))
        self.assertEqual(self.segment.endpoint["failure_kind"], "shaft_motion")
        for kw in (dict(age=310000), dict(planned=496), dict(bias=1), dict(spaced=False), dict(gap=0)):
            self.assertFalse(self.endpoint(saturated=1, **kw))
            self.assertNotIn("failure_kind", self.segment.endpoint)

    def test_failed_readback_archives_last_decision_and_specific_measurements(self):
        def movement(segment, *args, **kwargs):
            self.assertFalse(self.endpoint(planned=499))
            raise ValueError(segment.settle_failure)
        with tempfile.TemporaryDirectory() as directory, patch.object(Motion, 'move', movement):
            self.segment.run.directory = Path(directory)
            self.segment.run.metrics = {}
            with self.assertRaisesRegex(ValueError, 'planner is at 499'):
                self.segment.move(500, 24, 'rotor-1-2')
            saved = json.loads((Path(directory) / 'sweep-endpoints.jsonl').read_text())
            self.assertEqual(saved, self.segment.run.metrics['last_sweep_endpoint'])
            self.assertEqual((saved['segment'], saved['planned'], saved['accepted']), ('rotor-1-2', 499, False))

    def test_endpoint_still_checks_travel_and_sensor_health(self):
        with self.assertRaisesRegex(ValueError, 'outside the armed range'):
            self.endpoint(native=399)
        with self.assertRaisesRegex(ValueError, 'acquisition errors'):
            self.endpoint(counter_error=1)
