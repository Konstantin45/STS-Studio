"""Acquisition scope and exact held-out rotor-map comparison without a servo."""
import threading
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import zlib
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

import rotor_acquisition as capture
from calibration_motion import EndpointNotSettled


class RotorAcquisitionTests(unittest.TestCase):
    def setup_run(self, percent=53, capable=True):
        self.payload = bytes((2, 1, 6, 12, 5, 7, percent, 1)) + bytes(range(256)) + bytes((3, 1, 0, 0, 0, 0, 0, 0))
        self.live = self.payload
        self.tx = None
        self.preview = False
        self.uid = '00' * 12
        port = object()
        self.run = SimpleNamespace(
            fixture="bare", active=dict(uid=self.uid, payload_hex=self.payload.hex(), generation=12, loaded_output_sweep=capable),
            start_port=port, session=SimpleNamespace(serial=port, selected=3, lock=threading.RLock()),
            node=3, uid=self.uid, tx=None, cap=110, amplitude=15, center=500, metrics={}, stop=threading.Event(),
            stream=object(), sensor_conf=Mock(return_value=0x120), check=Mock(), arm=Mock(), progress=Mock(), sweep=Mock())
        self.preview_count = self.arm_count = self.moves = 0
        self.staged_profiles, self.returned, self.failures = [], [], {}
        self.sensor_errors = 0
        self.trial_gains = [9, 4, 7]
        self.lookup = Mock(return_value=dict(gains=self.trial_gains, source_run="matched-archive"))
        self.enterContext(patch.dict(sys.modules, {"rotor_trial_gains": SimpleNamespace(select=self.lookup)}))
        self.fail_move = self.bad_receipt = False
        self.enterContext(patch.object(capture.profiles, '_identity', return_value=(bytes(12), {"loaded_output_sweep": capable})))
        self.enterContext(patch.object(capture.profiles, '_status', side_effect=lambda *args: dict(
            generation=12, crc32=zlib.crc32(self.payload), stage_tx=self.tx, flags=int(bool(self.tx)) * 3 + 8 * self.preview)))
        self.enterContext(patch.object(capture.profiles, '_read', return_value=self.run.active))
        self.enterContext(patch.object(capture.profiles, 'stage_candidate', side_effect=self.stage))
        self.enterContext(patch.object(capture.profiles, 'preview_candidate', side_effect=self.start_preview))
        self.enterContext(patch.object(capture.profiles, 'discard_candidate', side_effect=self.discard))
        self.enterContext(patch.object(capture.device, 'read_registers', side_effect=self.regs))
        self.enterContext(patch.object(capture, 'LoadedOutputSweep', side_effect=self.lease))
        self.convert = self.enterContext(patch.object(capture, 'rotor_pass', return_value=[{}]))

    def regs(self, port, node, addr, n):
        if addr == 40:
            return bytes(1)
        raw = bytearray(n)
        if addr == 0xA1:
            raw[:4] = b'DS\2\0'
            struct.pack_into('<14I', raw, 4, *[6000000, 500000, 256, self.sensor_errors, 498000, 3000,
                                               128, 0, 495000, 6000, 0, 0, 500, 0])
        elif addr == 0xA0:
            raw[:3], raw[4:9], raw[36] = b'DF\1', self.live[1:6], self.live[6]
        elif addr == 0xA8:
            raw[:4], raw[4] = b'MP\1\0', self.live[7]
        else:
            self.fail(f"Unexpected read {addr}")
        return bytes(raw)

    def stage(self, port, node, uid, generation, payload):
        self.assertEqual((uid, node, generation), (self.uid, 3, 12))
        expected = bytearray(self.payload)
        expected[6] = 0
        if payload[2:5] != self.payload[2:5]:
            expected[2:5] = bytes(self.trial_gains)
        self.assertEqual(payload, expected)
        self.tx = 77 + len(self.staged_profiles)
        self.staged = bytes(payload)
        self.staged_profiles.append(self.staged)
        return self.tx

    def start_preview(self, port, node, tx):
        self.assertEqual((self.tx, self.preview), (tx, False))
        self.preview = True
        self.live = self.staged
        self.preview_count += 1
        return dict(crc32=zlib.crc32(self.live) + self.bad_receipt, generation=12)

    def discard(self, port, node, tx, uid):
        self.assertEqual((tx, uid), (self.tx, self.uid))
        self.tx, self.live, self.preview = None, self.payload, False
        self.returned.append(self.payload)

    @contextmanager
    def lease(self, run, stream):
        self.assertEqual(self.live[6], 0)
        self.arm_count += 1
        def move(goal, speed, label, *, settling_extension_s):
            self.assertTrue(485 <= goal <= 515 and speed <= 40)
            self.assertEqual(settling_extension_s, .5)
            if self.fail_move:
                raise ValueError('motion fault')
            if label in self.failures:
                raise self.failures[label]
            self.moves += 1
            return [{"motor_raw": 10, "label": label}]
        try:
            yield SimpleNamespace(move=move, origin=504, errors={"motor_errors": 0, "output_errors": 0})
        finally:
            self.preview, self.live = False, self.payload

    def test_each_arm_previews_one_byte_then_restores_and_reads_incumbent(self):
        self.setup_run()
        rows = capture.acquire(self.run, self.payload)
        self.assertEqual((len(rows), self.arm_count, self.moves, self.preview_count), (4, 8, 32, 8))
        self.assertEqual((self.tx, self.run.tx, self.live), (None, None, self.payload))
        self.run.arm.return_value.wait_after_staging.assert_called_once_with(77)
        self.assertEqual(self.convert.call_args.args[2], 70)
        self.assertTrue(self.run.metrics["rotor_acquisition"]["profile_restored"])
        self.assertTrue(self.run.metrics["rotor_acquisition"]["sensor_settings_verified"])
        self.assertEqual(self.run.metrics["rotor_acquisition"]["verified_segments"], 8)

    def test_active_zero_strength_skips_staging_and_discard(self):
        self.setup_run(percent=0)
        capture.acquire(self.run, self.payload)
        self.assertEqual((self.arm_count, self.moves, self.preview_count, self.tx), (8, 32, 0, None))
        self.run.arm.assert_not_called()

    def test_motor_fault_or_wrong_preview_does_not_keep_preview_or_perform_comparison(self):
        self.setup_run()
        for wrong in (False, True):
            self.fail_move, self.bad_receipt = not wrong, wrong
            before = self.arm_count
            with self.assertRaisesRegex(ValueError, "preview|motion fault"):
                capture.acquire(self.run, self.payload)
            self.assertEqual(self.arm_count - before, 0 if wrong else 1)
            self.assertEqual((self.tx, self.run.tx, self.live), (None, None, self.payload))

    def test_legacy_never_issues_isolated_arm_and_reports_running_map(self):
        self.setup_run(capable=False)
        capture.acquire(self.run, self.payload)
        metadata = self.run.metrics["rotor_acquisition"]
        self.assertFalse(metadata["outer_bias_suspended"])
        self.assertIn("0.3.0", metadata["reason"])
        self.assertEqual(metadata["capture_map_percent"], 53)
        self.assertEqual((self.arm_count, self.run.sweep.call_count), (0, 8))

    def rejected(self, kind):
        return EndpointNotSettled('observed endpoint miss',
                                  dict(failure_kind=kind, tick=120000,
                                       encoder_errors=dict(motor_errors=0, output_errors=0)))

    def test_fresh_gain_trial_restarts_all_passes_and_restores_original_before_scoring(self):
        import calibration_workflow
        self.setup_run()
        self.failures["rotor-2-1"] = self.rejected("effort_saturation")
        self.convert.side_effect = lambda legs,*args: [leg[0]["label"] for leg in legs]
        def score(training, validation, incumbent):
            self.assertEqual((self.live, self.tx, self.run.tx, incumbent), (self.payload, None, None, self.payload))
            labels = [name for series in [*training,validation] for name in series]
            self.assertEqual(len(set(labels)), 32)
            self.assertTrue(all(name.startswith('rotor-trial-') and 'recenter' not in name for name in labels))
            return dict(knots=[[0,1]] * 128, direction_consistent=True, improves_both=True,
                        all_validation_bins_repeated=True)
        with tempfile.TemporaryDirectory() as directory, patch.object(capture,'held_out',side_effect=score) as folded:
            self.run.directory = Path(directory)
            candidate = calibration_workflow.Run.rotor_candidate(self.run, self.payload)
        self.assertEqual(folded.call_count, 4)
        self.assertEqual(candidate[2:6], self.payload[2:6])
        self.assertNotEqual(candidate[8:264], self.payload[8:264])
        self.assertEqual([list(p[2:5]) for p in self.staged_profiles], [[6,12,5],[9,4,7]])
        self.assertEqual(self.returned, [self.payload] * 2)
        self.lookup.assert_called_once_with(self.run, self.payload)
        rec = self.run.metrics['rotor_acquisition']
        self.assertEqual([item["verified_segments"] for item in rec["attempts"]], [2,8])
        self.assertEqual(rec["fit_recording_prefix"], "rotor-trial")
        self.assertEqual(rec["verified_segments"], 8)

    def test_no_second_gain_trial_after_quieter_profile_also_fails(self):
        self.setup_run()
        for name in ("rotor-1-1", "rotor-trial-1-1"):
            self.failures[name] = self.rejected('shaft_motion')
        with self.assertRaises(EndpointNotSettled):
            capture.acquire(self.run, self.payload)
        self.assertEqual(len(self.staged_profiles), 2)
        self.assertEqual(self.lookup.call_count, 1)
        self.assertEqual((self.live, self.run.tx), (self.payload, None))
        self.assertNotIn("fit_recording_prefix", self.run.metrics["rotor_acquisition"])

    def test_no_motion_retry_with_timeouts_sensor_faults_missing_evidence_or_discontinuous_counts(self):
        self.setup_run()
        for failure in (TimeoutError("serial read"), ValueError("encoder NACK"), self.rejected(None)):
            self.failures["rotor-1-1"] = failure
            with self.assertRaises(type(failure)):
                capture.acquire(self.run, self.payload)
            self.lookup.assert_not_called()
        self.failures["rotor-1-1"] = self.rejected("effort_saturation")
        self.lookup.return_value = None
        with self.assertRaises(EndpointNotSettled):
            capture.acquire(self.run, self.payload)
        self.lookup.return_value = dict(gains=self.trial_gains)
        self.sensor_errors = 1
        with self.assertRaisesRegex(ValueError, "encoder health"):
            capture.acquire(self.run, self.payload)
        self.assertTrue(all(p[2:5] == self.payload[2:5] for p in self.staged_profiles))

    def test_heldout_compares_actual_quantized_map_including_partial_strength_and_wrap(self):
        knots = np.zeros((128, 2), dtype=np.int64)
        knots[0] = [-4, 8]
        knots[-1] = [6, -9]
        phase = np.asarray([0, 64, 16320, 0, 64, 16320], dtype=np.int64)
        direction = np.asarray([1, 1, 1, -1, -1, -1], dtype=np.int64)
        self.assertEqual(capture._device_effort(knots, 50, phase, direction).tolist(), [2, 1, 0, -6, -3, 1])
        # The true incumbent predicts every held-out observation. An all-zero candidate loses.
        old = bytes((2, 1, 6, 12, 5, 7, 50, 1)) + knots.astype(np.int8).tobytes() + bytes(8)
        val = [dict(motor_raw=p, direction=s, effort=y) for p,s,y in zip(phase, direction, [2,1,0,-6,-3,1])]
        with patch.object(capture, 'rotor_map', return_value=dict(knots=np.zeros((128, 2)).tolist(), improves_both=True)):
            fold = capture.held_out([[]], val, old)
        self.assertEqual(fold["active_pwm_rmse"], {-1: 0, 1: 0})
        self.assertFalse(fold["improves_both"])
