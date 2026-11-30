import struct
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from diagnostics.outer_bias_ab import DiagnosticMotion, check_override, matched_origins, owned_hold
from calibration_motion import Motion, ArmUnhealthy


def receipt():
    return struct.pack('<3sBIHBBIIHHIHH', b'SM\1', 0, 123, 1, 2, 0,
                       100, 200, 2527, 2612, 0, 2515, 2539)


class BiasDiagnosticTests(unittest.TestCase):
    def test_only_arm_translated_and_override_verified(self):
        for paused in (False, True):
            obj = object.__new__(DiagnosticMotion)
            obj.paused = paused
            status = receipt()
            obj.read = lambda address, size: status+bytes((paused,))
            with patch.object(Motion, '_command', return_value=status) as command:
                obj._command(b'\1example', 1)
                self.assertEqual(command.call_args.args[0], bytes((6 if paused else 1,))+b'example')
                for opcode in (2, 4, 5):
                    obj._command(bytes((opcode,)), 2 if opcode!=5 else 4)
                    self.assertEqual(command.call_args.args[0], bytes((opcode,)))
                with self.assertRaisesRegex(ValueError, 'only ARM'):
                    obj._command(b'\3', 3)

    def test_foreign_token_wrong_override_or_state_rejected(self):
        status = receipt()
        for byte in (4, 8, 10, 20, 28, 32):
            other = bytearray(status+b'\1')
            other[byte] ^= 1
            with self.subTest(byte=byte), self.assertRaises(ValueError):
                check_override(bytes(other), status, True)
        changing_clock=bytearray(status+b'\1');changing_clock[12]^=1
        check_override(bytes(changing_clock), status, True)

    def test_incomplete_capture_preserves_stop_receipt(self):
        class Guard:
            release_receipt = None
            def __enter__(self): return self
            def __exit__(self, *args): self.release_receipt=receipt()
        detail={}
        with self.assertRaisesRegex(ValueError, 'capture'):
            with owned_hold(Guard(), detail):
                raise ValueError('capture failed')
        self.assertEqual(detail['stop_status_hex'], receipt().hex())

    def test_adjacent_origin_is_explicit_not_silent_mechanical_match(self):
        first=dict(native=2527,raw=4095,motor=100)
        second=dict(native=2528,raw=0,motor=500)
        result=matched_origins(first,second)
        self.assertEqual(result, dict(native_delta=1,raw_delta=1,motor_delta_ticks=400,
                                    raw_tolerance_counts=1,native_tolerance_counts=1))
        with self.assertRaisesRegex(ValueError, 'no automatic repositioning'):
            matched_origins(first,dict(native=2529,raw=1,motor=500))

    def test_no_automatic_arm_recovery(self):
        obj=object.__new__(DiagnosticMotion);obj.paused=True
        with patch.object(Motion,'_command',side_effect=ArmUnhealthy('rejected',{})):
            with self.assertRaisesRegex(ValueError,'no automatic retry') as found:
                obj._command(b'\1',1)
        self.assertNotIsInstance(found.exception,ArmUnhealthy)


if __name__ == '__main__':
    unittest.main()
