import struct
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "host"))
from calibration_motion import Motion


class DriveDwellTests(unittest.TestCase):
    def test_extended_plateau_renews_identical_duty_with_original_device_timeout(self):
        motion = Mock(seq=0, token=12)
        reply = bytearray(32)
        now = 0xffff0000
        struct.pack_into("<II", reply, 12, now, (now + 360000) % 2**32)
        motion._command.return_value = reply
        # Each mock poll consumes 10 ms. The device clock crosses its wrap here.
        ticks = (t/100 for t in range(200))
        with patch("calibration_motion.time.monotonic", side_effect=ticks):
            Motion.excitation(motion,41,[1,-1],"test",dwell_ms=84)
        packets = [struct.unpack("<BIHhH", c.args[0]) for c in motion._command.call_args_list]
        self.assertEqual([p[3] for p in packets],[41]*3+[-41]*3)
        self.assertEqual([p[2] for p in packets],list(range(1,7)))
        self.assertTrue(all(p[4] == 60 for p in packets))
        motion.sample.assert_called()

    def test_extended_pulses_reject_higher_duty_and_oversized_blocks_before_arming(self):
        for level, signs, dwell in [(42,[1],84),(41,[1,-1]*7,84),(40,[1],85)]:
            motion = Mock()
            with self.assertRaises(ValueError):
                Motion.excitation(motion,level,signs,"test",dwell_ms=dwell)
            motion._command.assert_not_called()
