"""Same observation window and coordinate zero for both output-map profiles."""
import io
import struct
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import device
from calibration_motion import EndpointNotSettled, Motion
from test_profile_schemas import extended


class MatchedOutputMotionTests(unittest.TestCase):
    def motion(self, payload):
        run = SimpleNamespace(session=SimpleNamespace(serial=object()), node=1, lo=1600, hi=1700,
                              output_zero=85, expected_profile=payload, metrics={})
        motion = Motion(run, io.StringIO())
        motion.origin = 1646
        motion.output_comparison = True
        return motion

    def test_report_distinguishes_last_angle_from_earlier_outlier(self):
        profile = bytearray(424)
        profile[0], profile[1], profile[7] = 3, 1, 5
        profile[272+54], profile[272+55] = 251, 249  # -5, -7 Q2 knots
        motion = self.motion(profile)
        start = device.MASK-12_000
        rows = [dict(output_tick=(start+30_000*i)&device.MASK, output_raw=1732 if i==3 else 1731,
                     native=1646 if i==3 else 1645) for i in range(41)]
        self.assertFalse(motion.settled(rows, 1646))
        self.assertEqual(motion.endpoint["max_error_counts"], 2.3125)
        self.assertEqual(motion.endpoint["final_error_counts"], 1.25)
        self.assertEqual(motion.endpoint["outside_samples"], 1)
        self.assertEqual(motion.endpoint["last_outside_ms_ago"], 185)
        for i in range(41,45):
            rows.append(dict(rows[-1],output_tick=(start+30_000*i)&device.MASK))
        self.assertTrue(motion.settled(rows,1646))
        # Without a map the incumbent uses the same native zero. A shifted
        # lease origin may report +2 when the measured angle is actually +3.
        motion.run.expected_profile=extended()
        self.assertFalse(motion.settled([dict(r,output_raw=1734,native=1648) for r in rows],1646))
        self.assertEqual(motion.endpoint["final_error_counts"],3)

    def test_fixed_device_time_waits_equally_and_preserves_a_failed_endpoint(self):
        def capture(initial, final, *, fails=False):
            motion=self.motion(extended())
            now=0.
            def sample(label,goal,pwm):
                nonlocal now
                now+=.005
                value=initial if now<.01 else final
                return dict(output_raw=value+85,native=value,output_tick=round(now*device.TICK_HZ)&device.MASK)
            motion.sample=sample
            motion._command=Mock()
            motion.read=Mock(side_effect=lambda *_:struct.pack("<4sIHBB",b"SM\1\0",motion.token,motion.seq,2,0)+bytes(20))
            with patch("calibration_motion.time.monotonic",side_effect=lambda:now):
                if fails:
                    with self.assertRaisesRegex(EndpointNotSettled, r"final \+3") as caught:
                        motion.move(1646,32,"comparison-leg",output_comparison_distance=12)
                    self.assertEqual(caught.exception.observation["outside_samples"],
                                     caught.exception.observation["samples"])
                    self.assertEqual(motion.run.metrics["last_failed_endpoint"]["segment"],"comparison-leg")
                    return
                rows=motion.move(1646,32,"comparison-leg",output_comparison_distance=12)
            return rows[-1]["output_tick"]-rows[0]["output_tick"]
        self.assertEqual(capture(1634,1646), round(2.375*device.TICK_HZ))
        self.assertEqual(capture(1660,1647), round(2.375*device.TICK_HZ))
        capture(1634,1649,fails=True)
