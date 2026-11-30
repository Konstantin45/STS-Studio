from fractions import Fraction
import json
import math
from pathlib import Path
import unittest
import zlib

from calibration.output_bin import mapped_interval_q8, target_in_interval


class OutputBinTests(unittest.TestCase):
    def test_exact_no_map_bin_and_both_resolved_displacement_signs(self):
        self.assertEqual(mapped_interval_q8(2500), (2500*256-128, 2500*256+128))
        self.assertTrue(target_in_interval(2500, 2500))
        self.assertFalse(target_in_interval(2499, 2500))
        self.assertFalse(target_in_interval(2501, 2500))

    def test_noninteger_correction_has_no_zero_integer_as_error(self):
        for correction in (Fraction(3, 8), Fraction(-3, 8)):
            self.assertTrue(all(correction-code != 0 for code in range(-4, 5)))
        # The real profile's continuous map is fractionally valued at this pose;
        # the zero-error AS bin contains the goal, while its neighbors do not.
        data = json.loads((Path(__file__).with_name('data') / 'holding_profile_gen19.json').read_text())
        payload = bytes.fromhex(data['payload_hex'])
        self.assertEqual(zlib.crc32(payload), data['crc32'])
        knots = [x if x < 128 else x-256 for x in payload[272:400]]
        self.assertTrue(target_in_interval(2527, 2612, knots, zero=85))
        self.assertFalse(target_in_interval(2527, 2611, knots, zero=85))
        self.assertFalse(target_in_interval(2527, 2613, knots, zero=85))
        self.assertEqual(mapped_interval_q8(2612, knots, zero=85), (646681, 646935))

    def test_map_is_evaluated_at_both_edges_not_only_at_center(self):
        knots = [0]*128
        knots[1] = 64
        # On this rising half-code interval, corrected slope is 1/2.
        self.assertEqual(mapped_interval_q8(16, knots), (1984, 2112))
        # A center +/- half-code shortcut gives (1920,2176), a different bin.
        self.assertNotEqual(mapped_interval_q8(16, knots), (1920, 2176))

    def test_zero_seam_negative_slopes_and_multiple_turns(self):
        knots = [0]*128
        knots[-1], knots[1] = -1, 1
        self.assertEqual(mapped_interval_q8(0, knots), (-127, 127))
        self.assertEqual(mapped_interval_q8(0, knots, turn=1), (4096*256-127, 4096*256+127))
        a = mapped_interval_q8(4095, knots)
        b = mapped_interval_q8(0, knots, turn=1)
        self.assertEqual(a[1], b[0])
        for raw in (0, 1, 31, 32, 4095):
            low, high = mapped_interval_q8(raw, knots, zero=-9, turn=-2)
            self.assertLess(low, high)

    def test_inverted_and_scaled_coordinate_is_an_exact_affine_image(self):
        knots = [0]*128
        knots[1] = -64
        for raw in (0, 17, 32, 4095):
            low, high = mapped_interval_q8(raw, knots)
            inverted = mapped_interval_q8(raw, knots, zero=85, orientation=-1, resolution=3)
            self.assertEqual(inverted, (Fraction((4095-85)*256-high, 3),
                                        Fraction((4095-85)*256-low, 3)))

    def test_profile_slope_limit_preserves_strict_bins_and_rejects_plateau(self):
        knots = [0]*128
        knots[0] = 127
        low, high = mapped_interval_q8(4090, knots)
        self.assertEqual(high-low, 2)  # 1/128 output count: still strictly monotone.
        knots[0], knots[1] = -1, 127
        with self.assertRaises(ValueError):
            mapped_interval_q8(10, knots)  # delta128 would create a zero-slope plateau.

    def test_freezing_only_outer_integral_preserves_an_existing_bias(self):
        # Proposed gate only: no position/reference/sample/filter is rewritten.
        knots = [1]*128  # +1/4 code correction, both sign cases have a valid bin.
        for direction in (-1, 1):
            table = [direction*k for k in knots]
            bias = Fraction(direction*3, 16)
            goal, raw = 2000, 2000
            self.assertTrue(target_in_interval(goal, raw, table))
            old_bias = bias
            for _ in range(6000):
                if not target_in_interval(goal, raw, table):
                    bias += Fraction(direction, 1000)
            self.assertEqual(bias, old_bias)
            self.assertFalse(target_in_interval(goal, raw+direction, table))

    def test_proposed_c_unsigned_range_matches_exact_cell_at_every_raw_code(self):
        maps = ([0]*128, [round(110*math.sin(i*2*math.pi/128)) for i in range(128)],
                [127]+[0]*127)
        for knots in maps:
            for raw in range(4096):
                low, high = mapped_interval_q8(raw, knots, zero=85, turn=-1)
                center = (low+high)/512
                goals = (math.floor(center)-1, math.floor(center), math.ceil(center), math.ceil(center)+1)
                i, f = divmod(raw, 32)
                left, right = knots[i], knots[(i+1) % 128]
                dr = right-left
                dl = dr if f else left-knots[(i-1) % 128]
                for goal in goals:
                    error = goal-(raw-85-4096)
                    e = 2*(error*128+left*32+dr*f)
                    inside = ((e+128-dl) & 0xffffffff) <= ((256-dl-dr) & 0xffffffff)
                    self.assertEqual(inside, low <= goal*256 <= high)


if __name__ == '__main__':
    unittest.main()
