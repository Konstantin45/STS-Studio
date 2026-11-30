"""Exact AS5600 quantization intervals under the continuous output map.

This is a reference calculation for an outer-loop proposal, not a firmware
change or an extra encoder filter. Firmware currently permits corrected dual
feedback only in its canonical positive, unit-resolution frame. The affine
arguments make the sign/scale/zero mathematics explicit without enabling any
unsupported hardware configuration.
"""
from fractions import Fraction


def _checked_knots(knots):
    if knots is None:
        return (0,)*128
    values = tuple(knots)
    if len(values) != 128 or any(type(k) is not int or not -128 <= k <= 127 for k in values):
        raise ValueError('The output map needs 128 signed Q2 knots.')
    # Same strict monotonicity condition as the shipped profile validator.
    if any(values[(i+1) % 128]-value >= 128 for i, value in enumerate(values)):
        raise ValueError('The continuously corrected output coordinate must increase strictly.')
    return values


def mapped_interval_q8(raw, knots=None, *, zero=0, orientation=1, resolution=1, turn=0):
    """Map both half-code edges, including a knot boundary or raw 4095/0 seam.

    Return ordered exact Q8 native-coordinate bounds. ``turn`` unwraps the raw
    coordinate before the affine transform. Inversion uses 4095-raw, just as
    the native sensor path does; zero is then subtracted and resolution divides
    the result. The map itself remains indexed by physical raw phase.
    """
    if type(raw) is not int or not 0 <= raw < 4096:
        raise ValueError('A physical AS5600 code must be an integer from 0 through 4095.')
    if (type(zero) is not int or type(turn) is not int or type(orientation) is not int
            or orientation not in (-1, 1) or type(resolution) is not int or resolution < 1):
        raise ValueError('An explicit integer zero, turn, signed orientation and positive resolution are required.')
    values = _checked_knots(knots)
    bounds = []
    for side in (-1, 1):
        phase2 = 2*(raw+4096*turn)+side
        index, fraction2 = divmod(phase2, 64)
        left, right = values[index % 128], values[(index+1) % 128]
        # C(raw +/- 1/2) * 256: exact, including signed slopes and half codes.
        correction = left*64+(right-left)*fraction2
        raw_q8 = phase2*128
        native_q8 = raw_q8 if orientation == 1 else 4095*256-raw_q8
        bounds.append(Fraction(native_q8-zero*256-orientation*correction, resolution))
    return tuple(sorted(bounds))


def target_in_interval(target, raw, knots=None, **frame):
    """Whether the sensor bin includes the fixed target, without moving either."""
    if type(target) is not int:
        raise ValueError('The native target must be an integer.')
    low, high = mapped_interval_q8(raw, knots, **frame)
    return low <= target*256 <= high
