"""Actual ARM position/bias cancellation; no plant or hardware assumptions.

Usage: python firmware/tests/test_position_precision.py BUILD [OLD_BUILD]
The optional old image must reproduce the separate-Q4-truncation counterexample.
"""
import itertools
import struct
import sys
from pathlib import Path

fixture = Path(__file__).with_name('test_device_elf.py')


def trunc(n, d):
    return (abs(n)//d)*(-1 if n < 0 else 1)


def load(build):
    saved = sys.argv
    sys.argv = [saved[0], str(build)]
    scope = {'__name__': 'position_precision_fixture'}
    try:
        exec(fixture.read_text().split('# Compare the flash-efficient divider')[0], scope)
    finally:
        sys.argv = saved
    return scope['m'], scope['symbols'], scope['call']


class Controller:
    def __init__(self, build):
        self.m, self.s, self.call = load(build)
        self.m.mem_write(self.s['_sdata'], bytes(self.m.mem_read(
            self.s['_sidata'], self.s['_edata']-self.s['_sdata'])))
        self.initial = bytes(self.m.mem_read(0x20000000, 4096))

    def put(self, name, value, fmt='i'):
        self.m.mem_write(self.s[name], struct.pack('<'+fmt, value))

    def read(self, name):
        return struct.unpack('<i', self.m.mem_read(self.s[name], 4))[0]

    def reset(self, gain, flags=129, speed=4095):
        self.m.mem_write(0x20000000, self.initial)
        sr = self.s['servo_regs_arr']
        self.m.mem_write(sr+18, b'\x0c')
        self.m.mem_write(sr+40, b'\1')
        self.m.mem_write(sr+16, struct.pack('<H', 1000))
        self.m.mem_write(sr+46, struct.pack('<HH', speed, 120))
        self.m.mem_write(self.s['config'], bytes((1, gain, 12, 5, 12)))
        for name in ('have_output', 'regulating'):
            self.put(name, 1, 'B')
        self.put('warm', 16, 'B')
        self.put('features', flags, 'B')
        for name in ('previous_control', 'output_at', 'planner_at'):
            self.put(name, 10000, 'I')

    def motor(self, reference, gap, bias, gain=6, flags=129, fraction=0,
              planner=0, takeup=0, speed=4095):
        self.reset(gain, flags, speed)
        for name, value in (('reference_error', reference), ('rotor_gap', gap),
                            ('bias_time', bias), ('planner_fraction', fraction),
                            ('planner_speed16', planner)):
            self.put(name, value)
        self.m.mem_write(self.s['observer']+32, struct.pack('<i', takeup))
        self.call('dual_motor_sample', 10000, 0, 3000)
        assert self.read('motor_controls') == 1 and not self.m.mem_read(self.s['fault'], 1)[0]
        return self.read('target16')


controller = Controller(sys.argv[1])
for sign in (-1, 1):
    # The recorded DF fields admit this bias_time; DF exposes only its Q4
    # truncation, so this is an exact accepted-state counterexample, not a
    # claim to recover the hidden time accumulator from the hardware log.
    actual = controller.motor(-sign, -2837*sign, -6375000*sign)
    assert actual == 0, (sign, actual)
print('ARM near-zero cancellation: both signs yield target0; old separate truncation gives +/-6 Q4.')

cases = 0
for flags, gain, reference, gap, bias, fraction in itertools.product(
        (1, 129), (1, 6, 64), (-1, 0, 1),
        (-2838, -2837, -2836, -1381, -1380, -1379, -1, 0, 1, 1379, 1380, 1381, 2836, 2837, 2838),
        (-6375001, -6375000, -6374999, -1, 0, 1, 6374999, 6375000, 6375001),
        (-65529, 0, 65529)):
    motor_q16 = trunc(gap*65536, 1380)
    error_q16 = reference*65536-motor_q16+(fraction if flags & 128 else 0)
    expected = trunc((error_q16*46875+bias*512)*gain, 192000000)
    assert controller.motor(reference, gap, bias, gain, flags, fraction) == expected
    cases += 1
print('ARM exact signed cancellation/planner-fraction cases:', cases)

# Accepted full reference, gap, bias and gain limits, with the unchanged
# planner/takeup sum and speed clamp. This also exercises wide products.
largest = 0
for reference, gap, bias, gain, fraction, planner, takeup, speed in itertools.product(
        (-8191, 8191), (-128*1380, 128*1380), (-48000000, 48000000),
        (1, 64), (-65529, 65529), (-640000, 640000), (-512, 512), (1, 4095)):
    error = reference*65536-trunc(gap*65536, 1380)+fraction
    numerator = (error*46875+bias*512)*gain
    largest = max(largest, abs(numerator))
    expected = max(-speed*16, min(speed*16, trunc(numerator, 192000000)+planner+takeup))
    assert controller.motor(reference, gap, bias, gain, 129, fraction, planner, takeup, speed) == expected
    cases += 1
assert largest < 2**63
print('ARM full-domain bounds and final clamp:', cases, 'total cases; largest numerator', largest)

# The observer can finish within one count of the checked motor position;
# backlash offset is at most eight counts. Exercise those actual branches,
# including signed fractional planner values, rather than narrowing its bound
# to the raw +/-128-count motor accumulator.
observer_cases = 0
for reference, gap, bias, offset, innovation, fraction in itertools.product(
        (-8191, 8191), (-128*1380, 128*1380), (-48000000, 48000000),
        (-8*65536, 8*65536), (-65536, 65536), (-65529, -1, 0, 1, 65529)):
    controller.reset(64, flags=209)
    for name, value in (('reference_error', reference), ('rotor_gap', gap),
                        ('bias_time', bias), ('planner_fraction', fraction)):
        controller.put(name, value)
    measured = trunc(gap*65536, 1380)
    controller.m.mem_write(0x08006900, struct.pack('<4H8B3H',
        100, 100, 4095, 2048, 1, 250, 0, 0, 1, 32, 0, 0, 1, 7000, 1))
    controller.put('plant', 0x08006900, 'I')
    controller.m.mem_write(controller.s['observer'], struct.pack('<9i5B3x',
        measured+innovation, 0, 0, offset, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0))
    controller.call('dual_motor_sample', 10000, 0, 3000)
    position = measured+innovation-trunc(innovation, 32768)-offset
    error = reference*65536+fraction-position
    numerator = (error*46875+bias*512)*64
    expected = max(-65520, min(65520, trunc(numerator, 192000000)))
    assert controller.read('target16') == expected
    assert not controller.m.mem_read(controller.s['fault'], 1)[0]
    observer_cases += 1
bound_error = (8191+137+1)*65536
bound_numerator = (bound_error*46875+48000000*512)*64
assert bound_error < 2**31 and bound_numerator < 2**63
assert bound_numerator//192000000+640000+512 < 2**31
print('ARM observer/backlash branches:', observer_cases,
      'conservative signed32 error bound', bound_error, 'signed64 numerator bound', bound_numerator)

# Legacy output-only cascade retains its old integer error and gain mapping.
for gain, actual, goal, speed in itertools.product((1, 6, 64), (-4095, 0, 4095), (-4095, 0, 4095), (1, 4095)):
    controller.reset(gain, flags=0, speed=speed)
    controller.call('dual_position_output', actual, goal)
    error = max(-8191, min(8191, goal-actual))
    assert controller.read('target16') == max(-speed*16, min(speed*16, error*16*gain))
print('ARM legacy non-motor position/gain behavior unchanged: 54 cases.')

if len(sys.argv) > 2:
    old = Controller(sys.argv[2])
    for sign in (-1, 1):
        assert old.motor(-sign, -2837*sign, -6375000*sign) == -6*sign
    print('Original image reproduced both signed cancellation failures.')
