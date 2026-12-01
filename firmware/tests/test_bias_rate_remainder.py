"""Actual ARM outer-rate arithmetic, without a mechanical plant or hardware.

The optional second build replays the original stationary truncation failure.
Usage: python firmware/tests/test_bias_rate_remainder.py BUILD [OLD_BUILD]
"""
import runpy
import struct
import sys
from pathlib import Path

here = Path(__file__).resolve()
fixture = here.with_name('test_device_elf.py')
mapped_interval = runpy.run_path(str(here.parents[2]/'calibration/output_bin.py'))['mapped_interval_q8']
DENOMINATOR = 187500


def trunc(n, d):
    return (abs(n)//d)*(-1 if n < 0 else 1)


def load(build):
    old = sys.argv
    sys.argv = [old[0], str(build)]
    context = {'__name__': 'bias_rate_fixture'}
    try:
        exec(fixture.read_text().split('# Compare the flash-efficient divider')[0], context)
    finally:
        sys.argv = old
    return context['m'], context['symbols'], context['call']


class Controller:
    def __init__(self, build):
        self.m, self.s, self.call = load(build)
        self.m.mem_write(self.s['_sdata'], bytes(self.m.mem_read(self.s['_sidata'], self.s['_edata']-self.s['_sdata'])))
        self.initial = bytes(self.m.mem_read(0x20000000, 4096))

    def put(self, name, value, fmt='i'):
        self.m.mem_write(self.s[name], struct.pack('<'+fmt, value))

    def read(self, name):
        return struct.unpack('<i', self.m.mem_read(self.s[name], 4))[0]

    def reset(self, sign=1, moving=False):
        self.m.mem_write(0x20000000, self.initial)
        sr = self.s['servo_regs_arr']
        self.m.mem_write(sr+18, b'\x0c')
        self.m.mem_write(sr+40, b'\1')
        self.m.mem_write(self.s['config'], bytes((1, 6, 12, 5, 12)))
        for name in ('have_output', 'regulating'):
            self.put(name, 1, 'B')
        self.put('warm', 16, 'B')
        self.put('features', 5 | (80 if moving else 0), 'B')
        knots = [0]*128
        if sign < 0:
            knots[1] = 127
            self.actual, self.goal = 1, 0
        else:
            knots[0], knots[1] = -3, 124
            self.actual, self.goal = 17, 1
        # Both legal maps have a strictly positive corrected slope. Their
        # exact bins exclude the target, while the existing Q4 error is +/-1.
        low, high = mapped_interval(self.actual, knots)
        assert not low <= self.goal*256 <= high
        options = bytes((8, 8, 0, 0, 0, 0, 0, 0))+struct.pack('128b', *knots)
        self.m.mem_write(0x20000c40, options)
        self.put('options', 0x20000c40, 'I')
        self.put('encoder_as_raw', self.actual, 'H')
        self.put('output_anchor', self.actual)
        self.tick = 0
        if moving:
            self.m.mem_write(0x20000ce0, struct.pack('<4H8B3H', 100, 100, 300, 256, 1, 60, 0, 0, 1, 1, 0, 0, 1, 1, 1))
            self.put('plant', 0x20000ce0, 'I')
            self.m.mem_write(self.s['observer']+36, bytes((0, 0, 0, 1, 1)))
            self.put('rotor_gap', (self.goal-self.actual)*1380)
        self.moving = moving

    def frame(self, dt=6000):
        self.tick = (self.tick+dt) & 0xffffffff
        self.put('output_at', self.tick, 'I')
        if self.moving:
            # A qualified 300-count/s moving-backlash request: weight=32.
            speed = 300*dt//600
            self.m.mem_write(self.s['pid_state_arr']+12, struct.pack('<i', speed))
        self.call('dual_position_output', self.actual, self.goal)
        return self.read('bias_rate256'), self.read('bias_rate_remainder') if 'bias_rate_remainder' in self.s else 0


controller = Controller(sys.argv[1])
cases = 0
for moving in (False, True):
    for sign in (-1, 1):
        for periods in ((6000,), (9000,), (500, 1500, 3000, 6000, 9000)):
            controller.reset(sign, moving)
            requested = sign*(2 if moving else 16)
            rate = remainder = bias = 0
            ideal = 0.0
            first = None
            for n in range(2000):
                dt = periods[n % len(periods)]
                numerator = (requested-rate)*dt+remainder
                change = trunc(numerator, DENOMINATOR)
                remainder = numerator-change*DENOMINATOR
                rate += change
                bias += trunc(rate*dt, 256)
                ideal += (requested-ideal)*dt/DENOMINATOR
                assert controller.frame(dt) == (rate, remainder), (moving, sign, n, rate, remainder)
                assert controller.read('bias_time') == bias
                assert abs(rate-ideal) < 1.001
                assert abs(rate) <= abs(requested) and abs(remainder) < DENOMINATOR
                if rate and first is None:
                    first = n
            assert rate == requested and first is not None
            assert sign*bias > 0
            # The existing time accumulator has finer than Q4 resolution:
            # the smallest nonzero rate moves it even at the 500-tick interval.
            assert trunc(500, 256) == 1
            if not moving and periods == (6000,):
                assert sign*trunc(bias, 375000) >= 1
            cases += 1
print('ARM signed fractional bias-rate response:', cases, 'constant/jittered stationary and moving histories; no minimum step.')

# Exercise the complete accepted integer bounds, including sign reversals
# and nonzero signed carry. Per-frame conservation prevents loss or invention.
bound_cases = 0
for requested in (-2048, -256, 256, 2048):
    for initial in (-2048, -1, 0, 1, 2048):
        for remainder in (-187499, -1, 0, 1, 187499):
            for dt in (0, 1, 500, 6000, 9000):
                controller.reset()
                controller.put('features', 1, 'B')
                controller.actual = 0
                controller.goal = requested//256
                target = max(-2048, min(2048, controller.goal*256))
                controller.put('bias_rate256', initial)
                controller.put('bias_rate_remainder', remainder)
                numerator = (target-initial)*dt+remainder
                change = trunc(numerator, DENOMINATOR)
                want = (initial+change, numerator-change*DENOMINATOR)
                assert abs(numerator) <= 37051499
                assert controller.frame(dt) == want
                assert -2048 <= want[0] <= 2048
                bound_cases += 1
print('ARM signed rate/carry boundary cases:', bound_cases)

# Change the signed demand without resetting the rate or its remainder.
controller.reset()
controller.put('features', 1, 'B')
controller.actual = 0
rate = remainder = 0
for sign in (1, -1, 1, -1):
    controller.goal = sign
    for _ in range(300):
        numerator = (sign*256-rate)*1500+remainder
        change = trunc(numerator, DENOMINATOR)
        rate += change
        remainder = numerator-change*DENOMINATOR
        assert controller.frame(1500) == (rate, remainder)
    assert sign*rate > 0

# A paused moving-backlash lease must discard carry and resume from a clean
# rate, with no forced +/-1 step and no loss of already earned bias or PI.
for sign in (-1, 1):
    controller.reset(sign, moving=True)
    assert controller.frame() == (0, sign*12000)
    controller.put('bias_time', 1500000)
    controller.put('integral256', 7*256)
    controller.put('loaded_sweep', 1, 'B')
    controller.put('state', 2, 'B')
    assert controller.frame() == (0, 0)
    assert controller.read('bias_time') == 1500000 and controller.read('integral256') == 7*256
    controller.put('loaded_sweep', 0, 'B')
    assert controller.frame() == (0, sign*12000)

# Carry must not leak through gates that intentionally stop the bias rate.
# An existing integral and bias remain intact unless the whole loop resets.
for gate in ('zero_error', 'mapped_bin', 'saturation', 'paused', 'planned_unqualified'):
    controller.reset(-1)
    controller.frame()
    assert controller.read('bias_rate_remainder') == -96000
    controller.put('bias_time', 1500000)
    controller.put('integral256', 7*256)
    if gate == 'zero_error':
        controller.put('features', 1, 'B')
        controller.goal = controller.actual
    elif gate == 'mapped_bin':
        controller.actual = controller.goal = 0
        controller.put('encoder_as_raw', 0, 'H')
        controller.put('output_anchor', 0)
    elif gate == 'saturation':
        controller.put('saturated', 1, 'B')
    elif gate == 'paused':
        controller.put('loaded_sweep', 1, 'B')
        controller.put('state', 2, 'B')
        assert controller.call('motion_bias_paused') == 1
    else:
        controller.m.mem_write(controller.s['pid_state_arr']+12, struct.pack('<i', 10))
    assert controller.frame() == (0, 0), gate
    assert controller.read('bias_time') == 1500000 and controller.read('integral256') == 7*256
    controller.put('saturated', 0, 'B')
    controller.put('loaded_sweep', 0, 'B')
    controller.m.mem_write(controller.s['pid_state_arr']+12, bytes(4))
    controller.put('features', 5, 'B')
    controller.actual, controller.goal = 1, 0
    controller.put('encoder_as_raw', 1, 'H')
    controller.put('output_anchor', 1)
    assert controller.frame() == (0, -96000), gate

for reset in ('release', 'fault', 'profile', 'settings'):
    controller.reset(-1)
    controller.frame()
    if reset == 'release':
        controller.m.mem_write(controller.s['servo_regs_arr']+40, b'\0')
        controller.frame()
    elif reset == 'fault':
        controller.put('fault', 1, 'B')
        controller.frame()
    elif reset == 'settings':
        controller.m.mem_write(0x20000ce0, bytes((1, 6, 12, 5, 12, 0)))
        controller.call('dual_settings', 0x20000ce0, 1)
    else:
        payload = bytearray(446)
        payload[:8] = bytes((4, 1, 6, 12, 5, 12, 0, 1))
        payload[264:266] = bytes((8, 8))
        controller.m.mem_write(0x20000c40, bytes(payload))
        controller.call('dual_load_profile', 0x20000c40)
    assert controller.read('bias_rate256') == controller.read('bias_rate_remainder') == controller.read('bias_time') == 0
print('ARM gates/reset cleared fractional carry; pause/bin preserved earned bias and inner integral; resume starts fresh.')

if len(sys.argv) > 2:
    old = Controller(sys.argv[2])
    for sign in (-1, 1):
        for dt in (6000, 9000):
            old.reset(sign)
            for _ in range(1000):
                old.frame(dt)
            assert old.read('bias_rate256') == old.read('bias_time') == 0
    print('Old ELF independently reproduced both-sign stationary deadzone at 1 and 1.5 ms; no mechanical-stability claim.')
