"""Replay accepted-domain integer boundaries in the actual ARM observer.

Usage: python firmware/tests/test_numeric_bounds.py BUILD_DIRECTORY
This is arithmetic validation, not a mechanical stability or hardware test.
"""
import ast
import itertools
import struct
from pathlib import Path

here = Path(__file__).resolve()
fixture = here.with_name('test_device_elf.py')
context = {'__name__': 'numeric_fixture'}
# Reuse only the MCU loader/call helper; do not run its complete test suite.
exec(fixture.read_text().split('# Compare the flash-efficient divider')[0], context)
m, symbols, call = context['m'], context['symbols'], context['call']
m.mem_write(symbols['_sdata'], bytes(m.mem_read(symbols['_sidata'], symbols['_edata']-symbols['_sdata'])))

# The flash-saving shared clamp must preserve every signed boundary. Older
# images inline this helper and therefore have no separately callable symbol.
if 'limit' in symbols:
    clamp_cases = 0
    for cap in (0, 1, 16, 60, 1000, 65520, 1048320, 262140000, 2**31-1):
        values = {-2**31, 2**31-1, -1, 0, 1, -cap, cap}
        values.update(x for x in (-cap-1, -cap+1, cap-1, cap+1) if -2**31 <= x < 2**31)
        for value in values:
            expected = max(-cap, min(cap, value))
            assert call('limit', value, cap) == expected & 0xffffffff, (value, cap)
            clamp_cases += 1
    print('Shared ARM clamp exact signed boundary cases:', clamp_cases)

# Use the host's arbitrary-precision signed-truncation reference without
# importing numpy or executing a fit. Its scales are audited in the report.
tree = ast.parse((here.parents[2]/'calibration/kalman.py').read_text())
reference = {}
functions = [node for node in tree.body if isinstance(node, ast.FunctionDef)
             and node.name in ('trunc_div', 'device_step')]
assert len(functions) == 2
exec(compile(ast.Module(body=functions, type_ignores=[]), 'kalman_reference', 'exec'), reference)
trunc, step = reference['trunc_div'], reference['device_step']

def put(name, fmt, *values):
    m.mem_write(symbols[name], struct.pack(fmt, *values))

put('plant', '<I', 0x20000c40)
put('features', 'B', 16)
put('saturated', 'B', 0)
gains = (32767, 65535, 65535)
assert gains[0]*gains[1] > 6292*gains[2]
count = 0
largest = {}
for a, b, ticks, velocity, disturbance_sign, innovation, duty in itertools.product(
        (1, 8192), (1, 65535), (500, 1500, 3000, 9000),
        (-1048320, 0, 1048320), (-1, 0, 1), (-65536, -1, 0, 1, 65536), (-250, 250)):
    disturbance = disturbance_sign*b*250*16
    m.mem_write(0x20000c40, struct.pack('<4H8B3H', a, b, 4095, 0,
                                    1, 250, 0, 0, 0, 0, 0, 0, *gains))
    put('motor_drive', '<3h', duty, duty, duty)
    put('velocity16', '<i', 65520)
    # Six state ints, three output ints, first_side/sign/flags/seeded/domain.
    put('observer', '<9i5B3x', 0, velocity, disturbance, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0)
    predicted = trunc(velocity*2*ticks, 46875)
    measured = predicted+innovation
    expected, _ = step((0, velocity, disturbance), ticks, duty, 65520, measured,
                       (a, b, 1, 250, 4095), gains)
    call('observe_motor', ticks, duty, measured)
    actual = struct.unpack('<3i', m.mem_read(symbols['observer'], 12))
    assert actual == expected, (a, b, ticks, velocity, disturbance, innovation, duty, actual, expected)
    for name, value in {'innovation_kx': innovation*gains[0],
                        'damping_v': a*trunc(velocity, 16),
                        'gain_input': b*duty, 'disturbance_cap': b*250*16}.items():
        largest[name] = max(largest.get(name, 0), abs(value))
    count += 1
print('ARM observer exact signed-truncation boundary cases:', count, largest)

# Bounds below derive from accepted coefficient limits and runtime checks.
# Wide area products use int64_t; no claim is made about arbitrary corrupt RAM.
bounds = {
    'motor_delta_product': 7799*69565,
    'planner_increment_product': 100000*9600,
    'planner_fraction_product': 9999*65536,
    'reference_Q16': 8191*65536,
    'observer_innovation_kx': 65536*32767,
    'observer_disturbance_cap': 65535*250*16,
    'backlash_remaining32': 2*2048*128*32,
    'backlash_acceleration_rate': 32*65536*32,
    'drive_emf_product': 250*(1 << 18),
    'rotor_interpolation': 256*128*100,
    'outer_bias_delta': 4096*9000,
}
# FF checks next16<=65520 before acceleration, clamps old speed at40950,
# and requires ticks>=1500. Conservative ceilings cover truncation signs.
delta16 = 65520+40950*9600//1500+1
acceleration = delta16*375000//1500+1
bounds['feedforward_acceleration_sum'] = 16*acceleration+8192*65520//16
assert all(value <= 2**31-1 for value in bounds.values()), bounds
pi_area = (65520+7799*69565//500+2)*120*9000+374999
assert pi_area < 2**63 and pi_area//375000+1000*256 < 2**31
print('Accepted-domain signed32 bounds:', bounds)
print('PI int64 area bound:', pi_area)
