"""Actual ARM parity for shared READ framing and EEPROM group lookup.

Usage: python firmware/tests/test_compact_protocol.py BUILD [OLD_BUILD]
Optional old image adds byte-for-byte differential validation.
"""
import itertools
import random
import struct
import sys
from pathlib import Path

fixture = Path(__file__).with_name('test_device_elf.py')
loader = fixture.read_text().split('# Compare the flash-efficient divider')[0]


class Image:
    def __init__(self, build):
        saved = sys.argv
        sys.argv = [saved[0], build]
        scope = {'__name__': 'compact_protocol_fixture'}
        try:
            exec(loader, scope)
        finally:
            sys.argv = saved
        self.m, self.s, self.call = scope['m'], scope['symbols'], scope['call']
        self.m.mem_write(self.s['_sdata'], bytes(self.m.mem_read(
            self.s['_sidata'], self.s['_edata']-self.s['_sdata'])))
        self.initial = bytes(self.m.mem_read(0x20000000, 4096))
        assert self.s['pid_state_arr'] % 8 == 0
        assert self.s['axes'] % 8 == 0
        assert self.s['_sidata']+self.s['_edata']-self.s['_sdata'] <= 0x08006800

    def response(self, instruction, parameters, ident, alarm):
        m, s = self.m, self.s
        m.mem_write(0x20000000, self.initial)
        registers = bytearray((17*i+3) & 255 for i in range(88))
        registers[5], registers[40], registers[65] = ident, 0, alarm
        m.mem_write(s['servo_regs_arr'], bytes(registers))
        state, uart = s['motor_ctrl_arr'], s['uart_state_arr']
        m.mem_write(state, bytes(280))
        m.mem_write(state+0x85, bytes(parameters))
        for offset, value in ((0x105, len(parameters)), (0x106, ident),
                              (0x108, 0xfe), (0x109, instruction), (0x112, 0x9a)):
            m.mem_write(state+offset, bytes((value,)))
        m.mem_write(uart+0x90, b'\xcc'*128)
        self.call('uart_dispatch', state)
        length = m.mem_read(uart+0x110, 1)[0]
        response = bytes(m.mem_read(uart+0x90, length))
        ready, delay = m.mem_read(state+0x113, 1)[0], m.mem_read(state+0x112, 1)[0]
        # Only framing, list lookup and supported native reads are exercised;
        # payload bank identities legitimately differ between firmware builds.
        expected = None
        if instruction == 2 and len(parameters) == 2:
            expected, expected_delay = registers[20:20+parameters[1]], 0
        if instruction == 0x82 and len(parameters) >= 3 and ident in parameters[2:]:
            expected = registers[20:20+parameters[1]]
            expected_delay = parameters[2:].index(ident)
        if expected is None:
            assert ready == 0 and length == 0
        else:
            header = bytes((255, 255, ident, len(expected)+2, alarm))
            wanted = header+expected+bytes((~sum(header[2:]+expected) & 255,))
            assert response == wanted and ready == 1 and delay == expected_delay
            assert m.mem_read(uart+0x90+length, 128-length) == b'\xcc'*(128-length)
        return response, ready, delay, bytes(m.mem_read(state+0x114, 1))

    def mappings(self):
        m, s = self.m, self.s
        m.mem_write(0x20000000, self.initial)
        result = []
        patterns = [bytes(88), bytes([4])*88, bytes(4*(i % 2) for i in range(88))]
        rng = random.Random(3215)
        patterns += [bytes(rng.randrange(8) for _ in range(88)) for _ in range(8)]
        for permissions in patterns:
            m.mem_write(s['reg_permissions'], permissions)
            m.mem_write(s['ee_groups'], b'\xa5'*25)
            self.call('servo_regs_load_eeprom', 0)
            result.append(bytes(m.mem_read(s['ee_groups'], 25)))
        addresses = list(range(-512, 768))+[-2**31, 2**31-1]
        cases = 0
        for count in range(9):
            starts = [rng.randrange(256) for _ in range(8)]
            sizes = [rng.randrange(256) for _ in range(8)]
            offsets = [rng.randrange(256) for _ in range(8)]
            m.mem_write(s['ee_groups'], bytes([count]+starts+sizes+offsets))
            for address in addresses:
                def lookup(value):
                    return next((value-starts[i]+offsets[i] for i in range(count)
                                 if starts[i] <= value < starts[i]+sizes[i]), -1)
                raw = lookup(address & 0xffffffff)
                first = self.call('servo_apply_baud', 0, address)
                assert first == (0 if raw < 0 else raw & 255)
                if 'servo_apply_config' in s:
                    second = self.call('servo_apply_config', 0, address)
                    assert second == lookup(address & 255) & 0xffffffff
                elif 'eeprom_group_offset' in s:
                    # The native reverse wrapper is currently unreferenced
                    # and garbage-collected. Check its exact masked argument
                    # against the shared compiled helper, without retaining
                    # otherwise unused code in the delivered image.
                    second = self.call('eeprom_group_offset', address & 255)
                    assert second == lookup(address & 255) & 0xffffffff
                cases += 1
        return result, cases


images = [Image(build) for build in sys.argv[1:]]
assert 1 <= len(images) <= 2
results = []
for image in images:
    rows = []
    for ident, alarm, length in itertools.product((0, 1, 127, 253), (0, 1, 2, 127, 255), (0, 1, 2, 16, 64)):
        rows.append(image.response(2, [20, length], ident, alarm))
        for ids in ([ident], [(ident+1) % 254, ident], [ident, ident],
                    [(ident+1) % 254]*124+[ident], [(ident+1) % 254]):
            rows.append(image.response(0x82, [20, length]+ids, ident, alarm))
    for instruction in (2, 0x82):
        for parameters in ([], [20], [20, 1, 2, 3] if instruction == 2 else [20, 1]):
            rows.append(image.response(instruction, parameters, 1, 2))
    groups, cases = image.mappings()
    results.append((rows, groups))
    print('ARM READ/SYNC_READ status/length/first-ID-order/rejection cases:', len(rows),
          '; EEPROM group signed-address cases:', cases, '; natural alignment passed')
if len(results) == 2:
    assert results[0] == results[1]
    print('Old/new native response bytes, states, delays and EEPROM initialization are identical.')
