"""Test shared table and compiled communication/mapping paths, without hardware.

Usage: python firmware/tests/test_baud_table.py BUILD_DIRECTORY [OLD_BUILD_DIRECTORY]
The optional immutable old image adds differential USART/EEPROM comparisons.
"""
import struct
import sys
from pathlib import Path

fixture = Path(__file__).with_name('test_device_elf.py')
source = fixture.read_text().split('# Compare the flash-efficient divider')[0]
builds = sys.argv[1:]
assert 1 <= len(builds) <= 2
expected = (1000000, 10, 500000, 20, 250000, 40, 128000, 79,
            115107, 87, 76800, 131, 57600, 174, 38400, 261)
results = []
for build in builds:
    sys.argv = [str(fixture), build]
    context = {'__name__': 'baud_fixture'}
    exec(source, context)
    m, symbols, call = context['m'], context['symbols'], context['call']
    m.mem_write(symbols['_sdata'], bytes(m.mem_read(symbols['_sidata'], symbols['_edata']-symbols['_sdata'])))
    for base in (0x40004000, 0x40020000, 0x40021000):
        m.mem_map(base, 4096)
    table = struct.pack('<16I', *expected)
    assert bytes(m.mem_read(symbols['baud_rate_config'], 64)) == table
    if 'baud_table_ext' in symbols:
        assert bytes(m.mem_read(symbols['baud_table_ext'], 64)) == table
    call('servo_defaults_init')
    call('servo_regs_load_eeprom', 0)
    mapping = [call('servo_apply_baud', 0, index) for index in range(256)]
    outputs = []
    for index in list(range(256))+[0x7fffffff, 0x80000000, 0xffffffff]:
        call('usart1_dma_init', 0x20000c40, index)
        baud = expected[2*index] if index < 8 else expected[0]
        actual = struct.unpack('<I', m.mem_read(0x4000440c, 4))[0]
        assert actual == 48000000//baud, (index, actual, baud)
        outputs.append(bytes(m.mem_read(0x40004400, 48)))
    results.append((mapping, outputs))
    print(build, 'table64 exact; 256 EEPROM mappings; 259 compiled baud initializations passed')
if len(results) == 2:
    assert results[0] == results[1]
    print('Old/new USART outputs and EEPROM mappings are byte-identical.')
