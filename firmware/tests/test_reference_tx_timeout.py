"""Actual UART timeout recovery on RELEASE ELF and SP4_SLOT; no hardware.

Reuses the ordinary completion fixture, then withholds DMA progress or final TC.
The model advances device time explicitly; it does not establish electrical timing.
"""
import contextlib
import hashlib
import io
import json
from pathlib import Path
import runpy
import struct
from unicorn import UC_HOOK_MEM_WRITE

with contextlib.redirect_stdout(io.StringIO()):
    fixture = runpy.run_path(str(Path(__file__).with_name('test_reference_tx_completion.py')))
g = fixture['interrupt'].__globals__
m, regs, symbols = g['m'], g['regs'], g['symbols']
PC = g['UC_ARM_REG_PC']


def resume(instructions=5000):
    g['pause'] = False
    m.emu_start(m.reg_read(PC) | 1, 0, count=instructions)


def pending(op, data, delay=0):
    body = bytes([1, len(data)+2, op]) + data
    packet = b'\xff\xff' + body + bytes([~sum(body)&255])
    for byte in packet:
        g['rx'][:] = [byte]
        g['interrupt']()
        assert not g['rx']
    # Delay dispatch well beyond 3ms: timeout must start at actual DMA activation.
    g['ticks'] += delay
    previous = len(g['replies'])
    resume(2000000)
    assert g['pause'] and len(g['replies']) == previous+1
    assert m.mem_read(symbols['wire_busy'], 1) == b'\x03'


def assert_recovered():
    assert m.mem_read(symbols['wire_busy'],1) == b'\0'
    assert m.mem_read(symbols['tx_done'],1) == b'\0'
    assert regs[0x40004400]&4 and not regs[0x40004400]&(8|64)
    assert regs[0x40020044] == 0
    assert m.mem_read(symbols['servo_regs_arr']+40,1) == b'\0'
    assert m.mem_read(0x48000028,4) == struct.pack('<I',64)
    assert g['request'](2,b'\xa0\x2c',50)[5:9] == b'FW1\0'


cases=[]
for name, remaining in [('stalled_dma',50),('missing_final_tc',0)]:
    pending(2,b'\xa0\x2c',delay=600000)
    # Visible released-state evidence must be reset by the abort path.
    m.mem_write(symbols['servo_regs_arr']+40,b'\1')
    m.mem_write(0x48000028,bytes(4))
    regs[0x40020048] = remaining
    regs[0x4000441c] &= ~64
    g['ticks'] += 12000
    resume(1500)
    assert m.mem_read(symbols['wire_busy'],1) == b'\x03', 'Timed out before 3ms from actual start'
    g['ticks'] += 12000
    resume()
    assert_recovered()
    cases.append(name+'_late_dispatch')

# Begin close to UINT32_MAX; hardware SysTick wrap and transaction timing remain
# measured by the actual firmware encoder_ticks implementation.
near = (1<<32)-9000
origin = struct.unpack('<I', m.mem_read(symbols['origin_counter'],4))[0]
m.mem_write(symbols['cycles'],struct.pack('<I',near))
g['ticks'] = (near-origin)&0xffffffff
resume(1000)
pending(2,b'\xa0\x2c')
assert struct.unpack('<I',m.mem_read(symbols['tx_due'],4))[0] > 0xffff0000
regs[0x4000441c] &= ~64
g['ticks'] += 24000
resume()
assert struct.unpack('<I',m.mem_read(symbols['cycles'],4))[0] < 0x10000
assert_recovered()
cases.append('clock_wrap_recovery')

# Observe a real extension WRITE side effect. A failed ACK must not execute it
# again; the abort path only releases and resets transport state.
window_writes=[]
address=symbols['profile_endpoint']+4
m.hook_add(UC_HOOK_MEM_WRITE,lambda *args: window_writes.append(args[2]),
           begin=address,end=address+1)
pending(3,b'\xa2SP4\x07\x00\x00\x78')
assert window_writes
before=len(window_writes)
regs[0x4000441c] &= ~64
g['ticks'] += 24000
resume()
assert_recovered()
assert len(window_writes)==before
cases.append('failed_write_ack_no_replay')

# A validated RESET remains pending until its failed ACK is aborted; it must not
# be lost, nor must the timed-out command be dispatched twice.
pending(8,b'')
regs[0x4000441c] &= ~64
g['ticks'] += 24000
resume(20000)
assert regs.get(0xe000ed0c) == 0x05fa0004
assert not regs[0x40004400]&(8|64)
cases.append('pending_reset_after_failed_ack')
print(json.dumps(dict(
    elf_sha256=hashlib.sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),
    passed=cases,timeout_ticks=18000,clock_hz=6000000,
    scope='Actual linked ARM plus modeled peripheral readiness, DMA count, TC and device time; no hardware claim'),indent=2))
