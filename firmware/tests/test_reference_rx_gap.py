"""Real RX ISR/parser: service-time jitter, idle resync, CRC and overrun.

Usage: python test_reference_rx_gap.py RELEASE SP4_SLOT
Interrupt service gaps and UART overrun flags are modeled explicitly; this does
not claim that physically dropped UART bytes can be recovered by a timeout.
"""
import contextlib,hashlib,io,json,runpy,struct
from pathlib import Path

with contextlib.redirect_stdout(io.StringIO()):
    fixture=runpy.run_path(str(Path(__file__).with_name('test_reference_tx_completion.py')))
g=fixture['interrupt'].__globals__;m=g['m'];regs=g['regs'];PC=g['UC_ARM_REG_PC']
body=b'\x01\x04\x02\xa0\x2c'
packet=b'\xff\xff'+body+bytes([~sum(body)&255])


def deliver(data,delayed=-1,delay=0,overrun=-1):
    for i,byte in enumerate(data):
        if i==delayed:g['ticks']+=delay
        if i==overrun:regs[0x4000441c]|=8
        g['rx'][:]=[byte];g['interrupt']();assert not g['rx']


def finish(expected):
    count=len(g['replies']);g['pause']=False
    m.emu_start(m.reg_read(PC)|1,0,count=20000)
    if not expected:
        assert len(g['replies'])==count and not g['pause']
        return
    assert g['pause'] and len(g['replies'])==count+1
    assert g['replies'][-1][5:9]==b'FW1\0'
    regs[0x40020048]=0;regs[0x4000441c]|=64;g['interrupt']()


deliver(packet,delayed=4,delay=300) # 50us service gap, no missing byte/error
finish(True)
deliver(packet,delayed=4,delay=720) # genuine idle beyond100us abandons prefix
finish(False)
deliver(packet);finish(True)
deliver(packet[:-1]+bytes([packet[-1]^1]),delayed=4,delay=300)
finish(False)
deliver(packet,overrun=4);finish(False)
assert not regs[0x4000441c]&15
deliver(packet);finish(True)

near=(1<<32)-250
origin=struct.unpack('<I',m.mem_read(g['symbols']['origin_counter'],4))[0]
m.mem_write(g['symbols']['cycles'],struct.pack('<I',near))
g['ticks']=(near-origin)&0xffffffff
deliver(packet,delayed=4,delay=300);finish(True)
print(json.dumps(dict(elf_sha256=hashlib.sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),
    passed=['50us_service_jitter','120us_idle_resync','bad_checksum_rejected','hardware_overrun_rejected','fresh_packet_after_error','uint32_wrap'],
    scope='Actual ARM RX/parser with explicit service-time gaps and UART ORE; no electrical-timing or dropped-byte recovery claim'),indent=2))
