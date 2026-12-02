"""Real RX ISR/parser: transparent USB fragments, idle resync, CRC and overrun.

Usage: python test_reference_rx_gap.py RELEASE SP4_SLOT
Interrupt service gaps and UART overrun flags are modeled explicitly; this does
not claim that physically dropped UART bytes can be recovered by a timeout.
"""
import contextlib,hashlib,io,json,runpy,struct
from pathlib import Path

with contextlib.redirect_stdout(io.StringIO()):
    fixture=runpy.run_path(str(Path(__file__).with_name('test_reference_uart_arm.py')))
g=fixture['g'];m=g['m'];PC=g['UC_ARM_REG_PC']
fixture['fresh'].__globals__['overcurrent']=False
class Registers(dict):
    pause_at_feed=False
    def __setitem__(self,address,value):
        super().__setitem__(address,value)
        if self.pause_at_feed and address==0x40003000 and value==0xaaaa:g['pause']=True
regs=Registers(g['regs']);g['regs']=regs
body=b'\x01\x04\x02\xa0\x2c'
packet=b'\xff\xff'+body+bytes([~sum(body)&255])


def deliver(data,delayed=-1,delay=0,overrun=-1):
    for i,byte in enumerate(data):
        if i==delayed:
            # Foreground/sensor publication continues during a USB pause.
            # Do not manufacture a missed control period by freezing the CPU.
            end=g['ticks']+delay
            regs.pause_at_feed=True
            while g['ticks']<end:
                g['ticks']+=min(1200,end-g['ticks'])
                g['pause']=False
                m.emu_start(m.reg_read(PC)|1,0,count=200000)
                assert g['pause'],'Foreground did not return to the watchdog-feed loop boundary'
            regs.pause_at_feed=False
        if i==overrun:regs[0x4000441c]|=8
        g['rx'][:]=[byte];g['interrupt']();assert not g['rx']


def finish(expected,magic=b'FW1\0'):
    count=len(g['replies']);g['pause']=False
    start=g['ticks']
    m.emu_start(m.reg_read(PC)|1,0,count=100000)
    if not expected:
        assert len(g['replies'])==count and not g['pause']
        return
    assert g['pause'] and len(g['replies'])==count+1
    reply=g['replies'][-1]
    assert sum(reply[2:])&255==255
    if magic is not None:assert reply[5:9]==magic,reply.hex()
    assert g['ticks']-start<60000,'Complete packet waited for the inter-byte timeout'
    regs[0x40020048]=0;regs[0x4000441c]|=64;g['interrupt']()
    return reply


for gap in (300,12000,30000,54000): # 50us,2ms,5ms,9ms
    deliver(packet,delayed=4,delay=gap);finish(True)
deliver(packet,delayed=4,delay=66000) # >10ms abandons the incomplete prefix
finish(False)
deliver(packet);finish(True)
deliver(packet[:-1]+bytes([packet[-1]^1]),delayed=4,delay=30000)
finish(False)
deliver(packet[:-1]);finish(False)
g['ticks']+=66000
deliver(packet);finish(True)
deliver(packet,overrun=4);finish(False)
assert not regs[0x4000441c]&15
deliver(packet);finish(True)

near=(1<<32)-250
origin=struct.unpack('<I',m.mem_read(g['symbols']['origin_counter'],4))[0]
m.mem_write(g['symbols']['cycles'],struct.pack('<I',near))
g['ticks']=(near-origin)&0xffffffff
deliver(packet,delayed=4,delay=30000);finish(True)

assert g['request'](3,b'\xa4'+fixture['payload'],6)[4]==0
def frame(op,data):
    body=bytes([1,len(data)+2,op])+data
    return b'\xff\xff'+body+bytes([~sum(body)&255])
for sequence,gap in ((1,12000),(2,30000)):
    command=struct.pack('<4s12sIIIHHHH16H16B',b'BC\1\0',g['uid'],sequence,1,
                        1500000,0xffff,0xffff,0,0,*([0]*32))
    full=frame(3,b'\xae'+command)
    assert len(full)==91
    deliver(full,delayed=64,delay=gap)
    direct=finish(True,b'SR\1\0')
    assert len(direct)==126 and direct[4]==0
    assert g['request'](2,b'\xaf\x78',126)==direct
deliver(frame(3,b'\x28\0'),delayed=4,delay=30000)
assert finish(True,None)[4]==0 # Native STOP remains available after source ownership.
print(json.dumps(dict(elf_sha256=hashlib.sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),
    gap_ticks=60000,clock_hz=6000000,
    passed=['50us_2ms_5ms_9ms_fragments','11ms_idle_resync','bad_checksum_rejected','truncated_frame_no_dispatch',
            'hardware_overrun_rejected','fresh_packet_after_error','uint32_wrap','91byte_readonly_AE_split64_27',
            'inline_equals_AF','native_STOP','complete_packet_no_gap_wait'],
    scope='Actual ARM RX/parser with explicit service-time gaps and UART ORE; no electrical-timing or dropped-byte recovery claim'),indent=2))
