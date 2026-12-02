"""Actual ARM1 -> AD UART path with explicitly modeled fresh sensors/ADC.

Usage: python test_reference_uart_arm.py RELEASE SP4_SLOT
The handler, core construction and DMA/TC paths are real ELF instructions;
sensor publication fields below are fixture inputs, not acquisition validation.
"""
import contextlib
import hashlib
import io
import json
from pathlib import Path
import runpy
import struct
from unicorn import UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_PRIMASK, UC_ARM_REG_R1, UC_ARM_REG_R2

with contextlib.redirect_stdout(io.StringIO()):
    fixture=runpy.run_path(str(Path(__file__).with_name('test_reference_tx_completion.py')))
g=fixture['interrupt'].__globals__
m,symbols=g['m'],g['symbols']
minimum_sp=0x20001000
overcurrent=False
inspected=[]
snapshot_bytes=92 if 'temperature_observation' in symbols else 88


def inspect_input(cpu,address,size,user):
    inspected.append((bytes(m.mem_read(cpu.reg_read(UC_ARM_REG_R1),snapshot_bytes)),
                      cpu.reg_read(UC_ARM_REG_R2)))


m.hook_add(UC_HOOK_CODE,inspect_input,begin=symbols['inspect'],end=symbols['inspect'])


def stack(cpu,address,size,user):
    global minimum_sp
    minimum_sp=min(minimum_sp,cpu.reg_read(UC_ARM_REG_SP))


def u32(name,value,offset=0):
    m.mem_write(symbols[name]+offset,struct.pack('<I',value&0xffffffff))


def fresh(cpu,address,size,user):
    origin=struct.unpack('<I',m.mem_read(symbols['origin_counter'],4))[0]
    base=struct.unpack('<I',m.mem_read(symbols['cycles'],4))[0]
    now=(base+((origin+g['ticks']-base)&0xffffff))&0xffffffff
    for name in ('motor','stock'):
        u32(name,10);u32(name,0,4);u32(name,now,8)
    for name in ('current_tick','voltage_tick','temperature_tick','pwm_changed_at'):
        u32(name,now)
    for name,value in (('current_valid',1),('voltage_valid',1),('temperature_samples',3)):
        m.mem_write(symbols[name],bytes([value]))
    m.mem_write(symbols['current_native'],struct.pack('<h',1000 if overcurrent else 0))
    m.mem_write(symbols['servo_regs_arr']+65,b'\0')
    if snapshot_bytes==92:u32('temperature_observation',400|(4095<<12)|(40<<24))


m.hook_add(UC_HOOK_CODE,fresh,begin=symbols['clock_sample'],end=symbols['clock_sample'])
m.hook_add(UC_HOOK_CODE,stack)
fresh(None,0,0,None)
payload=struct.pack('<4s12sIIiiiiIIIH',b'ARM1',g['uid'],1,1500000,
                    -20000000,20000000,-8192,12288,310,18000,18000,120)
reply=g['request'](3,b'\xa4'+payload,6)
assert reply[4]==0,dict(reply=reply.hex(),bound=m.mem_read(symbols['bound'],1).hex(),
    native=m.mem_read(symbols['native']+8,88).hex(),faults=m.mem_read(symbols['faults'],4).hex(),
    profiles=m.mem_read(symbols['profiles'],24).hex(),source=m.mem_read(symbols['source_bank'],120).hex())
assert m.mem_read(symbols['bound'],1)==b'\1'
# sb_state ARM ABI: config28 + limits32 + two pointers8 + frozen120 + nine u32.
state=symbols['source_bank']+224
assert m.mem_read(state,4)==b'\1\0\0\0' # ready, seen, leased, stopped
assert m.reg_read(UC_ARM_REG_PRIMASK)==0
descriptors=[]
for _ in range(5):
    r=g['request'](2,b'\xad\x28',46)
    assert r[4]==0 and r[5:7]==b'SB',r.hex()
    descriptors.append(r[5:-1].hex())
assert len(set(descriptors))==1
inline=bool(struct.unpack_from('<I',bytes.fromhex(descriptors[0]),36)[0]&32)
assert g['request'](2,b'\xa0\x2c',50)[5:9]==b'FW1\0'
receipts=[]
for sequence in (1,2):
    command=bytearray(84)
    # Read-only source cycle: no reference, effort, PWM or gain write.
    struct.pack_into('<4s12sIIIHHHH',command,0,b'BC\1\0',g['uid'],sequence,1,
                     60000,0xffff,0xffff,0,0)
    direct=g['request'](3,b'\xae'+command,126 if inline else 6)
    assert direct[4]==0
    accepted=bytes(m.mem_read(symbols['source_bank']+188,8)) # sequence/deadline
    receipt=g['request'](2,b'\xaf\x78',126)
    assert receipt[4]==0 and receipt[5:9]==b'SR\1\0'
    assert struct.unpack_from('<II',receipt,9)==(sequence,1)
    receipts.append(receipt[5:-1].hex())
    assert bytes(m.mem_read(symbols['source_bank']+188,8))==accepted
    if inline:assert direct==receipt,'AF recovery changed the inline frozen receipt'
fault_receipts=[]
if inline:
    # Preserve an asynchronous board cause even though native alarms are zero.
    # This is the real board_snapshot -> inspect -> UART rejection path.
    u32('faults',128)
    struct.pack_into('<I',command,16,3)
    rejected=g['request'](3,b'\xae'+command,126)
    assert rejected[4]==0 and rejected[5:9]==b'SR\1\6'
    assert struct.unpack_from('<III',rejected,9)==(3,1,128),rejected.hex()
    assert g['request'](2,b'\xaf\x78',126)==rejected
    fault_receipts.append(rejected[5:-1].hex())
    assert g['request'](3,b'\xa4'+payload,6)[4]==0

overcurrent=True;g['ticks']+=6000
assert g['request'](2,b'\xad\x28',46)[4]==0
assert m.mem_read(state+3,1)==b'\1' and m.mem_read(state+2,1)==b'\0'
assert m.reg_read(UC_ARM_REG_PRIMASK)==0
if inline:
    struct.pack_into('<I',command,16,1)
    rejected=g['request'](3,b'\xae'+command,126)
    assert rejected[5:9]==b'SR\1\6'
    assert struct.unpack_from('<III',rejected,9)==(1,1,4),rejected.hex()
    assert g['request'](2,b'\xaf\x78',126)==rejected
    fault_receipts.append(rejected[5:-1].hex())
assert minimum_sp>=symbols['_ebss']
first_failures=[]
for encoded in fault_receipts:
    raw=bytes.fromhex(encoded)
    if raw[108:112] in (b'FD1\0',b'FD2\0'):
        tick,=struct.unpack_from('<I',raw,104)
        snapshot=raw[16:104]+(raw[116:120] if raw[108:112]==b'FD2\0' else b'')
        assert (snapshot,tick) in inspected,'Diagnostic is not an actual inspect input'
        first_mask,=struct.unpack_from('<I',raw,112)
        assert first_mask==struct.unpack_from('<I',raw,12)[0]
        first_failures.append(dict(tick=tick,first_mask=first_mask,snapshot=raw[16:104].hex(),
            extension=raw[108:112].decode('ascii').rstrip('\0'),
            temperature_observation=struct.unpack_from('<I',raw,116)[0]))
print(json.dumps(dict(elf_sha256=hashlib.sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),
    arm_ack=reply.hex(),descriptor_reads=len(descriptors),descriptor=descriptors[0],
    faulted_session_descriptor_read=True,minimum_sp=hex(minimum_sp),static_ram_end=hex(symbols['_ebss']),
    modeled_stack_bytes=0x20001000-minimum_sp,
    inline_receipts=inline,readonly_ae_af_cycles=len(receipts),receipts=receipts,
    fault_receipts=fault_receipts,
    first_failures=first_failures,
    scope='Actual ARM UART/ARM1/core bind/AD handler; modeled healthy sensor/ADC publications and peripheral timing; no motion command'),indent=2))
