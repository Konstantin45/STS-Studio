"""Offline native cut-point and actual ARM reset/FMC/UART-setup checks."""
import argparse
import json
from pathlib import Path
import struct
import subprocess
import zlib
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_MEM_READ,UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_SP,UC_ARM_REG_PC
from build import build,HERE


def record():
    p=bytearray(b'\xff'*5120);struct.pack_into('<4sIHHI',p,0,b'SP4\0',7,4892,49,0)
    p[16:4908]=bytes([17])*4892;p[5048:5112]=bytes(64)
    struct.pack_into('<IHH',p,5112,zlib.crc32(p[:5112]),0,0x5a3c)
    return bytes(p)


def arm(out,slot,uid,expected,corrupt=False,gate=64):
    elf=out/'provisioner.elf';symbols={}
    for line in subprocess.check_output(['arm-none-eabi-nm',str(elf)],text=True).splitlines():
        f=line.split()
        if len(f)==3:symbols[f[2]]=int(f[0],16)
    m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
    for address,size in ((0x08000000,32768),(0x20000000,4096),(0x40000000,0x30000),(0x48000000,4096),(0xe000e000,4096),(0x1ffff000,4096)):
        m.mem_map(address,size)
    m.mem_write(0x08000000,b'\x55'*32768);m.mem_write(0x08000000,(out/'provisioner.bin').read_bytes())
    m.mem_write(0x08006400,slot);m.mem_write(0x1ffff7ac,uid)
    def word(a,v):m.mem_write(a,struct.pack('<I',v&0xffffffff))
    def read32(a):return int.from_bytes(m.mem_read(a,4),'little')
    word(0x48000014,gate)
    if corrupt:m.mem_write(symbols['pv_image']+123,b'\x71')
    status=0;writes=[];erases=[];ready=False;gate_off=False
    rx=[];tx=[];sent=False;reset=False;tc_seen=False;withhold_tc=False
    fragment_remaining=-1;fragment_ticks=0
    def read(m,access,a,size,value,user):
        nonlocal status,tc_seen
        if a==0x4002200c:word(a,status)
        if a==0x40021000 and read32(a)&(1<<24):word(a,read32(a)|(1<<25))
        if a==0x40021004 and read32(a)&3==2:word(a,read32(a)|8)
        if a==0xe000e018:word(a,(read32(a)-(1000 if withhold_tc else 1))&0xffffff)
        if a==0x4000441c:
            if sent and not rx:m.emu_stop()
            word(a,0x80|(0 if withhold_tc else 0x40)|(0x20 if rx else 0))
            if tx and not withhold_tc:tc_seen=True
        if a==0x40004424:
            if len(rx)==fragment_remaining:word(0xe000e018,(read32(0xe000e018)-fragment_ticks)&0xffffff)
            word(a,rx.pop(0) if rx else 0)
    def write(m,access,a,size,value,user):
        nonlocal status,ready,gate_off,sent,reset
        if a==0x48000028 and value&64:word(0x48000014,read32(0x48000014)&~64);gate_off=True
        if a==0x40022004 and value==0xcdef89ab:word(0x40022010,read32(0x40022010)&~128)
        if a==0x4002200c:status=0
        if a==0x40022010:
            if value in (1,66):assert symbols['__ramfunc_start']<=m.reg_read(UC_ARM_REG_PC)<symbols['__ramfunc_end']
            if value==66:
                address=read32(0x40022014);assert gate_off and not read32(0x48000014)&64
                assert 0x08006400<=address<=0x08007400 and address%1024==0
                erases.append(address);m.mem_write(address,b'\xff'*1024);status=32
            if value==1:status=32
        if 0x08000000<=a<0x08008000:
            assert gate_off and 0x08006400<=a and a+size<=0x08007800
            assert size==2;writes.append(a)
        if a==0x40004428:tx.append(value&255)
        if a==0x40004400 and value==5:
            if not ready:ready=True;m.emu_stop()
            elif tx:sent=True
        if a==0xe000ed0c and value==0x05fa0004:
            assert sent and tc_seen and not withhold_tc
            reset=True;m.emu_stop()
    m.hook_add(UC_HOOK_MEM_READ,read);m.hook_add(UC_HOOK_MEM_WRITE,write)
    m.reg_write(UC_ARM_REG_SP,0x20001000)
    m.emu_start(symbols['Reset_Handler']|1,0,count=8000000)
    assert ready and gate_off and read32(0x4002100c)&(1<<11)
    identity=bytes(m.mem_read(symbols['identity'],64))
    assert identity[:4]==b'PV1\0' and identity[4:16]==uid and identity[44]==expected,(identity.hex(),erases,writes[:5],writes[-5:])
    assert bytes(m.mem_read(0x08007800,2048))==b'\x55'*2048
    if expected==5:
        assert bytes(m.mem_read(0x08006400,5120))==record()
        assert writes[-1]==0x080077fe and len(erases)==5
    else:assert not erases and not writes,(erases,writes)
    assert m.mem_read(0x08000004,4)==struct.pack('<I',0x08007801)
    assert symbols['Reset_Handler']&~1==0x080000cc
    def frame(op,data=b'',node=1):
        body=bytes([node,len(data)+2,op])+data
        return b'\xff\xff'+body+bytes([~sum(body)&255])
    def exchange(request,want=None,allow_reset=False,fragment_at=-1,gap_ticks=0):
        nonlocal sent,tc_seen,fragment_remaining,fragment_ticks
        fragment_remaining=len(request)-fragment_at if fragment_at>=0 else -1
        fragment_ticks=gap_ticks
        assert not rx;rx.extend(request);tx.clear();sent=False;tc_seen=False
        m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=2000000)
        assert not rx
        if want is None:assert not tx and not reset;return
        assert bytes(tx)==want,(bytes(tx).hex(),want.hex())
        assert sent
        assert reset==allow_reset
    def reply(payload=b'',error=0):return frame(error,payload)
    exchange(frame(1),reply())
    exchange(frame(2,b'\xa0\x40'),reply(identity))
    for gap in (12000,30000,54000):
        exchange(frame(2,b'\xa0\x40'),reply(identity),fragment_at=4,gap_ticks=gap)
    exchange(frame(2,b'\xa0\x40'),fragment_at=4,gap_ticks=66000)
    exchange(frame(2,b'\xa0\x40')[:-1])
    exchange(frame(2,b'\xa0\x40'),reply(identity),fragment_at=0,gap_ticks=66000)
    for offset,count in ((0,120),(0x6400,120),(0x7788,120),(0x7800,120),(0x7fff,1)):
        exchange(frame(3,b'\xa1'+struct.pack('<HB',offset,count)),reply())
        exchange(frame(2,bytes([0xa2,count])),reply(bytes(m.mem_read(0x08000000+offset,count))))
    exchange(frame(3,b'\xa1\xff\x7f\x02'),reply(error=0x40))
    exchange(frame(2,b'\xa2\x02'),reply(error=0x40))
    exchange(frame(3,b'\x28\x01'),reply(error=0x40))
    exchange(frame(3,b'\x28\x00'),reply())
    exchange(frame(1,node=2));exchange(frame(1,node=254))
    damaged=bytearray(frame(3,b'\xa1\x00\x78\x78'));damaged[-1]^=1
    exchange(damaged);exchange(frame(1),reply())
    # Raw SysTick wraps in the middle of a packet; parser's extended clock does not.
    word(0xe000e018,3);exchange(frame(2,b'\xa0\x40'),reply(identity))
    # RESET cannot occur until TC, even when all bytes entered the UART.
    withhold_tc=True
    exchange(frame(8),reply())
    assert not reset
    withhold_tc=False
    exchange(frame(8),reply(),allow_reset=True)
    assert not read32(0x48000014)&64
    return dict(result=expected,erase_pages=len(erases),program_halfwords=len(writes),boot_unchanged=True,early_gate_off=True,
                uart='identity/full-flash windows/bounds/checksum/foreign/broadcast/torque-off/tick-wrap/reset-after-TC',
                gap_ticks=60000,fragment_gaps_ms=[2,5,9],over_gap_ms=11,truncated_no_dispatch=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('out',type=Path);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    source=a.out/'native';source.mkdir(exist_ok=True)
    (source/'flash_store.h').write_text('#include <stdbool.h>\n#include <stdint.h>\nbool reference_flash_erase(uint32_t,unsigned);\nbool reference_flash_program(uint32_t,const void*,unsigned);\n')
    native=a.out/'test-provisioner'
    subprocess.run(['gcc','-std=c11','-O2','-g','-fsanitize=address,undefined','-fno-omit-frame-pointer','-I'+str(source),'-I'+str(HERE),str(HERE/'provisioner.c'),str(HERE/'test_provisioner.c'),'-o',str(native)],check=True)
    subprocess.run([str(native)],check=True)
    uid=bytes(range(12));slot=a.out/'sp4.bin';slot.write_bytes(record())
    reports=[build(a.out/'program',uid.hex(),slot),build(a.out/'read-only',uid.hex()),
             build(a.out/'preservation-probe',uid.hex(),preservation_probe=True)]
    assert reports[-1]['padded_bytes']==0x6400 and reports[-1]['read_only']
    checks=[arm(a.out/'program',b'\xff'*5120,uid,5),arm(a.out/'program',record(),uid,4),
            arm(a.out/'program',record(),bytes([1])*12,2),arm(a.out/'program',record(),uid,3,True),
            arm(a.out/'read-only',record(),uid,1),arm(a.out/'preservation-probe',record(),uid,1)]
    proof=dict(builds=reports,arm=checks,hardware_tested=False)
    (a.out/'proof.json').write_text(json.dumps(proof,indent=2)+'\n');print(json.dumps(checks,indent=2))
