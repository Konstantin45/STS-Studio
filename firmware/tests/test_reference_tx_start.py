"""Actual reset/RX/DMA path with a TE-idle-TC interleaving; no hardware.

Usage: python test_reference_tx_start.py RELEASE SP4_SLOT
Clock/ADC readiness and the TC peripheral event are modeled explicitly.
"""
import hashlib,json,struct,subprocess,sys
from pathlib import Path
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_CODE
from unicorn.arm_const import *
release=Path(sys.argv[1]);slot=Path(sys.argv[2]).read_bytes()
sym={}
for row in subprocess.check_output(['arm-none-eabi-nm',str(release/'sts3215-reference.elf')],text=True).splitlines():
    fields=row.split()
    if len(fields)==3:sym[fields[2]]=int(fields[0],16)
m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
for address,size in ((0x08000000,32768),(0x20000000,4096),(0x48000000,4096),(0x1ffff000,4096)):
    m.mem_map(address,size)
m.mem_write(0x08000000,(release/'sts3215-reference.bin').read_bytes());m.mem_write(0x08006400,slot)
uid=bytes(range(12));m.mem_write(0x1ffff7ac,uid)
regs={};ticks=0;instructions=0;minimum_sp=0x20001000;ready=False;rx=[];reply=None;pending_irq=False;injected=False
def read(m,offset,size,user):
    global ticks
    a=offset+user
    if a==0xe000e018:
        ticks+=10;return (-ticks)&0xffffff
    value=regs.get(a,0)
    if a==0x40021000 and value&(1<<24):value|=1<<25
    if a==0x40021004 and value&3==2:value|=8
    if a==0x40012408:
        assert regs.get(0x40021018,0)&0x200,'ADC calibrated without clock'
        value&=~12
    if a==0x4000441c:value=0x80|(regs.get(a,0)&0x40)|(0x20 if rx else 0)
    if a==0x40004424:return rx.pop(0) if rx else 0
    return value&((1<<(size*8))-1)
def write(m,offset,size,value,user):
    global ready,reply,pending_irq
    a=offset+user;previous=regs.get(a,0);regs[a]=value
    if a==0x40004400 and value&8 and not previous&8:
        regs[0x4000441c]=regs.get(0x4000441c,0)|0x40
    if a==0x40004420 and value&0x40:
        regs[0x4000441c]=regs.get(0x4000441c,0)&~0x40
    if a==0x40004400 and value&0x40 and regs.get(0x4000441c,0)&0x40:
        pending_irq=True
    if a==0x40003000 and value==0xcccc and not ready:
        assert regs[0x40004400]==0x25;ready=True;m.emu_stop()
    if a==0x40020044 and value==0x91:
        assert regs[0x40004400]&8,'DMA starts after early TC IRQ disabled transmitter'
        assert regs[0x40004408]&0x80 and regs[0x40021014]&1
        assert regs[0x4002004c]==0x40004428
        reply=bytes(m.mem_read(regs[0x40020050],regs[0x40020048]));m.emu_stop()
def executed(m,address,size,user):
    global instructions,minimum_sp
    if pending_irq:m.emu_stop();return
    instructions+=1;minimum_sp=min(minimum_sp,m.reg_read(UC_ARM_REG_SP))
    assert address!=sym['Default_Handler'], 'Reached default exception handler'
m.mmio_map(0x40000000,0x30000,read,0x40000000,write,0x40000000)
m.mmio_map(0xe000e000,4096,read,0xe000e000,write,0xe000e000)
m.hook_add(UC_HOOK_CODE,executed)
m.reg_write(UC_ARM_REG_SP,0x20001000)
m.emu_start(sym['Reset_Handler']|1,0,count=2000000)
assert ready,hex(m.reg_read(UC_ARM_REG_PC))
context=m.context_save();startup_instructions=instructions
body=b'\x01\x04\x02\xa0\x2c';request=b'\xff\xff'+body+bytes([~sum(body)&255])
irq=int.from_bytes(m.mem_read(0x08000000+(16+28)*4,4),'little')
assert irq==sym['USART1_IRQHandler']|1
for byte in request:
    m.context_restore(context);rx[:]=[byte]
    m.reg_write(UC_ARM_REG_LR,0x08007ff1)
    m.emu_start(irq,0x08007ff0,count=20000)
    assert not rx and m.reg_read(UC_ARM_REG_PC)==0x08007ff0
m.context_restore(context)
m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=2000000)
if pending_irq:
    pending_irq=False;injected=True
    main_context=m.context_save();m.reg_write(UC_ARM_REG_LR,0x08007ff1)
    m.emu_start(irq,0x08007ff0,count=20000)
    m.context_restore(main_context)
    m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=2000000)
assert not injected,'TC interrupt ran before the DMA transfer began'
assert reply is not None,hex(m.reg_read(UC_ARM_REG_PC))
assert reply[:5]==b'\xff\xff\x01\x2e\x00' and reply[5:9]==b'FW1\0' and reply[9:21]==uid
assert sum(reply[2:])&255==255
report=dict(elf_sha256=hashlib.sha256((release/'sts3215-reference.elf').read_bytes()).hexdigest(),
    bootstrap_sha256=hashlib.sha256(slot).hexdigest(),startup_instructions=startup_instructions,
    total_instructions=instructions,minimum_stack=hex(minimum_sp),uart_dma_reply=reply.hex(),
    early_tc_injected=injected,scope='TE activation sets TC in peripheral model; Actual Reset_Handler through UART DMA submission; modeled clock/ADC readiness, manually injected UART IRQ, no automatic I2C/ADC IRQ or electrical timing')
print(json.dumps(report,indent=2))
