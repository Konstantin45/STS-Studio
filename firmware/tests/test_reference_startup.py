"""Execute an actual release Reset_Handler through UART DMA submission, offline.

Clock/ADC readiness is modeled; UART IRQs are injected explicitly. This is not
an electrical timing or automatic peripheral-interrupt simulation.
"""
import argparse,hashlib,json,subprocess
from pathlib import Path
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_CODE
from unicorn.arm_const import *
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('release',type=Path);parser.add_argument('slot',type=Path)
parser.add_argument('--uid',required=True);parser.add_argument('--out',type=Path)
args=parser.parse_args();release=args.release;slot=args.slot.read_bytes();uid=bytes.fromhex(args.uid)
assert len(uid)==12 and len(slot)==5120
manifest=json.loads((release/'manifest.json').read_text())
for name in ('sts3215-reference.bin','sts3215-reference.elf'):
    assert hashlib.sha256((release/name).read_bytes()).hexdigest()==manifest['artifacts'][name]['sha256']
sym={}
for row in subprocess.check_output(['arm-none-eabi-nm',str(release/'sts3215-reference.elf')],text=True).splitlines():
    fields=row.split()
    if len(fields)==3:sym[fields[2]]=int(fields[0],16)
m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
for address,size in ((0x08000000,32768),(0x20000000,4096),(0x48000000,4096),(0x1ffff000,4096)):
    m.mem_map(address,size)
m.mem_write(0x08000000,(release/'sts3215-reference.bin').read_bytes());m.mem_write(0x08006400,slot)
m.mem_write(0x1ffff7ac,uid)
regs={};ticks=0;instructions=0;minimum_sp=0x20001000;ready=False;rx=[];reply=None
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
    if a==0x4000441c:value=0xc0|(0x20 if rx else 0)
    if a==0x40004424:return rx.pop(0) if rx else 0
    return value&((1<<(size*8))-1)
def write(m,offset,size,value,user):
    global ready,reply
    a=offset+user
    regs[a]=regs.get(a,0)|value if a==0xe000e100 else value
    if a==0x40003000 and value==0xcccc and not ready:
        assert regs[0x40004400]==0x25;ready=True;m.emu_stop()
    if a==0x40020044 and value==0x91:
        assert regs[0x40004408]&0x80 and regs[0x40021014]&1
        assert regs[0x4002004c]==0x40004428
        reply=bytes(m.mem_read(regs[0x40020050],regs[0x40020048]));m.emu_stop()
def executed(m,address,size,user):
    global instructions,minimum_sp
    instructions+=1;minimum_sp=min(minimum_sp,m.reg_read(UC_ARM_REG_SP))
    assert address!=sym['Default_Handler'], 'Reached default exception handler'
m.mmio_map(0x40000000,0x30000,read,0x40000000,write,0x40000000)
m.mmio_map(0xe000e000,4096,read,0xe000e000,write,0xe000e000)
m.hook_add(UC_HOOK_CODE,executed)
m.reg_write(UC_ARM_REG_SP,0x20001000)
m.emu_start(sym['Reset_Handler']|1,0,count=2000000)
assert ready,hex(m.reg_read(UC_ARM_REG_PC))
enabled=regs.get(0xe000e100,0)
assert enabled==sum(1<<irq for irq in (13,23,28)),hex(enabled)
priorities={irq:regs.get(0xe000e400+irq,0) for irq in (13,23,28)}
assert priorities=={13:0x20,23:0x20,28:0x10},priorities
for number in range(32):
    if enabled&(1<<number):
        vector=int.from_bytes(m.mem_read(0x08000000+(16+number)*4,4),'little')
        assert vector and vector!=(sym['Default_Handler']|1), f'Enabled IRQ{number} routes to Default_Handler'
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
assert reply is not None,hex(m.reg_read(UC_ARM_REG_PC))
assert reply[:5]==b'\xff\xff\x01\x2e\x00' and reply[5:9]==b'FW1\0' and reply[9:21]==uid
assert reply[21:37].hex()==manifest['build_id']
assert reply[37:49].split(b'\0',1)[0].decode()==manifest['version']
assert sum(reply[2:])&255==255
report=dict(elf_sha256=hashlib.sha256((release/'sts3215-reference.elf').read_bytes()).hexdigest(),
    bootstrap_sha256=hashlib.sha256(slot).hexdigest(),startup_instructions=startup_instructions,
    total_instructions=instructions,minimum_stack=hex(minimum_sp),enabled_irqs=[13,23,28],
    irq_priority_bytes=priorities,uart_dma_reply=reply.hex(),
    scope='Actual Reset_Handler through UART DMA submission; modeled clock/ADC readiness, manually injected UART IRQ, no automatic I2C/ADC IRQ or electrical timing')
print(json.dumps(report,indent=2))
if args.out:args.out.write_text(json.dumps(report,indent=2)+'\n')
