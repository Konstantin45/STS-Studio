"""Exercise DS3's published R67 timestamp, compatibility and bounded IRQ mask."""
import argparse
import struct
import subprocess
from pathlib import Path
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_READ
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_SP, UC_ARM_REG_PRIMASK

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('build',type=Path)
parser.add_argument('--legacy-build',type=Path)
args=parser.parse_args()

class Image:
    scratch=0x20000c40
    end=0x08006ff0
    def __init__(self,build):
        self.symbols={}
        for line in subprocess.check_output(['arm-none-eabi-nm',str(build/'sts3215-f6p6.elf')],text=True).splitlines():
            parts=line.split()
            if len(parts)==3:self.symbols[parts[2]]=int(parts[0],16)
        self.m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
        for address,size in ((0x08000000,32768),(0x20000000,4096),(0x40005000,4096),
                             (0x48000000,4096),(0xe000e000,4096),(0x40012000,8192),
                             (0x1ffff000,4096),(0x40022000,4096)):
            self.m.mem_map(address,size)
        binary=(build/'sts3215-f6p6.bin').read_bytes()
        self.m.mem_write(0x08000000,binary)
        s=self.symbols
        self.m.mem_write(s['_sdata'],bytes(self.m.mem_read(s['_sidata'],s['_edata']-s['_sdata'])))
        assert s['_sidata']+s['_edata']-s['_sdata']<=0x08006800
        assert s['_ebss']+0x500<=0x20001000
        self.sr=s['servo_regs_arr']
    def word(self,address,value):self.m.mem_write(address,struct.pack('<I',value&0xffffffff))
    def clock(self,now):
        self.word(self.symbols['cycles'],now)
        self.word(self.symbols['origin_counter'],0)
        self.word(0xe000e018,(-now)&0xffffff)
    def call(self,name,*args):
        for register,value in zip((UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2),args):self.m.reg_write(register,value)
        self.m.reg_write(UC_ARM_REG_SP,0x20001000);self.m.reg_write(UC_ARM_REG_LR,self.end|1)
        self.m.emu_start(self.symbols[name]|1,self.end,count=200000)
        assert self.m.reg_read(UC_ARM_REG_PC)==self.end,name
        return self.m.reg_read(UC_ARM_REG_R0)
    def read(self,address,length):
        self.m.mem_write(self.scratch,b'\xa5'*256)
        count=self.call('reg_read',address,self.scratch,length)
        output=bytes(self.m.mem_read(self.scratch,256))
        assert output[(0 if count==0xffffffff else count):]==b'\xa5'*(256-(0 if count==0xffffffff else count))
        return count,output[:0 if count==0xffffffff else count]

image=Image(args.build);m=image.m;s=image.symbols
for length in range(256):
    count,data=image.read(0xa1,length)
    assert count==(length if length in (60,70,72) else 0xffffffff),length
    if count!=0xffffffff:assert data[:4]==b'DS'+bytes([{60:1,70:2,72:3}[length],0])

masked_reads=[];runs=[];current=[0]
def instructions(machine,address,size,user):
    if machine.reg_read(UC_ARM_REG_PRIMASK):current[0]+=1
    elif current[0]:runs.append(current[0]);current[0]=0
def planner_read(machine,access,address,size,value,user):
    if address<=image.sr+68 and address+size>image.sr+67:
        masked_reads.append((address,size,machine.reg_read(UC_ARM_REG_PRIMASK)))
hook=m.hook_add(UC_HOOK_CODE,instructions)
read_hook=m.hook_add(UC_HOOK_MEM_READ,planner_read,begin=image.sr+64,end=image.sr+71)
m.ctl_remove_cache(0x08000000,0x08006800)
for now in (60000,0xfffffff0,0x40):
    for planner in (0,255,256,2048,4095,0x8012):
        image.clock(now);m.mem_write(image.sr+67,struct.pack('<H',planner))
        image.word(s['pwm_changed_at'],(now-123)&0xffffffff)
        image.word(s['pwm_sequence'],0xfffffffe)
        m.mem_write(s['applied_pwm'],struct.pack('<h',-47))
        _,legacy=image.read(0xa1,70);_,fresh=image.read(0xa1,72)
        assert fresh[:2]+b'\2'+fresh[3:70]==legacy
        assert struct.unpack_from('<I',fresh,8)[0]==now
        assert struct.unpack_from('<IIhH',fresh,60)==((now-123)&0xffffffff,0xfffffffe,-47,planner)
        assert m.reg_read(UC_ARM_REG_PRIMASK)==0
assert masked_reads and all(mask==1 for _,_,mask in masked_reads),masked_reads
m.hook_del(hook);m.hook_del(read_hook)
m.reg_write(UC_ARM_REG_PRIMASK,1);image.read(0xa1,72)
assert m.reg_read(UC_ARM_REG_PRIMASK)==1
m.reg_write(UC_ARM_REG_PRIMASK,0)
assert max(runs)<100,max(runs)
print('DS3 256 lengths, DS2 byte compatibility, planner mask and wrap passed; longest mask:',max(runs),'instructions')

# Queue a modeled asynchronous telemetry update at each instruction boundary.
# Respect PRIMASK just as an interrupt would: a pending update runs only after
# the short capture finishes. The returned clock/word must never cross epochs.
baseline=bytes(m.mem_read(0x20000000,4096));trace=[]
hook=m.hook_add(UC_HOOK_CODE,lambda machine,address,size,user:trace.append(address))
m.ctl_remove_cache(0x08000000,0x08006800)
image.read(0xa1,72);m.hook_del(hook)
for interrupt_at in range(len(trace)):
    m.mem_write(0x20000000,baseline);image.clock(60000)
    m.mem_write(image.sr+67,struct.pack('<H',255));step=[0];pending=[False];injected=[False]
    def interrupt(machine,address,size,user):
        if step[0]==interrupt_at:pending[0]=True
        step[0]+=1
        if pending[0] and not injected[0] and not machine.reg_read(UC_ARM_REG_PRIMASK):
            injected[0]=True
            image.clock(66000);machine.mem_write(image.sr+67,struct.pack('<H',256))
    hook=m.hook_add(UC_HOOK_CODE,interrupt);m.ctl_remove_cache(0x08000000,0x08006800)
    _,raw=image.read(0xa1,72);m.hook_del(hook)
    pair=(struct.unpack_from('<I',raw,8)[0],struct.unpack_from('<H',raw,70)[0])
    assert pair in ((60000,255),(66000,256)),(interrupt_at,pair)
print('DS3 clock/published-word interleavings passed:',len(trace),'boundaries')

# Actual native READ response: 72 data + 6 framing bytes fits the 128-byte TX bank.
image.call('servo_defaults_init')
state=s['motor_ctrl_arr'];uart=s['uart_state_arr'];tx=uart+0x90
m.mem_write(tx,b'\xa5'*128)
m.mem_write(state+0x85,bytes((0xa1,72)))
m.mem_write(state+0x105,bytes((2,1,0,1,2)))
m.mem_write(image.sr+5,b'\1');m.mem_write(image.sr+8,b'\0');m.mem_write(image.sr+65,b'\0')
image.call('uart_dispatch',state)
reply=bytes(m.mem_read(tx,78))
assert reply[:5]==bytes((255,255,1,74,0)) and reply[5:9]==b'DS\3\0'
assert sum(reply[2:])&255==255
assert bytes(m.mem_read(tx+78,50))==b'\xa5'*50
assert bytes(m.mem_read(uart+0x110,1))==bytes((78,))
print('DS3 native UART response length/checksum/capacity passed')

# The native copy refactor retains the previous address/count calculation and
# byte order. Its custom memcpy is also a forward byte loop, not a word copy.
legacy=Image(args.legacy_build) if args.legacy_build else None
if legacy:
    for subject in (image,legacy):
        subject.clock(0xfffff000)
        subject.m.mem_write(subject.symbols['motor'],struct.pack('<IIII',17,3,0xffffef00,6000))
        subject.m.mem_write(subject.symbols['stock'],struct.pack('<IIII',9,2,0xffffee00,9000))
        for name,value in (('total_motor',0xfffffffe),('servo_pwm_ticks',77),
                           ('pwm_changed_at',0xffffe000),('pwm_sequence',123)):
            subject.word(subject.symbols[name],value)
        for name,value in (('previous_motor',16382),('paired_output',2000),('applied_pwm',0xffd1)):
            subject.m.mem_write(subject.symbols[name],struct.pack('<H',value))
        subject.m.mem_write(subject.sr+42,struct.pack('<H',3000))
    for length in (60,70):assert image.read(0xa1,length)==legacy.read(0xa1,length)
    print('DS1/DS2 full-byte differential compatibility with 0.4.4 passed')
for subject in (image,legacy):
    if subject:subject.m.mem_write(subject.sr,bytes((i*37+19)&255 for i in range(400)))
for address in range(87):
    for length in range(256):
        count=(87-address)&255 if ((address-1+length)&255)>86 else length
        actual=image.read(address,length)
        expected=bytes(image.m.mem_read(image.sr+address,count))
        assert actual==(count,expected),(address,length)
        if legacy:assert legacy.read(address,length)==actual,(address,length)
print('Native READ exhaustive parity passed:',87*256,'address/length pairs', '(with 0.4.4 ELF)' if legacy else '')
