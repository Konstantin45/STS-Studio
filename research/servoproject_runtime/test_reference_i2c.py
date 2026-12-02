"""Actual generated ARM acquisition against peripheral events; no hardware."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import struct
import subprocess
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_SP, UC_ARM_REG_PRIMASK
from lean_platform_sources import prepare

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]


def build(out, baseline=None):
    out.mkdir(parents=True,exist_ok=True)
    generate=prepare
    if baseline:
        # The immutable pre-refactor extractor supplies a like-for-like link.
        old=out/'old_generator.py'
        old.write_bytes(baseline.read_bytes())
        (out/'lean_board.h').write_bytes((HERE/'lean_board.h').read_bytes())
        for name in ('reference_i2c.c','reference_i2c.h'):
            if (baseline.parent/name).exists():
                (out/name).write_bytes((baseline.parent/name).read_bytes())
        spec=importlib.util.spec_from_file_location('old_generator',old)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        generate=module.prepare
    source=out/'source';generate(ROOT/'firmware',source)
    (out/'fixture.c').write_text('''#include <stdint.h>
uint8_t encoder_i2c_arr[28],servo_regs_arr[88],encoder_ctrl_arr[36];
volatile uint8_t *const servo_regs=servo_regs_arr;
void lean_deadline_irq(uint32_t now){(void)now;}
void lean_deadline_poll(void){} void lean_profile_poll(void){}
volatile uint32_t gap_faults;
void lean_motor_gap(void){++gap_faults;}
int motion_exclusive(void){return 0;}
int main(void){for(;;){}}
''')
    (out/'fixture.ld').write_text('''MEMORY { FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 32K
RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 4K }
_estack = 0x20001000;
SECTIONS { .isr_vector : { KEEP(*(.isr_vector)) } >FLASH
.text 0x080000cc : { *(.text*) *(.rodata*) } >FLASH
.init_array : { __init_array_start = .; __init_array_end = .; } >FLASH
.ARM.exidx : { *(.ARM.exidx*) } >FLASH
.data : { _sdata = .; *(.data*) _edata = .; } >RAM AT>FLASH
_sidata = LOADADDR(.data);
.bss (NOLOAD): { *(.bss*) *(COMMON) } >RAM
.noinit (NOLOAD): { *(.noinit*) } >RAM }
''')
    flags=['-mcpu=cortex-m3','-mthumb','-Oz','-flto','-DGD32F130_150','-fno-strict-aliasing','-ffunction-sections','-fdata-sections','-I'+str(source),'-I'+str(ROOT/'firmware/lib/CMSIS'),'-I'+str(ROOT/'firmware/lib/SPL/Include')]
    objects=[]
    names=['sensor_bus','sensor_i2c','sensor_output','hardware_init']
    if (source/'as5600.c').exists():names.append('as5600')
    for name in names:
        obj=out/(name+'.o');objects.append(str(obj))
        subprocess.run(['arm-none-eabi-gcc',*flags,'-c',str(source/(name+'.c')),'-o',str(obj)],check=True)
    obj=out/'fixture.o';objects.append(str(obj))
    subprocess.run(['arm-none-eabi-gcc',*flags,'-c',str(out/'fixture.c'),'-o',str(obj)],check=True)
    obj=out/'startup.o';objects.append(str(obj))
    subprocess.run(['arm-none-eabi-gcc',*flags,'-c',str(ROOT/'firmware/linker/startup_gd32f130.s'),'-o',str(obj)],check=True)
    elf=out/'acquisition.elf'
    roots=['encoder_init','encoder_bus_init','encoder_bus_tick','encoder_start_read','encoder_read_complete','I2C0_ER_IRQHandler','lean_sensor_snapshot','encoder_pwm_update','encoder_ctrl_arr','encoder_as_raw']
    if 'as5600' in names:roots+=['encoder_as_read','as_command','as_profile_hyst']
    subprocess.run(['arm-none-eabi-gcc',*flags,'-nostartfiles','-T'+str(out/'fixture.ld'),'-Wl,--gc-sections',*[f'-Wl,-u,{n}' for n in roots],*objects,'-o',str(elf)],check=True)
    subprocess.run(['arm-none-eabi-objcopy','-O','binary',str(elf),str(out/'acquisition.bin')],check=True)
    return elf


class Device:
    def __init__(self,elf):
        self.s={}
        for line in subprocess.check_output(['arm-none-eabi-nm',str(elf)],text=True).splitlines():
            f=line.split()
            if len(f)==3:self.s[f[2]]=int(f[0],16)
        self.m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
        for base,size in ((0x08000000,32768),(0x20000000,4096),(0x48000000,4096),(0xe000e000,4096),(0x40012000,4096),(0x40021000,4096)):
            self.m.mem_map(base,size)
        self.i2c=bytearray(4096)
        # Unicorn2.1.4 MEM_READ hooks corrupt ITSTATE on conditional peripheral
        # loads; real MMIO callbacks preserve execution of the same ARM bytes.
        self.m.mmio_map(0x40005000,4096,self.read,None,self.write,None)
        self.m.mem_write(0x08000000,elf.with_suffix('.bin').read_bytes())
        self.m.mem_write(self.s['_sdata'],bytes(self.m.mem_read(self.s['_sidata'],self.s['_edata']-self.s['_sdata'])))
        self.queue=[];self.writes=[]
        self.clock_reads=0;self.advance_on_read=0;self.advance_to=0
        self.m.hook_add(UC_HOOK_MEM_READ,self.clock_read,begin=0xe000e018,end=0xe000e01b)
        for name in ('motor','stock','previous_motor','total_motor','total_output','paired_output','encoder_as_raw'):
            length=16 if name in ('motor','stock') else 2 if name in ('previous_motor','paired_output','encoder_as_raw') else 4
            self.m.hook_add(UC_HOOK_MEM_WRITE,self.published,begin=self.s[name],end=self.s[name]+length-1)
        self.call('encoder_init')
        enabled=int.from_bytes(self.m.mem_read(0xe000e100,4),'little')
        assert enabled==1<<23,hex(enabled)
        assert self.m.mem_read(0xe000e400+23,1)==b'\x20'
        self.irq=int.from_bytes(self.m.mem_read(0x08000000+(16+23)*4,4),'little')
        assert self.irq==self.s['I2C0_ER_IRQHandler']|1
        assert self.irq!=(self.s['Default_Handler']|1), 'Enabled I2C IRQ points to Default_Handler'
        self.call('encoder_bus_init');self.now=1000000;self.clock(self.now)
        self.word(self.s['stock_due'],self.now);self.word(self.s['motor_due'],self.now+1500)
    def read(self,m,offset,size,u):
        if offset==0x410 and self.queue:self.word(0x40005410,self.queue.pop(0))
        return int.from_bytes(self.i2c[offset:offset+size],'little')
    def write(self,m,offset,size,value,u):
        self.i2c[offset:offset+size]=value.to_bytes(size,'little')
        if offset==0x410:self.writes.append(value)
    def clock_read(self,m,a,address,size,value,u):
        self.clock_reads+=1
        if self.advance_on_read==self.clock_reads:self.word(address,(-self.advance_to)&0xffffff)
    def published(self,m,a,address,size,value,u):
        # Error increments are foreground diagnostics, not sample publication.
        if address in (self.s['motor']+4,self.s['stock']+4):return
        assert m.reg_read(UC_ARM_REG_PRIMASK)==1,hex(address)
    def word(self,address,value):
        data=struct.pack('<I',value&0xffffffff)
        if 0x40005000<=address<=0x40005ffc:self.i2c[address-0x40005000:address-0x40005000+4]=data
        else:self.m.mem_write(address,data)
    def value(self,name,n=4):return int.from_bytes(self.m.mem_read(self.s[name],n),'little')
    def clock(self,now):
        self.now=now&0xffffffff
        self.word(self.s['cycles'],self.now);self.word(self.s['origin_counter'],0);self.word(0xe000e018,(-self.now)&0xffffff)
    def call(self,name,*values):
        for r,v in zip((UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2),values):self.m.reg_write(r,v&0xffffffff)
        self.m.reg_write(UC_ARM_REG_SP,0x20001000);self.m.reg_write(UC_ARM_REG_LR,0x08007ff1)
        self.m.emu_start((self.s[name] if isinstance(name,str) else name)|1,0x08007ff0,count=200000)
        assert self.m.reg_read(UC_ARM_REG_PC)==0x08007ff0,name
        return self.m.reg_read(UC_ARM_REG_R0)
    def tick(self,flags=0,now=None):
        if now is not None:self.clock(now)
        self.word(0x40005414,flags)
        result=self.call('encoder_bus_tick')
        if result:self.call('encoder_start_read',self.s['encoder_ctrl_arr'])
        self.call('encoder_read_complete',self.s['encoder_ctrl_arr'])
        return result
    def event(self,flags,data=(),irq=False):
        self.queue=list(data);self.word(0x40005414,flags)
        if irq:self.call(self.irq)
        else:self.tick(flags)
    def clear(self):
        self.word(0x40005400,1);self.word(0x40005414,0);self.word(0x40005418,0)
    def snapshot(self):
        self.call('lean_sensor_snapshot',0x20000e00)
        s=struct.unpack('<IIiIHH4IiIIHh',bytes(self.m.mem_read(0x20000e00,52)))
        assert s[5]==bool(s[6])|(bool(s[7])<<1)
        return (s[0],s[1],s[3],s[6],s[7],s[8],s[9],s[2]&0xffffffff,
                s[10]&0xffffffff,s[11],s[12],s[13],s[4],s[14])
    def output(self,value,irq=True,finish=True):
        self.clear();assert self.tick()==1,(self.now,self.value('stock_due'),self.value('stock_pending',1),self.value('phase',1),self.value('encoder_i2c_arr',1))
        self.finish_output(value,irq,finish)
    def finish_output(self,value,irq=True,finish=True):
        if not irq:self.word(0x40005404,0)
        for flag in (1,2,4,1,2):self.event(flag,irq=irq)
        self.event(4,(value>>8,value&255),irq)
        if finish:self.call('encoder_read_complete',self.s['encoder_ctrl_arr'])
        self.clear()
    def motor(self,value,finish=True):
        self.clear();assert self.tick()==0
        self.finish_motor(value,finish)
    def finish_motor(self,value,finish=True):
        for index,byte in enumerate((value>>6,(value<<2)&255)):
            for flag in (1,2,4,1,2):self.event(flag)
            self.event(0x40,(byte,))
            self.clear()
            if index==0:self.tick();self.tick()
            elif finish:self.tick()


class AddressClearDevice(Device):
    """Model the adjacent STAT0/STAT1 clear sequence observed in DP3.

    Other peripheral accesses end the pending clear sequence. This catches
    the ACK RMW inserted between the initial flag read and STAT1 in state5.
    """
    last_access=None
    def read(self,m,offset,size,u):
        value=super().read(m,offset,size,u)
        if offset==0x418 and self.last_access==('read',0x414):
            flags=int.from_bytes(self.i2c[0x414:0x418],'little')
            self.word(0x40005414,flags&~2)
        self.last_access=('read',offset)
        return value
    def write(self,m,offset,size,value,u):
        super().write(m,offset,size,value,u)
        self.last_access=('write',offset)


def checks(elf):
    # Dispatch actual IRQ23 for both address phases. Leaving ADDSEND set keeps
    # the event IRQ level asserted; physical DP3 observed 69 repeats in state5.
    address=AddressClearDevice(elf);address.clear();assert address.tick()==1
    for flag in (1,2,4,1,2):
        address.event(flag,irq=True)
        if flag==2:
            assert not int.from_bytes(address.i2c[0x414:0x418],'little')&2, \
                ('ADDSEND not cleared',address.value('encoder_i2c_arr',1))
    address.event(4,(0x02,0xbc),irq=True)
    address.call('encoder_read_complete',address.s['encoder_ctrl_arr'])
    assert address.snapshot()[12]==700
    for start in (1001500,0xfffffff0):
        d=Device(elf);d.output(4095);assert d.snapshot()[4]==1
        d.clock(start);d.word(d.s['motor_due'],start);d.word(d.s['stock_due'],start+6000)
        d.motor(16383);a=d.snapshot();assert a[11]==16383 and a[1]==start
        d.clock(start+3000);d.motor(1);b=d.snapshot();assert b[7]-a[7]==2 and b[1]==(start+3000)&0xffffffff
    # Output wrap, reversal and atomic raw/native publication keep their units.
    d.clock(d.value('stock_due'));d.output(1);assert d.snapshot()[8]==4097
    d.m.mem_write(d.s['servo_regs_arr']+18,b'\x80')
    d.clock(d.value('stock_due'));d.output(10);assert d.snapshot()[12]==4085 and d.value('encoder_as_raw',2)==10
    assert d.writes[:3]==[0x6c,12,0x6d],d.writes[:3]
    # All address/register/data sequences remain sensor-specific.
    assert [12,3,13,12,4,13] == [v for v in d.writes[3:9]],d.writes
    # Both sensor failures preserve last good count/time and retry in normal slots.
    for sensor in ('motor','output'):
        for fault in ('nack','timeout','busy','late'):
            for start in (2000000,0xfffff000):
                x=Device(elf);x.output(700);x.clock(start)
                x.word(x.s['stock_due'],start if sensor=='output' else start+12000)
                x.word(x.s['motor_due'],start if sensor=='motor' else start+3000)
                before=x.snapshot();x.clear()
                if fault=='busy':x.word(0x40005418,2)
                if fault=='late':
                    if sensor=='motor':x.motor(501,finish=False)
                    else:x.output(501,finish=False)
                    x.clock(start+6000)
                    if sensor=='motor':x.tick()
                    else:x.call('encoder_read_complete',x.s['encoder_ctrl_arr']);x.tick();x.tick()
                else:
                    x.tick(now=start)
                    if fault=='nack':
                        if sensor=='output':x.event(0x400,irq=True)
                        x.tick(0x400)
                    else:x.tick(now=start+6000);x.tick(now=start+12000 if sensor=='output' and fault=='busy' else start+6000)
                    if sensor=='output':x.tick()
                after=x.snapshot();index=3 if sensor=='motor' else 4
                assert after[index]==before[index],(sensor,fault,before,after)
                assert after[index-2]==before[index-2],(sensor,fault)
                assert after[index+2]==before[index+2]+1,(sensor,fault,before,after)
                x.clear()
                if sensor=='motor':
                    # A stale IRQ with no current peripheral event changes nothing.
                    x.word(x.s['stock_due'],x.now+12000);x.clock(x.value('motor_due'));x.tick()
                    state=x.value('encoder_i2c_arr',1);x.event(0,irq=True)
                    assert x.value('encoder_i2c_arr',1)==state
                    for flag in (1,2,4,1,2):x.event(flag)
                    x.event(0x40,(501>>6,));x.clear();x.tick();x.tick()
                    for flag in (1,2,4,1,2):x.event(flag)
                    x.event(0x40,((501<<2)&255,));x.clear();x.tick()
                    assert x.snapshot()[11]==501
                else:
                    x.clock(x.value('stock_due'));x.clear();started=x.tick()
                    if not started:started=x.tick()  # First poll may retire the intervening MT deadline.
                    assert started==1
                    x.finish_output(501,irq=False);assert x.snapshot()[12]==501
    # Invalid raw words preserve the last good output and recover next slot.
    for invalid in (4096,65535):
        x=Device(elf);x.output(700);before=x.snapshot()
        x.clock(x.value('stock_due'));x.output(invalid);x.tick()
        after=x.snapshot()
        assert after[4]==before[4] and after[2]==before[2] and after[6]==before[6]+1
        assert x.value('encoder_output_error')>>24==3
        x.clock(x.value('stock_due'));x.clear();started=x.tick()
        if not started:started=x.tick()
        assert started==1;x.finish_output(501);assert x.snapshot()[12]==501
        assert not bytes(x.m.mem_read(x.s['servo_regs_arr']+65,1))[0]&2
    # Deadline passes between the first poll clock and the atomic MT publication.
    for start in (3000000,0xfffff000):
        x=Device(elf);x.output(700);x.clock(start)
        x.word(x.s['stock_due'],start+12000);x.word(x.s['motor_due'],start)
        x.motor(501,finish=False);before=x.snapshot()
        x.clock(start+5999);x.clock_reads=0;x.advance_on_read=2;x.advance_to=start+6000
        x.tick();x.advance_on_read=0
        after=x.snapshot();assert after[3]==before[3] and after[5]==before[5]+1
    # IRQ masking restores its caller's state even when already masked.
    x=Device(elf)
    x.m.reg_write(UC_ARM_REG_PRIMASK,1);x.call(x.irq);assert x.m.reg_read(UC_ARM_REG_PRIMASK)==1
    # Scheduler-only model: instantaneous legal transfer events on each due slot.
    # This proves the 2k/1k cadence and priority, not physical bus latency.
    for origin in (1000000,0xfffff000):
        x=Device(elf);x.word(x.s['stock_due'],origin);x.word(x.s['motor_due'],origin+1500)
        mt=[];out=[]
        for elapsed in range(0,36000,100):
            x.clock(origin+elapsed);before=x.snapshot();started=x.tick()
            if started:x.finish_output(700)
            elif x.value('phase',1):x.finish_motor(1000)
            after=x.snapshot()
            if after[3]!=before[3]:mt.append(after[1])
            if after[4]!=before[4]:out.append(after[2])
        assert len(mt)==12 and len(out)==6,(mt,out)
        assert all((b-a)&0xffffffff==3000 for a,b in zip(mt,mt[1:]))
        assert all((b-a)&0xffffffff==6000 for a,b in zip(out,out[1:]))
    # Repeated AS NACK/timeout cannot monopolize the shared bus after a prior
    # valid output. MT still gets fresh slots; bootstrap-without-AS stays gated.
    for fault in ('nack','timeout'):
        x=Device(elf);x.output(700)
        for elapsed in range(100,60000,100):
            x.clock(1000000+elapsed);started=x.tick()
            if started:
                if fault=='nack':
                    x.event(0x400,irq=True);x.call('encoder_read_complete',x.s['encoder_ctrl_arr']);x.clear()
                # No event on timeout; the original outer deadline recovers it.
            elif not x.value('stock_pending',1) and x.value('phase',1):
                x.clear();x.tick() if x.value('phase',1)==1 else None
                x.finish_motor(1000)
        assert x.snapshot()[3]>=9 and x.snapshot()[6]>=4,(fault,x.snapshot())
    return {'fault_cases':16,'successful_retries':16,'invalid_raw_angle_cases':2,'final_publication_deadline_cases':2,
            'atomic_sample_publication':True,'adjacent_address_clear_phases':2,
            'normal_wrap_sign_sequences':True,'normal_2k_1k_cadence':True,'repeated_as_fault_fairness':True}


def motor_gap_checks(elf):
    # Previous START to current completion encloses both actual angle reads.
    # The prior transfer deliberately takes 5999ticks: completion-only checking
    # would accept the unsafe 9001tick window (only3002ticks since publication).
    cases=[]
    for origin in (2000000,0xffffe000):
        for window in (8999,9000,9001):
            d=Device(elf);d.output(700)
            d.clock(origin);d.word(d.s['motor_due'],origin)
            d.word(d.s['stock_due'],origin+30000)
            d.motor(16383,finish=False);d.clock(origin+5999);d.tick()
            before=d.snapshot();assert before[3]==1 and before[7]==16383
            assert d.value('gap_faults')==0
            d.clock(origin+window-1);d.motor(1,finish=False)
            d.clock(origin+window);d.tick();after=d.snapshot()
            if window<=9000:
                assert after[3]==2 and after[7]==16385 and after[1]==d.now
                assert d.value('gap_faults')==0
            else:
                assert after[3]==0 and after[7]==before[7] and after[1]==before[1]
                assert after[5]==before[5]+1 and d.value('gap_faults')==1
                assert d.m.reg_read(UC_ARM_REG_PRIMASK)==0
                # A new epoch seeds the observed angle; it never guesses turns.
                d.clock(d.value('motor_due'));d.motor(23)
                resumed=d.snapshot()
                assert resumed[3]==1 and resumed[7]==23 and resumed[1]==d.now
                assert d.value('gap_faults')==1
            cases.append(dict(origin=origin,window=window,rejected=window>9000))
    return dict(motor_gap_cases=cases,prior_transfer_duration=5999,
                first_sample_exempt=True,rejected_sample_not_published=True,
                recovery_reseeds=True,completion_timestamp_unchanged=True)


def motor_irq_checks(elf,negative=False):
    """MT bytes advance at the actual IRQ vector without foreground polling.

    Time is explicit: this represents peripheral events arriving while the
    foreground runs the core. It is not a measurement of hardware latency.
    """
    d=AddressClearDevice(elf);d.output(700);d.clock(1001500)
    d.word(d.s['stock_due'],d.now+12000);d.word(d.s['motor_due'],d.now)
    d.clear();d.tick()
    ien=lambda:int.from_bytes(d.i2c[0x404:0x408],'little')&0x700
    if negative:
        assert ien()==0
        d.event(1,irq=True)
        assert d.value('encoder_i2c_arr',1)==1
        return dict(irq_disabled=True,irq_does_not_advance=True)
    assert ien()==0x300
    # Polling before the hardware START event must not cancel the IRQ path.
    d.tick(0);assert ien()==0x300
    for index,byte in enumerate((501>>6,(501<<2)&255)):
        before=d.snapshot()
        for flag,state in ((1,4),(2,3),(4,2),(1,5),(2,8)):
            d.clock(d.now+50);d.event(flag,irq=True)
            assert d.value('encoder_i2c_arr',1)==state
            assert ien()==(0x700 if state==8 else 0x300)
            assert d.snapshot()[1:4]==before[1:4]
        d.clock(d.now+50);d.event(0x40,(byte,),irq=True)
        assert d.value('encoder_i2c_arr',1)==6 and ien()==0
        assert d.snapshot()[1:4]==before[1:4]
        # Main calls this AS consumer every iteration. An MT IRQ can complete
        # after its foreground step but before this call, for either byte.
        pending=bytes(d.m.mem_read(d.s['encoder_i2c_arr'],28))
        d.call('encoder_read_complete',d.s['encoder_ctrl_arr'])
        assert bytes(d.m.mem_read(d.s['encoder_i2c_arr'],28))==pending
        assert d.snapshot()[1:]==before[1:] and d.m.mem_read(d.s['servo_regs_arr']+65,1)==b'\0'
        d.event(0x40,(255,),irq=True)  # Old pending IRQ cannot reread a finished byte.
        assert d.value('encoder_i2c_arr',1)==6
        d.clear();d.tick();d.tick()
        if index==0:d.tick();assert ien()==0x300
    after=d.snapshot()
    assert after[3]==1 and after[11]==501 and after[1]==d.now
    # A terminal IRQ error still leaves publication/error accounting to foreground.
    d.clock(d.now+3000);d.word(d.s['motor_due'],d.now);d.clear();d.tick()
    before=d.snapshot();d.event(0x400,irq=True)
    assert d.value('encoder_i2c_arr',1)==7 and ien()==0
    assert d.snapshot()==before
    d.call('encoder_read_complete',d.s['encoder_ctrl_arr'])
    assert d.value('encoder_i2c_arr',1)==7 and d.snapshot()==before
    assert d.m.mem_read(d.s['servo_regs_arr']+65,1)==b'\0'
    d.tick();after=d.snapshot()
    assert after[3]==before[3] and after[1]==before[1] and after[5]==before[5]+1
    return dict(irq_vector=23,irq_only_motor_bytes=2,foreground_only_publication=True,
                no_event_preserves_irq=True,buffer_irq_enabled_only_for_single_rx=True,
                terminal_irq_error_accounted_once=True,as_consumer_preserves_mt_bytes_and_error=True)


def angle_only_checks(elf):
    removed=('encoder_as_read','encoder_as_complete','as_boot','as_next','as_complete',
             'as_command','as_profile_hyst','as_write_value','saved_hyst','last_diagnostic')
    assert not set(removed)&Device(elf).s.keys()
    # The retained raw API always selects RAW_ANGLE, even with an old diagnostic
    # register left in its parameter buffer. No register-data write can follow.
    for register in (7,8,11,14,26,27):
        d=Device(elf);d.clear()
        d.m.mem_write(d.s['encoder_i2c_arr']+5,bytes([register]))
        d.call('encoder_start_read',d.s['encoder_ctrl_arr']);d.finish_output(700)
        assert d.writes==[0x6c,0x0c,0x6d] and d.snapshot()[12]==700
    return dict(enabled_i2c_irq=23,irq_vector_routes_to_service=True,
                optional_as_diagnostics='unsupported',conf_reads_writes=False,
                removed_symbols=list(removed),raw_angle_only_cases=6)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('out',type=Path)
    parser.add_argument('--baseline-generator',type=Path);args=parser.parse_args()
    elf=build(args.out);result=checks(elf)
    images={'after':elf}
    if args.baseline_generator:
        images['before']=build(args.out/'baseline',args.baseline_generator)
        assert checks(images['before'])==result
        result['same_scenarios_pass_baseline']=True
        result['motor_irq_negative_control']=motor_irq_checks(images['before'],negative=True)
    result.update(angle_only_checks(elf))
    result.update(motor_gap_checks(elf))
    result.update(motor_irq_checks(elf))
    for name,path in images.items():
        fields=subprocess.check_output(['arm-none-eabi-size',str(path)],text=True).splitlines()[1].split()
        result[name]={'flash':int(fields[0])+int(fields[1]),'bss':int(fields[2]),
                      'elf_sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
    (args.out/'proof.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
