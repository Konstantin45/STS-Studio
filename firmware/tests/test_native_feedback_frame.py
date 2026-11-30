"""Accepted AS -> native publication -> telemetry -> Dual input, without hardware.

Exercises the actual encoder publisher, including interrupt boundaries and
legacy/Dual transitions. The standalone outer-loop tests cover mapped-bin math.
"""
import struct
import sys
from pathlib import Path
from unicorn import UC_HOOK_CODE
from unicorn.arm_const import (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2,
    UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_PRIMASK, UC_ARM_REG_XPSR)

fixture=Path(__file__).with_name('test_device_elf.py')
context={'__name__':'native_frame_fixture'}
exec(fixture.read_text().split('# Compare the flash-efficient divider')[0],context)
m,s,call=context['m'],context['symbols'],context['call']
for base in (0x40013000,0x1ffff000,0x40022000):m.mem_map(base,4096)
m.mem_write(s['_sdata'],bytes(m.mem_read(s['_sidata'],s['_edata']-s['_sdata'])))
sr,pc,pid,ec,ei=(s[n] for n in ('servo_regs_arr','pwm_ctrl_arr','pid_state_arr','encoder_ctrl_arr','encoder_i2c_arr'))
scratch,end=0x20000c40,0x08006ff0
def word(address,value):m.mem_write(address,struct.pack('<I',value&0xffffffff))
def value(address):return struct.unpack('<i',m.mem_read(address,4))[0]
def clock(tick):
    word(s['cycles'],tick);word(s['origin_counter'],0);word(0xe000e018,(-tick)&0xffffff)
def ready(raw,tick):
    clock(tick);word(s['started'],tick-300)
    m.mem_write(s['stock_pending'],b'\1')
    m.mem_write(ei,bytes((6,raw>>8,raw&255)));m.mem_write(ei+5,b'\x0c')
    assert call('encoder_read_complete',ec)==1
def publish(raw,tick):
    ready(raw,tick);call('encoder_publish');call('pid_output_apply',pc)
    return value(pc+8)
def position():return int.from_bytes(m.mem_read(sr+56,2),'little')
def control_argument():
    captured=[]
    def entered(machine,address,size,user):
        if address==s['dual_position_output']:
            v=machine.reg_read(UC_ARM_REG_R0)
            captured.append(v-2**32 if v&0x80000000 else v)
            machine.emu_stop()
    hook=m.hook_add(UC_HOOK_CODE,entered)
    m.reg_write(UC_ARM_REG_R0,s['adc_state_arr']);m.reg_write(UC_ARM_REG_SP,0x20001000)
    m.reg_write(UC_ARM_REG_LR,end|1)
    m.emu_start(s['motor_output_apply']|1,end,count=80000)
    m.hook_del(hook)
    assert len(captured)==1,captured
    return captured[0]
def configure(enabled):
    m.mem_write(scratch,bytes((68,1,enabled,6,12,5,12,0)))
    assert call('reg_write',0xa0,scratch,8)==8

call('servo_defaults_init');call('usart1_baud_init',pc)
m.mem_write(ec,struct.pack('<9i',s['encoder_vtable'],0,0,0,0,0,0,0,0))
m.mem_write(sr+18,b'\x0c');m.mem_write(sr+33,b'\0')
m.mem_write(sr+40,b'\0');m.mem_write(sr+65,b'\0')
initial=bytes(m.mem_read(0x20000000,4096))
def reset(dual=1,zero=0,reversed=False):
    m.mem_write(0x20000000,initial)
    m.mem_write(s['config'],bytes((dual,6,12,5,12)))
    word(ec+32,zero)
    m.mem_write(sr+18,bytes((0x8c if reversed else 0x0c,)))
    m.reg_write(UC_ARM_REG_PRIMASK,0)

families=((0,[2527,2528,2528,2527]),(0,[4095,0,1,0,4095]),
          (85,[84,85,86,85,84]),(85,[2612,2613,2613,2612]),
          (0,[0,4095,4094,4095,0]))
for reversed in (False,True):
    for zero,raws in families:
        reset(zero=zero,reversed=reversed);prior=None;turn=0
        for n,raw in enumerate(raws):
            phase=((4095-raw if reversed else raw)-zero)&4095
            if prior is not None:
                if phase-prior>2048:turn-=1
                elif phase-prior< -2048:turn+=1
            expected=phase+4096*turn;prior=phase
            actual=publish(raw,1_000_000+6000*n)
            assert actual==value(ec+4)==value(ec+28)==expected,(zero,raw,actual,expected)
            assert position()==expected&4095
            assert control_argument()==expected
            assert int.from_bytes(m.mem_read(s['encoder_as_raw'],2),'little')==raw
print('PASS ten accepted AS/native frame families, both polarities/wrap signs, zero85, first read, telemetry and real Dual dispatch')

# The native PID retains its historical IIR, while a released activation must
# immediately re-publish the tracked coordinate before Hold/ARM can read R56.
reset(dual=0)
assert publish(2527,1_000_000)==2527
assert publish(2528,1_006_000)==2527 and value(ec+4)==2528
m.mem_write(s['warm'],b'\x10')
configure(1)
assert value(pc+8)==position()==2528 and control_argument()==2528
assert publish(2528,1_012_000)==2528 and value(ec+28)==2528
configure(0)
assert publish(2529,1_018_000)==2528  # Legacy behavior and latest seed retained.
assert publish(2531,1_024_000)==2530
print('PASS legacy IIR retained; released A0 transition immediately publishes raw native and seeds legacy return')

# A runtime override restored after profile rollback must use the same path.
reset(dual=0);publish(2527,1_000_000);publish(2528,1_006_000)
m.mem_write(scratch,bytes((1,6,12,5,12,0)))
call('dual_settings',scratch,1)
assert value(pc+8)==position()==control_argument()==2528
print('PASS restored Dual override publishes native without another AS sample')

# Profile load/PREVIEW uses the same explicit publisher (validated schema1
# profile is sufficient to isolate the frame transition from fit parameters).
reset(dual=0);publish(2527,1_000_000);publish(2528,1_006_000)
image=bytes((1,1,6,12,5,12,0,0))+bytes(256)
m.mem_write(scratch,image);assert call('coefficients_ok',scratch,len(image))==1
call('dual_load_profile',scratch)
assert value(pc+8)==position()==control_argument()==2528
print('PASS profile activation publishes native before immediate control/telemetry')

reset(dual=0);publish(2527,1_000_000);publish(2528,1_006_000)
m.mem_write(s['warm'],b'\x10');configure(1)
m.mem_write(s['motor'],struct.pack('<4I',20,0,1_006_000,3000))
packet=bytes((1,))+struct.pack('<I',41251)+bytes(12)+struct.pack('<HHB',2500,2550,60)
state=s['motor_ctrl_arr']
m.mem_write(state+0x85,b'\xa5'+packet)
m.mem_write(state+0x105,bytes((len(packet)+1,1,0,1,3)));m.mem_write(sr+8,b'\0')
call('uart_dispatch',state)
assert call('reg_read',0xa5,scratch,32)==32
receipt=bytes(m.mem_read(scratch,32))
assert receipt[3]==0 and receipt[10]==1 and struct.unpack_from('<HH',receipt,20)==(2528,2528)
print('PASS actual UART A5 ARM immediately after A0; native/raw origin2528/2528 without a new AS sample')

# With Dual disabled, mode3 and PWM/nonposition behavior remain native.
reset(dual=1);m.mem_write(sr+33,b'\3')
assert publish(2527,1_000_000)==2527 and publish(2528,1_006_000)==2527
m.mem_write(sr+33,b'\2');ready(2530,1_012_000);call('encoder_publish')
assert value(pc+8)==2530 and m.mem_read(ec+24,1)==b'\0'
m.mem_write(sr+33,b'\0');assert publish(2531,1_018_000)==2531
print('PASS legacy mode3, nonposition reset and first read on Dual reentry')

# Enumerate the actual short publication's IRQ-enabled instruction boundaries.
# At each boundary emulate the released UART A0 activation on a separate stack.
# No stale filtered result may overwrite the activation after it returns.
reset(dual=0);publish(2527,1_000_000);ready(2528,1_006_000)
m.mem_write(s['warm'],b'\x10');baseline=bytes(m.mem_read(0x20000000,4096))
boundaries=[];masked=maximum=0
def trace(machine,address,size,user):
    global masked,maximum
    if machine.reg_read(UC_ARM_REG_PRIMASK)&1:
        masked+=1;maximum=max(maximum,masked)
    else:
        masked=0;boundaries.append(address)
hook=m.hook_add(UC_HOOK_CODE,trace);m.ctl_flush_tb();call('encoder_publish');m.hook_del(hook)
assert boundaries and 0<maximum<400,(boundaries,maximum)
for target in range(len(boundaries)):
    m.mem_write(0x20000000,baseline);m.reg_write(UC_ARM_REG_PRIMASK,0)
    seen=0;paused=False
    def pause(machine,address,size,user):
        global seen,paused
        if not machine.reg_read(UC_ARM_REG_PRIMASK)&1:
            if seen==target:paused=True;machine.emu_stop()
            seen+=1
    hook=m.hook_add(UC_HOOK_CODE,pause)
    m.ctl_flush_tb()
    m.reg_write(UC_ARM_REG_SP,0x20001000);m.reg_write(UC_ARM_REG_LR,end|1)
    m.emu_start(s['encoder_publish']|1,end,count=80000);m.hook_del(hook)
    assert paused
    cpu=m.context_save()
    # Unicorn does not implement exception stacking; preserve foreground CPU
    # and use disjoint stack memory, as in the maintained UART interleavings.
    m.reg_write(UC_ARM_REG_XPSR,m.reg_read(UC_ARM_REG_XPSR)&~((3<<25)|(63<<10)))
    m.mem_write(scratch,bytes((68,1,1,6,12,5,12,0)))
    m.reg_write(UC_ARM_REG_R0,0xa0);m.reg_write(UC_ARM_REG_R1,scratch);m.reg_write(UC_ARM_REG_R2,8)
    m.reg_write(UC_ARM_REG_SP,0x20000c00);m.reg_write(UC_ARM_REG_LR,end|1)
    m.emu_start(s['reg_write']|1,end,count=80000)
    assert m.reg_read(UC_ARM_REG_R0)==8
    m.context_restore(cpu)
    m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,end,count=80000)
    assert value(pc+8)==value(ec+4)==2528,(target,value(pc+8),value(ec+4))
    call('pid_output_apply',pc)
    assert position()==control_argument()==2528,target
print('PASS UART activation at',len(boundaries),'publication boundaries; longest mask',maximum,'instructions')

for dual in (0,1):
    reset(dual=dual);ready(500,1_000_000);masked=maximum=0;boundaries=[]
    hook=m.hook_add(UC_HOOK_CODE,trace);m.ctl_flush_tb();call('encoder_publish');m.hook_del(hook)
    assert 0<maximum<400 and value(pc+8)==value(ec+4)==500,maximum
    print('PASS first-read publication, Dual',dual,'longest mask',maximum,'instructions')

# Preserve callers' existing IRQ mask ownership.
reset();ready(500,1_000_000);m.reg_write(UC_ARM_REG_PRIMASK,1)
call('encoder_publish');assert m.reg_read(UC_ARM_REG_PRIMASK)==1
print('PASS nested publication mask ownership')
