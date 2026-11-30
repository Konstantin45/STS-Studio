"""Compiled profile cache and bounded encoder-retry regression; no hardware access."""
import argparse
import json
import struct
import subprocess
import zlib
from pathlib import Path
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_READ
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_SP, UC_ARM_REG_PRIMASK

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('build',type=Path)
parser.add_argument('--expect-old',action='store_true')
args=parser.parse_args()
symbols={}
for line in subprocess.check_output(['arm-none-eabi-nm',str(args.build/'sts3215-f6p6.elf')],text=True).splitlines():
    f=line.split()
    if len(f)==3:symbols[f[2]]=int(f[0],16)
m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
for base,size in ((0x08000000,32768),(0x20000000,4096),(0x40005000,4096),(0x48000000,4096),(0xe000e000,4096),(0x40012000,4096),(0x1ffff000,4096),(0x40022000,4096)):
    m.mem_map(base,size)
m.mem_write(0x08000000,(args.build/'sts3215-f6p6.bin').read_bytes())
m.mem_write(symbols['_sdata'],bytes(m.mem_read(symbols['_sidata'],symbols['_edata']-symbols['_sdata'])))
sr=symbols['servo_regs_arr'];scratch=0x20000c40;end=0x08006ff0;i2c=0x40005400
uid=bytes(range(12));m.mem_write(0x1ffff7ac,uid)
m.mem_write(0x08006800,b'\xff'*2048)
def word(addr,value):m.mem_write(addr,struct.pack('<I',value&0xffffffff))
def val(name,size=4):return int.from_bytes(m.mem_read(symbols[name],size),'little')
def clock(now):
    word(symbols['cycles'],now);word(symbols['origin_counter'],0);word(0xe000e018,(-now)&0xffffff)
def call(name,*values):
    for r,v in zip((UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2),values):m.reg_write(r,v&0xffffffff)
    m.reg_write(UC_ARM_REG_SP,0x20001000);m.reg_write(UC_ARM_REG_LR,end|1)
    m.emu_start(symbols[name]|1,end,count=200000)
    assert m.reg_read(UC_ARM_REG_PC)==end,name
    return m.reg_read(UC_ARM_REG_R0)
def flash(machine,address,size,user):
    dest=machine.reg_read(UC_ARM_REG_R0)
    assert 0x08006800<=dest<0x08007000
    if address==symbols['flash_page_erase']:machine.mem_write(dest,b'\xff'*1024)
    else:
        value=machine.reg_read(UC_ARM_REG_R1)&65535
        assert int.from_bytes(machine.mem_read(dest,2),'little')&value==value
        machine.mem_write(dest,struct.pack('<H',value))
    machine.reg_write(UC_ARM_REG_PC,machine.reg_read(UC_ARM_REG_LR))
for name in ('flash_page_erase','flash_write_halfword'):
    m.hook_add(UC_HOOK_CODE,flash,begin=symbols[name],end=symbols[name])
m.hook_add(UC_HOOK_MEM_READ,lambda *unused:word(0x4002200c,0),begin=0x4002200c,end=0x4002200f)
def packet(op,tx,tail=b'',bank=0xa4):
    data=bytes([bank,op])+struct.pack('<I',tx)+tail;state=symbols['motor_ctrl_arr']
    m.mem_write(state+0x85,data);m.mem_write(state+0x105,bytes([len(data),1,0,1,3]));m.mem_write(sr+8,b'\0')
    return state

def status(bank=0xa3):
    assert call('reg_read',bank,scratch,32)==32
    return bytes(m.mem_read(scratch,32))
def command(op,tx,tail=b'',bank=0xa4):
    call('uart_dispatch',packet(op,tx,tail,bank));return status(0xa5 if bank==0xa5 else 0xa3)
def begin(tx,payload,generation=0):
    return command(1,tx,uid+struct.pack('<IHI',generation,len(payload),zlib.crc32(payload)))
def fill(tx,payload):
    for off in range(0,len(payload),32):assert command(2,tx,struct.pack('<H',off)+payload[off:off+32])[3]==0

def ready(now):
    clock(now)
    # This fixture's healthy stationary sample is native500 as well as raw500;
    # profile activation now publishes this tracked value immediately.
    word(symbols['encoder_ctrl_arr']+4,500);word(symbols['encoder_ctrl_arr']+28,500)
    word(symbols['pwm_ctrl_arr']+8,500);m.mem_write(sr+56,struct.pack('<H',500))
    for name in ('motor','stock'):m.mem_write(symbols[name],struct.pack('<4I',100,0,now&0xffffffff,3000))
    m.mem_write(symbols['paired_output'],struct.pack('<H',500));m.mem_write(symbols['previous_motor'],struct.pack('<H',500))
    m.mem_write(symbols['valid_output'],b'\1')
def bus_clear():
    for off in (0,4,20,24):word(i2c+off,0)
def tick(now,flags=0):clock(now);word(i2c+20,flags);return call('encoder_bus_tick')
call('servo_defaults_init');call('profile_boot')
m.mem_write(sr+9,struct.pack('<HH',0,4095));m.mem_write(sr+16,struct.pack('<H',700));m.mem_write(sr+18,b'\x0c')
m.mem_write(sr+48,struct.pack('<H',120));m.mem_write(sr+55,b'\x01'+struct.pack('<H',500));m.mem_write(sr+33,b'\0');m.mem_write(sr+40,b'\0');m.mem_write(sr+64,bytes(2))
ready(1_000_000)
payload=bytearray(446);payload[:8]=bytes((4,1,6,12,5,12,0,129));payload[264:266]=bytes((4,2));payload=bytes(payload)
assert begin(1001,payload)[3]==0
assert command(7,1001)[3]==7
fill(1001,payload)
assert command(7,1001)[3]==7
assert command(3,1001)[3]==0
verified_ram=bytes(m.mem_read(0x20000000,4096));verified_flash=bytes(m.mem_read(0x08006800,2048))
# Verify is tied to this immutable transaction, not just any earlier body.
assert command(7,1002)[3]==4
assert command(2,1001,bytes(2)+payload[:32])[3]==0
assert command(2,1001,bytes(2)+bytes(32))[3]==6
assert bytes(m.mem_read(0x08006800,2048))==verified_flash
m.mem_write(0x20000000,verified_ram)
counts=[]
def count(machine,address,size,user):counts.append(address)
hook=m.hook_add(UC_HOOK_CODE,count);m.ctl_remove_cache(0x08000000,0x08006800)
call('uart_dispatch',packet(7,1001))
m.hook_del(hook)
assert status()[3]==0 and status()[22]&8
n=len(counts)
assert (n>20000 if args.expect_old else n<400),n
# Legal MT phase at 2/3 of its deadline; model only one CPU cycle per
# PREVIEW instruction (a strict lower bound, not measured hardware timing).
m.mem_write(0x20000000,verified_ram);ready(2_000_000);bus_clear()
m.mem_write(symbols['phase'],b'\2');word(symbols['started'],2_000_000-4000)
word(symbols['stock_due'],2_006_000);m.mem_write(symbols['stock_pending'],b'\0')
word(i2c+20,1);before=bytes(m.mem_read(0x20000000,4096))
call('encoder_bus_tick');assert val('phase',1)==3 and val('motor')==100
m.mem_write(0x20000000,before);clock(2_000_000+(n+7)//8)
call('encoder_bus_tick')
assert val('phase',1)==(0 if args.expect_old else 3)
assert int.from_bytes(m.mem_read(symbols['motor']+4,4),'little')==int(args.expect_old)
print(json.dumps(dict(preview_instructions=n,single_cycle_lower_bound_us=n/48,starvation_reproduced=args.expect_old)))
if args.expect_old:raise SystemExit(0)
# Deliberate flash fault after VERIFY is outside the immutable protocol. VERIFY
# and COMMIT still detect it; no CRC is removed from durable activation.
m.mem_write(0x20000000,verified_ram)
m.mem_write(0x08006800+36+40,b'\1')
assert command(4,1001)[3]==7, status().hex()
assert command(3,1001)[3]==7 and command(7,1001)[3]==7
m.mem_write(0x08006800,verified_flash)
assert command(3,1001)[3]==0 and command(5,1001)[3]==0
assert command(7,1001)[3]==4
assert begin(1002,payload)[3]==0 and command(7,1002)[3]==7
fill(1002,payload);assert command(3,1002)[3]==0 and command(4,1002)[3]==0
assert command(7,1002)[3]==4
assert begin(1003,payload,1)[3]==0 and command(7,1003)[3]==7
assert command(5,1003)[3]==0
print('PASS verified-stage immutability, wrong token, ABORT/new-stage invalidation and intact VERIFY/COMMIT CRC.')

# Direct register-state fixtures model only peripheral events. No angle/count/
# timestamp may advance on NACK, stuck BUSY, timeout, or stale final bytes.
for start in (3_000_000,0xfffff000):
    ready(start);bus_clear();m.mem_write(symbols['stock_pending'],b'\0');m.mem_write(symbols['phase'],b'\0')
    word(symbols['stock_due'],start+6000);word(symbols['motor_due'],start)
    before=bytes(m.mem_read(symbols['motor'],16))
    tick(start);tick(start,0x400)
    after=bytes(m.mem_read(symbols['motor'],16))
    assert before[:4]+before[8:]==after[:4]+after[8:] and int.from_bytes(after[4:8],'little')==1
    assert ((val('motor_due')-start)&0xffffffff)==3000
    bus_clear();tick(start+2999);assert val('phase',1)==0
    tick(start+3000);assert val('phase',1)==2
    # Simulate both bytes already received but foreground publication delayed.
    m.mem_write(symbols['phase'],b'\10');m.mem_write(symbols['reg'],b'\4')
    tick(start+9000,0x40)
    assert val('phase',1)==0 and val('motor')==100
    # Due stock is serviced before another motor retry.
    bus_clear();assert tick(start+9000)==1
    clock(start+9000);assert call('encoder_bus_output_sample',500)==1
    bus_clear();result=tick(start+12000)
    if result:assert call('encoder_bus_output_sample',500)==1;tick(start+12000)
    assert val('phase',1)==2 and val('reg',1)==3
    # Restart reads register3 then4; old high/low bytes cannot become a sample.
    def event(flags,data=0):word(i2c+16,data);word(i2c+20,flags);return call('encoder_bus_tick')
    def byte(reg,data,first=False):
        word(i2c,0)
        if not first:event(0)
        event(1);event(2);assert int.from_bytes(m.mem_read(i2c+16,4),'little')==reg
        event(4);event(1);event(2);event(0x40,data);word(i2c,0);event(0)
    byte(3,501>>6,True);byte(4,(501<<2)&255)
    assert val('motor')==101 and val('previous_motor',2)==501
    assert int.from_bytes(m.mem_read(symbols['motor']+8,4),'little')==(start+12000)&0xffffffff
print('PASS motor normal-slot recovery, partial-read timeout, stock priority and fresh restart through clock wrap.')
# Paired AS policy after an established healthy output: NACK, missing events,
# and late completed/partial data never publish, then a due MT gets a turn.
for start in (4_000_000,0xfffff000):
    for fault in ('nack','timeout','late_complete','stuck_busy'):
        ready(start);bus_clear();m.mem_write(sr+65,b'\0')
        m.mem_write(symbols['phase'],b'\0');m.mem_write(symbols['stock_pending'],b'\0')
        word(symbols['stock_due'],start);word(symbols['motor_due'],start+1500)
        assert tick(start)==1;call('encoder_start_read',symbols['encoder_ctrl_arr'])
        before=bytes(m.mem_read(symbols['stock'],16));paired=val('paired_output',2)
        if fault=='nack':
            word(i2c+20,0x400);call('i2c_service_output',symbols['encoder_i2c_arr']);failure=start
        elif fault in ('timeout','stuck_busy'):
            if fault=='stuck_busy':word(i2c+24,2)
            tick(start+5999);assert m.mem_read(symbols['encoder_i2c_arr'],1)!=b'\7'
            tick(start+6000);failure=start+6000
        else:
            # IRQ finished but foreground was delayed beyond the acquisition's
            # deadline. A syntactically valid old angle must not acquire 'now'.
            m.mem_write(symbols['encoder_i2c_arr'],bytes((6,1,245)))
            raw_before=bytes(m.mem_read(symbols['encoder_ctrl_arr']+20,4))
            clock(start+6000);assert call('encoder_read_complete',symbols['encoder_ctrl_arr'])==0
            assert bytes(m.mem_read(symbols['encoder_ctrl_arr']+20,4))==raw_before
            failure=start+6000
        assert call('encoder_read_complete',symbols['encoder_ctrl_arr'])==0
        assert bytes(m.mem_read(symbols['stock'],16))==before and val('paired_output',2)==paired
        assert m.mem_read(sr+65,1)[0]&2
        bus_clear();tick(failure+1)
        after=bytes(m.mem_read(symbols['stock'],16))
        assert before[:4]+before[8:]==after[:4]+after[8:]
        assert int.from_bytes(after[4:8],'little')==1
        assert ((val('stock_due')-(failure+1))&0xffffffff)==6000
        # Even on consecutive AS errors, the pending output retry cannot
        # immediately monopolize the bus. MT may start when it is due.
        motor_start=max(failure+1,start+1500)
        tick(motor_start);assert val('phase',1)==2
        # Finish this motor read, then a fresh AS transfer in its normal slot.
        byte(3,501>>6,True);byte(4,(501<<2)&255)
        retry=failure+6001
        bus_clear();assert tick(retry)==1;call('encoder_start_read',symbols['encoder_ctrl_arr'])
        # Model completed two-byte AS data. State6 is consumed once only.
        m.mem_write(symbols['encoder_i2c_arr'],bytes((6,1,246)))
        clock(retry+300)
        assert call('encoder_read_complete',symbols['encoder_ctrl_arr'])==1
        assert val('stock')==101 and val('paired_output',2)==502
        assert int.from_bytes(m.mem_read(symbols['stock']+8,4),'little')==(retry+300)&0xffffffff
        assert call('encoder_read_complete',symbols['encoder_ctrl_arr'])==0
        assert m.mem_read(sr+65,1)[0]&2==0
print('PASS AS NACK/timeout/stuck-BUSY/late-complete rejection, motor fairness, ordinary-slot retry and clock wrap.')


# A UART delay after MT's outer timeout guard must be rechecked inside the
# atomic publication. Only the last clock read advances in this compiled test.
base=8_000_000;ready(base);bus_clear();m.mem_write(sr+65,b'\0')
m.mem_write(symbols['stock_pending'],b'\0');m.mem_write(symbols['phase'],b'\10')
m.mem_write(symbols['reg'],b'\4');word(symbols['started'],base-1000)
word(symbols['stock_due'],base+6000)
reads=[0]
def publication_delay(machine,address,size,user):
    reads[0]+=1
    if reads[0]==2:clock(base+6000)
hook=m.hook_add(UC_HOOK_CODE,publication_delay,begin=symbols['clock_now'],end=symbols['clock_now'])
m.ctl_remove_cache(0x08000000,0x08006800)
call('encoder_bus_tick');m.hook_del(hook)
assert reads[0]>=2 and val('motor')==100 and val('phase',1)==0
assert int.from_bytes(m.mem_read(symbols['motor']+8,4),'little')==base
print('PASS MT interrupted-publication deadline recheck leaves the old acquisition timestamp unchanged.')

# Optional AS diagnostics keep their tighter 0.5 ms transaction budget and
# retry in ordinary scheduler slack; they no longer impose a 100 ms pause.
for base in (9_000_000,0xfffff000):
    ready(base);bus_clear();m.mem_write(symbols['phase'],b'\0')
    m.mem_write(symbols['stock_pending'],b'\2');word(symbols['started'],base)
    clock(base+1000);assert call('encoder_as_complete',14,123)==1
    assert call('reg_read',0xab,scratch,32)==32
    before=bytes(m.mem_read(scratch,32))
    m.mem_write(symbols['stock_pending'],b'\2');word(symbols['started'],base+3000)
    clock(base+6000);assert call('encoder_as_complete',14,999)==1
    assert call('reg_read',0xab,scratch,32)==32
    after=bytes(m.mem_read(scratch,32))
    assert before[12:20]==after[12:20] and before[22:24]==after[22:24]
    assert after[3]&1==0
    for attempt in range(12):
        now=base+7000+attempt*18000
        ready(now);bus_clear();m.mem_write(symbols['phase'],b'\0')
        word(symbols['motor_due'],now+3000);word(symbols['stock_due'],now+6000)
        assert tick(now)==1 and val('stock_pending',1)==2
        assert m.mem_read(symbols['encoder_i2c_arr']+5,1)==b'\7'
        call('encoder_start_read',symbols['encoder_ctrl_arr'])
        word(i2c+20,0x400);call('i2c_service_output',symbols['encoder_i2c_arr'])
        assert call('encoder_read_complete',symbols['encoder_ctrl_arr'])==0
        assert val('stock_pending',1)==0
print('PASS optional diagnostics reject late data and repeated failures retry at ordinary available slots through wrap.')

# Bus fault processing remains bounded; UART remains callable and the timer
# owns the unchanged lease deadline even if no later sensor acquisition works.
base=10_000_000;ready(base);bus_clear();m.mem_write(sr+65,b'\0')
assert command(1,9001,uid+struct.pack('<HHB',470,530,60),0xa5)[3]==0
assert command(2,9001,struct.pack('<HhH',1,10,6),0xa5)[3]==0
clock(base+250*6000+1);call('encoder_pwm_update')
assert status(0xa5)[10:12]==bytes((4,2)) and m.mem_read(sr+40,1)==b'\0'
print('PASS UART dispatch and hard timer-owned release remain available with missing acquisitions.')
# Sustained failures after a valid boot sample: neither sensor monopolizes the
# bus, while the other sensor and addressed diagnostics continue to progress.
for failed in ('motor','output'):
    base=20_000_000;ready(base);bus_clear();m.mem_write(sr+65,b'\0')
    m.mem_write(symbols['phase'],b'\0');m.mem_write(symbols['stock_pending'],b'\0')
    m.mem_write(symbols['scanning'],b'\0')
    word(symbols['stock_due'],base);word(symbols['motor_due'],base+1500)
    for repeat in range(16):
        now=base+repeat*(6000 if failed=='motor' else 12001)
        bus_clear();assert tick(now)==1;call('encoder_start_read',symbols['encoder_ctrl_arr'])
        if failed=='motor':
            m.mem_write(symbols['encoder_i2c_arr'],bytes((6,1,244)))
            assert call('encoder_read_complete',symbols['encoder_ctrl_arr'])==1
            for offset in (1500,4500):
                bus_clear();tick(now+offset);tick(now+offset,0x400)
            assert val('motor')==100 and val('stock')==101+repeat
        else:
            tick(now+6000);assert call('encoder_read_complete',symbols['encoder_ctrl_arr'])==0
            bus_clear();tick(now+6001);assert val('phase',1)==2
            byte(3,501>>6,True);byte(4,(501<<2)&255)
            assert val('stock')==100 and val('motor')==101+repeat
        assert call('reg_read',0xa1,scratch,70)==70
    error_at=symbols['motor' if failed=='motor' else 'stock']+4
    assert int.from_bytes(m.mem_read(error_at,4),'little')==(32 if failed=='motor' else 16)
print('PASS sustained MT and AS faults preserve other-sensor progress and UART reads, without stale publications.')
# Explicit motor BUSY stall: neither a pending low byte nor stale peripheral
# flags may bypass the same whole-transaction deadline.
base=30_000_000;ready(base);bus_clear();m.mem_write(sr+65,b'\0')
m.mem_write(symbols['stock_pending'],b'\0');m.mem_write(symbols['phase'],b'\0')
word(symbols['motor_due'],base);word(symbols['stock_due'],base+12000);word(i2c+24,2)
tick(base);assert val('phase',1)==1
tick(base+5999);assert val('phase',1)==1
tick(base+6000);assert val('phase',1)==0 and val('motor')==100
assert ((val('motor_due')-(base+6000))&0xffffffff)==3000
print('PASS motor stuck BUSY has the same bounded transaction deadline and normal-slot retry.')

# Count the new publication critical sections, without equating instructions
# to hardware elapsed time. Bus reset/reinit remains outside the MT mask.
def masked_call(name,*values):
    run=peak=0
    def track(machine,address,size,user):
        nonlocal run,peak
        run=run+1 if machine.reg_read(UC_ARM_REG_PRIMASK)&1 else 0
        peak=max(peak,run)
    h=m.hook_add(UC_HOOK_CODE,track);m.ctl_remove_cache(0x08000000,0x08006800)
    result=call(name,*values);m.hook_del(h)
    assert m.reg_read(UC_ARM_REG_PRIMASK)==0
    return result,peak
masks={}
for late in (False,True):
    base=40_000_000;ready(base);bus_clear();m.mem_write(symbols['stock_pending'],b'\1')
    word(symbols['started'],base);m.mem_write(symbols['encoder_i2c_arr'],bytes((6,1,245)))
    if late:clock(base+6000)
    result,peak=masked_call('encoder_read_complete',symbols['encoder_ctrl_arr'])
    assert result==int(not late)
    masks['AS late' if late else 'AS publish']=peak
base=50_000_000;ready(base);bus_clear();m.mem_write(sr+65,b'\0')
m.mem_write(symbols['stock_pending'],b'\0');m.mem_write(symbols['phase'],b'\10');m.mem_write(symbols['reg'],b'\4')
word(symbols['started'],base);_,masks['MT publish']=masked_call('encoder_bus_tick')
for reg in (0,7,14,27):
    ready(base);word(symbols['started'],base);m.mem_write(symbols['stock_pending'],b'\2')
    _,masks[f'AS diagnostic{reg}']=masked_call('encoder_as_complete',reg,100)
assert max(masks.values())<300,masks
print('Publication masked instruction counts:',masks)
