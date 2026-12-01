"""Exercise the compiled GD32 diagnostic code with modeled I2C events."""
import struct
import json
import subprocess
import sys
import zlib
from pathlib import Path
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_SP, UC_ARM_REG_PRIMASK


build = Path(sys.argv[1])
elf = build / "sts3215-f6p6.elf"
symbols = {}
for line in subprocess.check_output(["arm-none-eabi-nm", str(elf)], text=True).splitlines():
    fields = line.split()
    if len(fields) == 3:
        symbols[fields[2]] = int(fields[0], 16)
m = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
for base, size in [(0x08000000, 32768), (0x20000000, 4096),
                   (0x40005000, 4096), (0x48000000, 4096), (0xe000e000, 4096), (0x40012000,4096)]:
    m.mem_map(base, size)
binary = elf.with_suffix(".bin").read_bytes()
m.mem_write(0x08000000, binary)
assert struct.unpack_from("<II",binary) == (0x20001000,0x08007801)
assert symbols["Reset_Handler"] & ~1 == 0x080000cc
assert len(binary) <= 0x6800 and symbols["_ebss"] + 0x500 <= 0x20001000
i2c = 0x40005400
scratch = 0x20000c40
def word(addr, n):
    m.mem_write(addr, struct.pack("<I",n))
def getword(addr):
    return int.from_bytes(m.mem_read(addr,4),"little")
def call(name, *args):
    for reg,num in zip((UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2),args):
        m.reg_write(reg,num)
    m.reg_write(UC_ARM_REG_SP,0x20001000)
    m.reg_write(UC_ARM_REG_LR,0x08006ff1)
    # Boot can verify CRCs for two complete 424-byte calibration profiles.
    m.emu_start(symbols[name] | 1,0x08006ff0,count=80000)
    assert m.reg_read(UC_ARM_REG_PC)==0x08006ff0, name
    return m.reg_read(UC_ARM_REG_R0)

# Compare the flash-efficient divider to exact integer truncation, including
# wide motor products, signed endpoints and divisors with the high bit set.
for n in (0, 1, -1, 2**32-1, 2**32, -(2**32+1), 2**46+719, -(2**57+7), 2**63-1, -2**63):
    for d in (1, 2, 3000, 10000, 120001, 375000, 2**31+17, 2**32-1):
        expected=(abs(n)//d)*(-1 if n<0 else 1)
        assert call('scaled_divide',n&0xffffffff,(n>>32)&0xffffffff,d)==expected&0xffffffff

def snapshot():
    assert call('reg_read',0xa1,scratch,60)==60
    data=bytes(m.mem_read(scratch,60))
    assert data[:4]==b'DS\x01\x00'
    return struct.unpack_from('<14I',data,4)
def event(flags, data=0):
    word(i2c+20,flags)
    word(i2c+16,data)
    return call("encoder_bus_tick")
def transaction(address,value):
    word(i2c,0)  # model the peripheral clearing START and STOP
    event(0); event(1)
    assert getword(i2c+16)==0x0c
    event(2)
    assert getword(i2c+16)==address
    event(4); event(1)
    assert getword(i2c+16)==0x0d
    event(2)
    assert getword(i2c)&0x200 and not getword(i2c)&0xc00
    event(0x40,value)
    word(i2c,0)
    event(0)

# Run the compiled mapping and lock side effects with a synthetic factory page.
m.mem_write(symbols['_sdata'],bytes(m.mem_read(symbols['_sidata'],symbols['_edata']-symbols['_sdata'])))
sr, page = symbols['servo_regs_arr'], symbols['eeprom_ctrl_arr']
call('servo_defaults_init')
call('servo_regs_load_eeprom',0)
assert [call('servo_apply_baud',0,n) for n in range(78,87)]==list(range(40,49))
page_data=bytes([3,10,0,9]+list(range(4,40))+[255,255,1,20,50,1,65,50,1])
m.mem_write(page,page_data)
call('eeprom_page_load_defaults',0)
assert bytes(m.mem_read(sr+78,9))==page_data[40:]
assert bytes(m.mem_read(sr+50,6))==bytes([3,0,50,0,0,1])
word(scratch,100)
call('reg_write',42,scratch,2)
assert m.mem_read(symbols['pid_state_arr'],1)==b'\x01'
call('reg_write',21,scratch,1)
assert bytes(m.mem_read(page,49))==page_data
motor_before=bytes(m.mem_read(symbols['pwm_ctrl_arr'],64))
def set_time(t):
    word(0xe000e018,(-t)&0xffffff)
    word(symbols['servo_pwm_ticks'],t//6000)
def timing():
    return snapshot()[:10]
for old_bank,length in ((0x90,64),(0x91,44),(0x92,48),(0x93,64)):
    assert call('reg_read',old_bank,scratch,length)==0xffffffff
assert call('reg_read',0xa1,scratch,59)==0xffffffff
initial_ram=bytes(m.mem_read(0x20000000,4096))
call('encoder_bus_init')
# Model every possible UART IDLE interrupt boundary during the first four motor
# acquisitions. The snapshot reader can only see the previous or next whole tuple.
def motor_publication():
    count,_,latest,gap=struct.unpack("<IIII",bytes(m.mem_read(symbols["motor"],16)))
    return (count,latest,gap,getword(symbols["total_motor"]),
            int.from_bytes(m.mem_read(symbols["previous_motor"],2),"little"))

allowed_motor={motor_publication()}
dual_arguments=[]
def check_motor_interrupt(machine,address,size,user_data):
    if not machine.reg_read(UC_ARM_REG_PRIMASK)&1:
        frame=motor_publication()
        assert frame in allowed_motor, ("partial motor angle/timestamp visible to UART",frame,allowed_motor)
    if address in (symbols["dual_motor_sample"],symbols["kinematics_sample"]):
        assert not machine.reg_read(UC_ARM_REG_PRIMASK)&1, "motor control or kinematics ran masked"
        if address==symbols["dual_motor_sample"]:
            dual_arguments.append(tuple(machine.reg_read(reg) for reg in (UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2)))

interrupt=m.hook_add(UC_HOOK_CODE,check_motor_interrupt)
for n in range(351):
    t=6000*n
    set_time(t)
    assert event(0)==1
    call('encoder_start_read',symbols['encoder_ctrl_arr'])
    assert event(0)==0
    m.mem_write(symbols['encoder_i2c_arr'],bytes([6,0x01,0xce]))
    assert call('encoder_read_complete',symbols['encoder_ctrl_arr'])==1
    for dt in (1500,4500):
        set_time(t+dt)
        raw=0x2ab0 if n==0 and dt==4500 else 0x2aaf
        if n<2:
            previous=motor_publication()
            allowed_motor={previous,(previous[0]+1,t+dt,3000 if previous[0] else 0,raw,raw)}
        transaction(3,raw>>6)
        transaction(4,(raw<<2)&0xff)
        if n<2:
            assert motor_publication() in allowed_motor and motor_publication()!=previous
            allowed_motor={motor_publication()}
    if n==1:
        m.hook_del(interrupt)
        assert dual_arguments==[(4500,1,3000),(7500,0xffffffff,3000),(10500,0,3000)]
assert snapshot()[11]==(462<<16)|0x2aaf
assert call('reg_read',0xaa,scratch,72)==72
current=bytes(m.mem_read(scratch,72))
for at in (8,40):
    tick,rate_tick,counts,speed,rpm,accel,epoch,valid,_=struct.unpack_from('<IIqiiiHBB',current,at)
    assert epoch==1 and valid==7 and counts==speed==rpm==accel==0 and tick>=rate_tick
hz,now,mc,me,ml,mg,sc,se,sl,sg=timing()
assert (hz,mc,me,mg,sc,se,sg)==(6000000,702,0,3000,351,0,6000)
# A missing motor must neither prevent stock scheduling nor touch PWM.
t=351*6000
set_time(t); assert event(0)==1; call('encoder_bus_output_sample',462)
set_time(t+1500); event(0); event(0x400)
assert timing()[3]==1
set_time(t+4499); event(0)
assert timing()[2:4]==(702,1)
set_time(t+4500); transaction(3,0x2aaf>>6); transaction(4,(0x2aaf<<2)&0xff)
assert timing()[2:4]==(703,1)  # Retry in the next normal 0.5 ms motor slot.
set_time(t+6000); assert event(0)==1; call('encoder_bus_output_sample',462)
set_time(t+7500); event(0)
assert timing()[2:4]==(703,1)
set_time(t+13501); event(0)
assert timing()[3]==2
assert event(0)==1; call('encoder_bus_output_sample',462)
assert bytes(m.mem_read(symbols['pwm_ctrl_arr'],64))==motor_before

# Exercise the physical register entry point, configuration guards, PWM limits
# and loss of either encoder while torque is enabled. No bench motion.
m.mem_write(sr+33,b'\x00')
m.mem_write(sr+40,b'\x00')
m.mem_write(sr+65,b'\x00')
m.mem_write(sr+48,struct.pack('<H',120))
def configure(mode):
    m.mem_write(scratch,bytes([68,1,mode,16,4,12,12]))
    return call('reg_write',0xa0,scratch,7)
def dual_state():
    assert call('reg_read',0xa0,scratch,32)==32
    return bytes(m.mem_read(scratch,32))
t=10000000
for n in range(1,33):
    call('dual_motor_sample',t+n*3000,0,3000)
    call('dual_output_sample',t+n*3000)
t+=32*3000
assert dual_state()[4:9]==bytes([0,6,12,5,12]) and call('dual_active')==0
assert configure(1)==7 and call('dual_active')==1
m.mem_write(sr+40,b'\x01')
assert configure(0)==0xffffffff
assert call('dual_position_output',500,510)==(-80)&0xffffffff
assert call('dual_position_output',500,400)==120
assert call('dual_position_output',500,1200)==(-120)&0xffffffff
call('dual_watch',t+9001)
assert m.mem_read(sr+40,1)==b'\x00' and dual_state()[9]==1
assert configure(1)==0xffffffff
for n in range(1,33):
    call('dual_motor_sample',t+9001+n*3000,45,3000)
    call('dual_output_sample',t+9001+n*3000)
t+=9001+32*3000
assert configure(1)==7
m.mem_write(sr+40,b'\x01')
assert call('dual_position_output',500,500)>0 # oppose forward motion
call('dual_motor_sample',t+9100,45,3000)
call('dual_watch',t+9100)
assert m.mem_read(sr+40,1)==b'\x00' and dual_state()[9]==2
assert configure(0)==7 and call('dual_active')==0
print('GD32 binary passed: valid settings, released startup, stock mode, 2:1 sampling, current snapshot, motor NACK/timeout, PI signs, torque caps, live-write rejection and both stale-sensor stops.')

# Inject a pending interrupt without this phase's flag; foreground can complete
# it when the flag arrives. Physical NACK and corrupt angles retain their cause.
state=symbols['encoder_i2c_arr']; detail=symbols['encoder_output_error']
m.mem_write(state,bytes([1]))
word(i2c+20,0);word(i2c+4,0x300)
call('i2c_service_output',state)
assert m.mem_read(state,1)==bytes([1]) and not (getword(i2c+4)&0x700)
word(i2c+20,1);call('i2c_service_output',state)
assert m.mem_read(state,1)==bytes([4])
word(i2c+20,0x400);call('i2c_service_output',state)
assert m.mem_read(state,1)==bytes([7]) and getword(detail)==0x01040400
m.mem_write(state,bytes([6,0xff,0xaa]))
assert call('encoder_read_complete',symbols['encoder_ctrl_arr'])==0
assert getword(detail)==0x0300ffaa
assert call('reg_read',0xa0,scratch,36)==36 and getword(scratch+32)==0x0300ffaa
print('GD32 binary passed deferred IRQ, physical NACK and invalid-angle fault detail.')

# Emulate the erase/program operations of the flash peripheral. All profile
# validation, UART dispatch, slot selection and controller code is compiled ARM.
m.mem_map(0x40022000,4096)
m.mem_map(0x1ffff000,4096)
uid=bytes(range(12))
m.mem_write(0x1ffff7ac,uid)
word(0x1ffff7e0,(4<<16)|32)
m.mem_write(0x08006800,b'\xff'*2048)
factory_region=bytes((i*19)%256 for i in range(4096))
m.mem_write(0x08007000,factory_region)
def emulate_fmc(machine,address,size,user):
    dest=machine.reg_read(UC_ARM_REG_R0)
    assert 0x08006800<=dest<0x08007000
    if address==(symbols['flash_page_erase'] & ~1):
        assert dest%1024==0
        machine.mem_write(dest,b'\xff'*1024)
    else:
        value=machine.reg_read(UC_ARM_REG_R1)&65535
        current=int.from_bytes(machine.mem_read(dest,2),'little')
        assert current & value == value
        machine.mem_write(dest,struct.pack('<H',value))
    machine.reg_write(UC_ARM_REG_PC,machine.reg_read(UC_ARM_REG_LR))
for function in ('flash_page_erase','flash_write_halfword'):
    addr=symbols[function] & ~1
    m.hook_add(UC_HOOK_CODE,emulate_fmc,begin=addr,end=addr)
# Hardware clears status bits on a one write. No errors in this peripheral.
m.hook_add(UC_HOOK_MEM_READ,lambda *args:word(0x4002200c,0),begin=0x4002200c,end=0x4002200f)
def bank(addr,size):
    assert call('reg_read',addr,scratch,size)==size
    return bytes(m.mem_read(scratch,size))
def request(op,tx,tail=b'',*,target=1,instruction=3,command_bank=0xa4):
    payload=bytes([command_bank,op])+struct.pack('<I',tx)+tail
    state=symbols['motor_ctrl_arr']
    m.mem_write(state+0x85,payload)
    m.mem_write(state+0x105,bytes([len(payload),1,0,target,instruction]))
    m.mem_write(sr+8,b'\0')
    call('uart_dispatch',state)
    return bank(0xa5 if command_bank==0xa5 else 0xa3,32)
def start_profile(tx,gen,data,identity=uid):
    return request(1,tx,identity+struct.pack('<IHI',gen,len(data),zlib.crc32(data)))
def fill(tx,data):
    for off in range(0,len(data),32):
        tail=struct.pack('<H',off)+data[off:off+32]
        for _ in range(2):
            status=request(2,tx,tail)
            assert status[3]==0 and int.from_bytes(status[20:22],'little')==off+len(data[off:off+32])
def active_bytes():
    return b''.join(bank(0xb0+i,32 if i<8 else 8) for i in range(9))

m.mem_write(sr+40,b'\0');m.mem_write(sr+5,b'\1')
call('profile_boot')
caps=bank(0xa2,40)
assert caps[:4]==b'SC\1\0' and caps[4:16]==uid
assert caps[38]&7==7
assert struct.unpack_from('<HH',caps,16)==(32,4) and caps[20:24]==bytes((1,1,2,127 | 128))
identity=bank(0xa6,32)
manifest=json.loads((build/'manifest.json').read_text())
assert identity[:4]==b'SF\1\0' and identity[4:16].rstrip(b'\0').decode()==manifest['version']
assert identity[16:].hex()==manifest['build_id']
assert struct.unpack_from('<IIHBB',caps,24)==(0,6000000,264,32,1)
factory=bytes([1,0,6,12,5,12,0,0])+bytes(256)
assert active_bytes()==factory
candidate=bytes([1,1,6,12,5,12,100,0])+bytes([17,18])*128
for op,target in ((3,254),(4,1),(0x83,254)):
    before=bank(0xa3,32)
    assert request(1,498,uid+struct.pack('<IHI',0,264,zlib.crc32(candidate)),target=target,instruction=op)==before
assert start_profile(101,0,candidate,bytes(12))[3]==3
m.mem_write(sr+40,b'\1');assert start_profile(101,0,candidate)[3]==2
m.mem_write(sr+40,b'\0');assert start_profile(101,0,candidate)[3]==0
assert request(2,101,struct.pack('<H',32)+candidate[:32])[3]==6
assert request(2,101,bytes(2)+candidate[:32])[3]==0
assert request(2,101,bytes(2)+bytes(32))[3]==6
assert request(4,101)[3]==7
call('profile_boot')
assert active_bytes()==factory
corrupt=candidate[:-1]+b'\0'
assert start_profile(100,0,candidate)[3]==0
fill(100,corrupt)
assert request(3,100)[3]==7 and request(4,100)[3]==7
assert request(5,100)[3]==0 and active_bytes()==factory
assert start_profile(101,0,candidate)[3]==0
fill(101,candidate)
assert request(3,101)[3]==0
assert active_bytes()==factory
assert request(7,101)[22]&8 and dual_state()[4]==1
assert int.from_bytes(bank(0xa7,16)[4:8],'little')==zlib.crc32(candidate)
before_profile_timeout=call('encoder_ticks')
set_time((before_profile_timeout+12000001)&0xffffffff)
call('profile_poll')
set_time(before_profile_timeout)
assert not (bank(0xa3,32)[22]&8) and dual_state()[4]==0
assert request(4,101)[3]==0 and request(4,101)[3]==0
call('profile_boot')
assert active_bytes()==candidate and dual_state()[4]==1
next_profile=candidate[:2]+bytes([8])+candidate[3:]
assert start_profile(102,0,next_profile)[3]==4
assert start_profile(102,1,next_profile)[3]==0
fill(102,next_profile);assert request(3,102)[3]==0
# Simulate interrupted commit halfwords. A partial marker cannot activate.
slot=0x08006c00
for partial in (0xffff,0xff3c,0x5aff):
    m.mem_write(slot,struct.pack('<H',partial));call('profile_boot')
    assert active_bytes()==candidate
assert start_profile(102,1,next_profile)[3]==0
fill(102,next_profile);assert request(3,102)[3]==0 and request(4,102)[3]==0
call('profile_boot')
assert active_bytes()==next_profile and bank(0xa3,32)[22]&4
assert request(6,103,uid+struct.pack('<I',2))[3]==0
call('profile_boot')
assert active_bytes()==candidate and dual_state()[4:9]==candidate[1:6]
assert bytes(m.mem_read(0x08007000,4096))==factory_region
print('Compiled ARM passed native profile dispatch, UID guard, chunks, CRC, interrupted writes, reboot, rollback and untouched legacy settings/loader.')

# Verify the synthetic table installed above against the real controller math.
def mapped_detail():
    assert call('reg_read',0xa0,scratch,40)==40
    return bytes(m.mem_read(scratch,40))
def map_config(percent):
    m.mem_write(scratch,bytes([68,1,1,6,12,5,12,percent]))
    return call('reg_write',0xa0,scratch,8)
def pwm32(n):return n if n<2**31 else n-2**32
def mapped_at(angle,goal,polarity=0,trajectory=None):
    m.mem_write(sr+18,bytes([4|polarity]))
    m.mem_write(symbols['previous_motor'],struct.pack('<H',angle))
    # The moving-map cases provide a real reference direction independently
    # from position error; trajectory=0 explicitly exercises holding.
    word(symbols['pid_state_arr']+12,((goal-500)*100 if trajectory is None else trajectory)&0xffffffff)
    got=pwm32(call('dual_position_output',500,goal))
    d=mapped_detail()
    return got, int.from_bytes(d[37:38],'little',signed=True)
m.mem_write(sr+65,bytes([0]))
m.mem_write(sr+40,bytes([0]))
for k in range(40):
    call('dual_motor_sample',t+k*3000,0,3000)
    call('dual_output_sample',t+k*3000)
assert map_config(101)==0xffffffff and map_config(100)==8
d=mapped_detail()
assert d[36]==100 and d[38]==1 and d[39] in (0,25,50,75,100)
m.mem_write(sr+40,bytes([1]))
assert map_config(0)==0xffffffff
assert mapped_at(0,510)[1]==-35
assert mapped_at(0,490)[1]==1
assert mapped_at(0,500)[1]==-17
assert abs(mapped_at(16383,510)[1]-mapped_at(0,510)[1])<=1
assert mapped_at(0,490,128)[1]==35
assert mapped_at(0,510,trajectory=0)[1]==-17
assert mapped_at(0,490,trajectory=0)[1]==-17
assert mapped_at(0,490,trajectory=1)[1]==-35
assert mapped_at(0,510,trajectory=-1)[1]==1
assert mapped_at(0,510,128,trajectory=0)[1]==17
saved_velocity=getword(symbols['velocity16'])
for planned,velocity,wanted in ((1,-17,-17),(1,-16,-35),(-1,17,-17),(-1,16,1)):
    word(symbols['velocity16'],velocity&0xffffffff)
    assert mapped_at(0,500,trajectory=planned)[1]==wanted,(planned,velocity)
word(symbols['velocity16'],saved_velocity)
m.mem_write(sr+48,struct.pack('<H',12))
assert abs(mapped_at(0,510)[0])<=12
m.mem_write(sr+40,bytes([0])); assert call('dual_position_output',500,510)==0 and mapped_detail()[37]==0
assert configure(1)==7 and mapped_detail()[36]==0
print('Rotor map passed: absolute phase, wrap, signs, released output, legacy off, native PWM ceiling and write lock.')

def ready(now,raw=500):
    word(symbols['cycles'],now)
    word(symbols['origin_counter'],0)
    word(0xe000e018,(-now)&0xffffff)
    for name in ('motor','stock'):
        m.mem_write(symbols[name],struct.pack('<4I',100,0,now,3000))
    m.mem_write(symbols['paired_output'],struct.pack('<H',raw))
def motion(op,token,tail=b'',**kw):
    return request(op,token,tail,command_bank=0xa5,**kw)
def arm(token,lo=470,hi=530):
    return motion(1,token,uid+struct.pack('<HHB',lo,hi,60))
def step(op,token,seq,value,rate):
    return motion(op,token,struct.pack('<HhH',seq,value,rate))
now=0xffff0000
m.mem_write(sr+9,struct.pack('<HH',0,4095))
m.mem_write(sr+16,struct.pack('<H',700));m.mem_write(sr+18,bytes([12]))
m.mem_write(sr+48,struct.pack('<H',120));m.mem_write(sr+56,struct.pack('<H',500))
m.mem_write(sr+33,bytes(1));m.mem_write(sr+64,bytes(2));m.mem_write(symbols['pid_state_arr'],bytes(4))
ready(now)
m.mem_write(symbols['fault'],b'\1')
assert arm(900)[3]==6 and not m.mem_read(sr+40,1)[0]
m.mem_write(symbols['fault'],b'\0')
assert arm(901)[3]==0 and bank(0xa5,32)[10]==1 and not m.mem_read(sr+40,1)[0]
assert step(3,901,1,70,60)[3]!=0
assert step(3,901,1,-30,50)[3]==0 and m.mem_read(sr+40,1)[0]==1
assert step(3,901,1,-30,50)[3]!=0
assert step(3,901,2,30,50)[3]==0
assert m.mem_read(sr+33,1)[0]==2 and int.from_bytes(m.mem_read(sr+44,2),'little')==30
# Keep encoder observations fresh until the device deadline across timer wrap.
for i in range(1,50):
    tick=(now+i*6000)&0xffffffff
    ready(tick);call('motion_poll',tick);call('encoder_pwm_update')
tick=(now+50*6000)&0xffffffff;ready(tick);call('encoder_pwm_update')
st=bank(0xa5,32);assert st[10:12]==bytes([4,2]) and m.mem_read(sr+40,1)==bytes(1)
assert step(3,901,3,20,50)[3]!=0 and arm(901)[3]!=0
assert m.mem_read(sr+33,1)==bytes(1) and int.from_bytes(m.mem_read(sr+48,2),'little')==120
assert arm(902)[3]==0 and step(2,902,1,12,32)[3]==0
assert int.from_bytes(m.mem_read(sr+42,2),'little')==512
ready(tick,531);call('motion_poll',tick)
assert bank(0xa5,32)[10:12]==bytes([4,4]) and not m.mem_read(sr+40,1)[0]
ready(tick);assert arm(903)[3]==0 and step(2,903,1,-12,32)[3]==0
assert motion(4,903,struct.pack('<H',2))[3]==0
ready((tick+12001)&0xffffffff);call('encoder_pwm_update')
assert bank(0xa5,32)[10:12]==bytes([4,3])
assert motion(5,903)[3]==0 and not m.mem_read(sr+40,1)[0]
print('Compiled ARM passed bounded native motion, signed duty, sequence replay, travel stop, IRQ deadline across wrap, stale sensors and released restoration.')

# The v2 payload carries separate, optional motor-position/bias and velocity
# feedforward settings in the same transaction and flash slot as the v1 map.
m.mem_write(sr+40,b'\0')
advanced=bytes((2,1,6,12,0,12,0,3))+bytes(256)+bytes((4,2,64,32,24,0,0,0))
gen=int.from_bytes(bank(0xa3,32)[4:8],'little')
assert start_profile(501,gen,advanced)[3]==0
fill(501,advanced)
assert request(3,501)[3]==0 and request(4,501)[3]==0
call('profile_boot')
caps=bank(0xa2,40)
assert struct.unpack_from('<H',caps,32)==(272,) and caps[36:39]==bytes((2,255,255))
assert bank(0xb8,16)==advanced[-16:] and bank(0xa8,24)[:6]==b'MP\x01\x00\x03\x00'
assert bytes(m.mem_read(0x08007000,4096))==factory_region

def precision():
    state=bank(0xa8,24)
    return struct.unpack_from('<BBbiiiI',state,5)

def verify_startup_supply():
    saved=bytes(m.mem_read(0x20000000,4096))
    ctrl,timer,pc=(symbols[name] for name in ('i2c_ctrl_arr','timer_ctrl_arr','pwm_ctrl_arr'))

    def cold_start():
        m.mem_write(0x20000000,bytes(4096))
        m.mem_write(symbols['_sdata'],bytes(m.mem_read(symbols['_sidata'],symbols['_edata']-symbols['_sdata'])))
        call('servo_defaults_init')
        m.mem_write(sr+14,bytes((140,60)))
        m.mem_write(sr+16,struct.pack('<H',700));m.mem_write(sr+18,b'\x0c')
        m.mem_write(sr+48,struct.pack('<H',120));m.mem_write(ctrl+0x2a,b'\x02')
        word(pc+44,1)
        call('encoder_bus_init');call('profile_boot')
        assert bank(40,1)==b'\0' and bank(0xa0,32)[4]==1 and bank(0xa8,24)[4]&1

    def output_cycle(supply=None,*,native_overload=False):
        if supply is not None:
            m.mem_write(ctrl+8,struct.pack('<H',supply*16))
        m.mem_write(sr+62,bytes([call('adc_read_voltage',ctrl)]))
        call('timer_tick_update',timer+12)
        if native_overload:
            m.mem_write(sr+19,b'\x08');m.mem_write(sr+38,b'\x01')
            m.mem_write(sr+28,struct.pack('<H',20));m.mem_write(pc+20,struct.pack('<h',80))
            for _ in range(12):
                call('overload_protect',timer+12)
            assert bank(40,1)==b'\0' and bank(65,1)[0]&8
            call('dual_watch',99000)
            assert bank(0xa0,32)[11]==0
        call('motor_output_apply',symbols['adc_state_arr'])
        assert bank(40,1)==b'\0' and m.mem_read(pc+6,2)==bytes(2)
        report=bank(0xa0,32)
        return bank(65,1)[0],report[9],report[3]  # native alarm, Dual fault, alarm at trip

    try:
        cold_start()
        assert output_cycle()==(1,0,0)  # Voltage ADC slot has not been populated.
        assert output_cycle(30)==(1,0,0)
        assert output_cycle(120)==(0,0,0)
        call('motion_stop');call('profile_boot')  # Neither resets supply qualification.
        assert output_cycle(30)==(1,4,1)
        assert output_cycle(120)==(0,4,1)

        cold_start()
        assert output_cycle(30)==(1,0,0)
        m.mem_write(sr+40,b'\1')
        assert output_cycle(30)==(1,4,1)
        cold_start()
        m.mem_write(sr+65,b'\x04')
        assert output_cycle()==(5,4,5)
        cold_start()
        m.mem_write(sr+18,b'\x04')
        assert output_cycle()==(1,4,1)
        cold_start()
        for _ in range(51):
            assert output_cycle(150)==(0,0,0)
        assert output_cycle(150)==(1,4,1)

        # Enter genuine regulation with nonzero effort. A native overload can
        # release torque and reset regulating before the final Dual effort check.
        for supply,overload,alarm in ((30,False,1),(120,True,8),(30,True,9)):
            cold_start()
            assert output_cycle(120)==(0,0,0)
            for t in range(3000,96001,3000):
                call('dual_motor_sample',t,0,3000);call('dual_output_sample',t)
            m.mem_write(sr+40,b'\1')
            call('dual_position_output',500,506);call('dual_motor_sample',99000,0,3000)
            report=bank(0xa0,32)
            assert report[11]==1 and int.from_bytes(report[20:24],'little',signed=True)!=0
            assert output_cycle(supply,native_overload=overload)==(alarm,4,alarm)
    finally:
        m.mem_write(0x20000000,saved)

verify_startup_supply()
print('Compiled Dual controller passed supply startup, energizing under undervoltage, overvoltage, combined alarms and verified native overload shutdown during regulation.')

# Fresh native output is continuous through its raw 4095->0 seam. Each
# motor-count listener can see a fractional position between output samples.
tick=1000000
def setup_precision(native=4095):
    global tick
    word(symbols['encoder_ctrl_arr']+4,native&0xffffffff)
    word(symbols['encoder_ctrl_arr']+28,native&0xffffffff)
    word(symbols['pwm_ctrl_arr']+8,native&0xffffffff)
    m.mem_write(sr+40,b'\0')
    m.mem_write(sr+18,b'\x0c')
    m.mem_write(sr+33,b'\0')
    m.mem_write(sr+65,b'\0')
    m.mem_write(sr+16,struct.pack('<H',500))
    m.mem_write(sr+48,struct.pack('<H',120))
    m.mem_write(sr+46,struct.pack('<H',256))
    for _ in range(70):
        tick=(tick+3000)&0xffffffff
        call('dual_watch',tick)
        call('dual_motor_sample',tick,0,3000)
        call('dual_output_sample',tick)
    m.mem_write(scratch,bytes([68,1,1,6,12,0,12,0]))
    assert call('reg_write',0xa0,scratch,8)==8
    word(symbols['pid_state_arr']+12,0)
    m.mem_write(sr+40,b'\1')
    call('dual_position_output',native,native)
def acquisition(delta=0):
    global tick
    tick=(tick+3000)&0xffffffff
    call('dual_motor_sample',tick,delta,3000)
def output(actual,goal):
    call('dual_output_sample',tick)
    call('dual_position_output',actual,goal)
def applied():
    return struct.unpack('<h',m.mem_read(symbols['pwm_ctrl_arr']+6,2))[0]
setup_precision()
before=precision()[-1]
acquisition(690)
assert precision()[3]==690 and precision()[-1]==before+1 and applied()>0
acquisition(690)
output(4096,4096)
assert precision()[3:6]==(0,0,0)
acquisition(-690)
acquisition(-690)
output(4095,4095)
assert precision()[3:6]==(0,0,0) and not dual_state()[9]
# A positive and negative native tracking error can move the slow bias only
# within the calibrated limit; test one long run with a stationary rotor.
for sign in (1,-1):
    setup_precision(500)
    for _ in range(2400):
        acquisition();acquisition();output(500,500+4*sign)
    assert precision()[4]==sign*64,precision()
    assert -120<=applied()<=120
# Stop accumulating even if a subsample bias rate remains after settling.
held=precision()[4]
for _ in range(10000):
    acquisition();acquisition();output(500,500)
assert precision()[4]==held
# A rigid gear with normal trajectory lag must not acquire static bias in motion.
setup_precision(500)
for sign in (1,-1):
    word(symbols['pid_state_arr']+12,(sign*1000)&0xffffffff)
    for k in range(80):
        acquisition(sign*690);acquisition(sign*690)
        angle=500+(k+1 if sign==1 else 79-k)
        output(angle,angle+8*sign)
assert precision()[3:5]==(0,0)
# A fixed rotor, saturated PWM and fresh samples freeze the bias.
setup_precision(500)
m.mem_write(sr+48,struct.pack('<H',1))
output(500,520)
for _ in range(100):
    acquisition();acquisition();output(500,520)
assert precision()[1] and not precision()[4] and abs(applied())<=1
# Test each independent feedforward gain from the actual native reference,
# zero speed at hold, native torque clamp and instantaneous current guard.
setup_precision(500)
for planned,expected in [(160,16),(-160,-8),(0,0),(1000,24)]:
    word(symbols['pid_state_arr']+12,planned&0xffffffff)
    acquisition();acquisition();output(500,500);acquisition()
    assert precision()[2]==expected,(precision(),expected)
    acquisition();output(500,500)
m.mem_write(sr+48,struct.pack('<H',7))
assert pwm32(call('dual_protected_effort',0xffffff9c))==-7
acquisition()
assert abs(applied())<=7
m.mem_write(sr+48,struct.pack('<H',120));m.mem_write(sr+16,struct.pack('<H',3))
acquisition()
assert abs(applied())<=3
m.mem_write(sr+28,struct.pack('<H',10))
m.mem_write(symbols['adc_on_phase_peak'],struct.pack('<H',30))
assert call('dual_protected_effort',100)==0
output(500,500);acquisition()
assert applied()==0
m.mem_write(sr+28,bytes(2));m.mem_write(symbols['adc_on_phase_peak'],bytes(2))
tick=(tick+9001)&0xffffffff
call('dual_motor_sample',tick,0,3000)
assert not m.mem_read(sr+40,1)[0] and not precision()[0] and dual_state()[9]
setup_precision(500);output(2000,500)
assert not m.mem_read(sr+40,1)[0] and not precision()[0] and dual_state()[9]==4
setup_precision(500)
m.mem_write(sr+18,b'\x8c')
acquisition()
assert not m.mem_read(sr+40,1)[0] and dual_state()[9]==4
# Rollback keeps the old v1 profile readable by v1 software.
assert request(6,502,uid+struct.pack('<I',gen+1))[3]==0
call('profile_boot')
assert bank(0xa2,40)[32:34]==struct.pack('<H',264) and bank(0xa8,24)[4:6]==b'\0\0'
assert bytes(m.mem_read(0x08007000,4096))==factory_region
# Each feature switch is independent and reserves its own persisted field.
for token,flags in ((503,1),(504,2)):
    image=advanced[:7]+bytes([flags])+advanced[8:]
    generation=int.from_bytes(bank(0xa3,32)[4:8],'little')
    assert start_profile(token,generation,image)[3]==0
    fill(token,image)
    assert request(3,token)[3]==0 and request(4,token)[3]==0
    setup_precision(500)
    start_controls=precision()[-1]
    word(symbols['pid_state_arr']+12,160)
    acquisition();acquisition();output(500,500);acquisition()
    assert (precision()[-1]>start_controls)==bool(flags&1)
    assert precision()[2]==(16 if flags&2 else 0)
    m.mem_write(sr+18,b'\x8c');output(500,500)
    assert not m.mem_read(sr+40,1)[0] and dual_state()[9]==4
# Inspect the actual I2C STOP completion on a motor wrap. The controller must
# see the new phase and signed delta in the same acquisition.
ready(tick)
word(symbols['started'],tick)
m.mem_write(symbols['previous_motor'],struct.pack('<H',16383))
m.mem_write(symbols['phase'],b'\x07')  # first byte ready
m.mem_write(symbols['reg'],b'\x03')
m.mem_write(symbols['stock_pending'],b'\0')
word(i2c,0);word(i2c+20,0);word(i2c+24,0)
observed=[]
def on_motor(uc,address,size,data):
    observed.append((int.from_bytes(uc.mem_read(symbols['previous_motor'],2),'little'),
                     uc.reg_read(UC_ARM_REG_R1)))
hook=m.hook_add(UC_HOOK_CODE,on_motor,begin=symbols['dual_motor_sample'],end=symbols['dual_motor_sample'])
m.ctl_flush_tb()
event(0x40,0); event(0)
transaction(4,0)
m.hook_del(hook)
assert observed==[(0,1)],observed
# An older host can still open a v1 active profile on this application version.
generation=int.from_bytes(bank(0xa3,32)[4:8],'little')
invalid=advanced[:-1]+b'\x01'
assert start_profile(505,generation,invalid)[3]==0
fill(505,invalid)
assert request(3,505)[3]==7 and request(4,505)[3]==7
assert request(5,505)[3]==0
assert start_profile(506,generation,candidate)[3]==0
fill(506,candidate)
assert request(3,506)[3]==0 and request(4,506)[3]==0
call('profile_boot')
assert active_bytes()==candidate
print('ARM passed v1/v2 migration, independent switches, both feedforward signs, motor-phase and output wraps, zero-error hold, rigid-ramp bias freeze, current/PWM caps and stale/changed-frame shutdown.')

# Run an ordinary addressed WRITE through the same side-effect callback as the UART.
native_initial_ram=bytes(m.mem_read(0x20000000,4096))
pid=symbols['pid_state_arr']
pc=symbols['pwm_ctrl_arr']
native_motor=symbols['motor_ctrl_arr']
word(native_motor,symbols['motor_calibrate_vtable'])
word(pc+44,1);word(pc+40,100000);word(pc+36,0)
m.mem_write(sr+9,struct.pack('<HH',0,4095))
m.mem_write(sr+18,bytes([4]));m.mem_write(sr+30,bytes([1]));m.mem_write(sr+55,bytes([1]))
def native_write(address,data):
    params=bytearray(129)
    params[0]=address;params[1:1+len(data)]=data;params[128]=len(data)+1
    m.mem_write(scratch,bytes(params))
    assert call('handle_write',native_motor,scratch)==len(data)
def native_tick():
    call('pid_compute',pid)
def current_word(address):
    return int.from_bytes(m.mem_read(address,4),'little',signed=True)
m.mem_write(sr+33,bytes([1]));m.mem_write(sr+40,bytes([0]));word(pid+16,1234)
native_write(46,bytes(2));native_write(40,bytes([1]));native_tick()
assert current_word(pid+16)==1234  # Intervening WRITE discarded the pending zero-speed event.
native_write(40,bytes(1));native_write(46,bytes(2));native_tick()
assert current_word(pid+16)==0 and bytes(m.mem_read(sr+40,1))==bytes([1])
native_write(46,struct.pack('<H',0x8014));native_tick()
assert current_word(pid+16)==-200
m.mem_write(sr+33,bytes([2]));m.mem_write(sr+40,bytes(1));native_write(44,bytes(2));native_tick()
assert bytes(m.mem_read(sr+40,1))==bytes([1])
m.mem_write(sr+33,bytes([4]));m.mem_write(sr+40,bytes(1));native_write(44,bytes(2));native_tick()
assert bytes(m.mem_read(sr+40,1))==bytes(1)  # Current mode requires explicit torque enable.
m.mem_write(sr+33,bytes([3]));m.mem_write(sr+40,bytes(1));word(pc,400)
native_write(42,bytes(2));native_tick()
assert current_word(pc)==400 and bytes(m.mem_read(sr+40,1))==bytes([1])
for expected in (380,360):
    native_write(42,struct.pack('<HHH',0x8014,0,25));native_tick()
    assert current_word(pc)==expected and current_word(pid+16)==250
native_write(42,struct.pack('<HHH',0x87d0,0,25));native_tick()
assert current_word(pc)==0
word(pc,400);word(pc+8,405);word(pc+12,401);m.mem_write(sr+18,bytes(1))
m.mem_write(pc+4,struct.pack('<hh',-7,-11));m.mem_write(pc+20,struct.pack('<h',-18))
call('pid_output_apply',pc)
assert struct.unpack('<HHH',m.mem_read(sr+56,6))==(0x8005,0x8007,0x40b)
assert struct.unpack('<HH',m.mem_read(sr+67,4))==(401,0x8012)
native_write(40,bytes(1));native_tick()
assert bank(40,1)==bytes(1)
# The maintenance integration continues with the released servo and its active profile.
m.mem_write(0x20000000,native_initial_ram)
print('Compiled UART passed zero-command arming, cancellation on a back-to-back write, signed speed and atomic relative step/limit.')

# Start with independently programmed native rate and acceleration. Observe the
# real reference integrator, including its sign, before and after an A5 lease.
def travel_window(direction,rate):
    for _ in range(180):
        call('position_motion_guard',pid)
    start=struct.unpack('<q',m.mem_read(pid+24,8))[0]
    for _ in range(220):
        call('position_motion_guard',pid)
    end=struct.unpack('<q',m.mem_read(pid+24,8))[0]
    assert end-start==direction*220*10*rate,(end-start,direction,rate)

for direction in (-1,1):
    for prior_rate,prior_accel,rate in ((64,31,6),(2,1,10)):
        m.mem_write(0x20000000,native_initial_ram)
        m.mem_write(sr+33,b'\0');m.mem_write(sr+40,b'\0');m.mem_write(sr+18,b'\x0c')
        m.mem_write(sr+30,b'\1');m.mem_write(sr+55,b'\1');m.mem_write(sr+64,bytes(2))
        assert configure(0)==7
        m.mem_write(sr+9,struct.pack('<HH',0,4095));m.mem_write(sr+16,struct.pack('<H',700))
        m.mem_write(sr+48,struct.pack('<H',120));m.mem_write(sr+56,struct.pack('<H',500))
        m.mem_write(sr+85,bytes((0,1)))
        word(native_motor,symbols['motor_calibrate_vtable'])
        word(pc+44,1);word(pc+40,100000);word(pc+36,10)
        word(symbols['encoder_ctrl_arr']+4,500);word(pc+8,500);word(pid,0)
        native_write(41,bytes([prior_accel]));native_tick()
        native_write(46,struct.pack('<H',prior_rate));native_tick()
        call('position_pid_reset',pid)
        assert (getword(pid+8),getword(pid+16))==(prior_accel,10*prior_rate)
        ready(36000);token=3000+direction+prior_rate
        accepted=arm(token)
        assert accepted[3]==0,(accepted[3],bank(0xa5,32),bank(0xa0,32),getword(pid))
        assert step(2,token,1,direction*28,rate)[3]==0
        native_tick()
        assert (getword(pid+8),getword(pid+16))==(5,10*rate)
        travel_window(direction,rate)
        assert motion(5,token)[3]==0
        # No native callback or PID tick is needed to restore the old limits.
        assert m.mem_read(sr+40,2)==bytes((0,prior_accel)) and getword(pid)==0
        assert bank(46,4)==struct.pack('<HH',prior_rate,120)
        assert (getword(pid+8),getword(pid+16))==(prior_accel,10*prior_rate)
        native_tick()
        assert m.mem_read(sr+40,1)==b'\0'
        call('position_pid_reset',pid)
        native_write(42,struct.pack('<H',500-direction*100));native_tick()
        travel_window(-direction,prior_rate)
m.mem_write(0x20000000,native_initial_ram)
print('Compiled A5 MOVE used its requested native rate and acceleration in both directions; STOP restored the previous trajectory limits with torque released.')

# Actual boot defaults, native goal consumer, 1 kHz reference integrator and
# the STS present-goal publisher. The model supplies fresh stationary encoders.
def check_low_rate(rate, direction, start, loaded=False):
    if not loaded:
        m.mem_write(0x20000000,native_initial_ram)
    call('servo_defaults_init')
    assert bank(82,2)==bytes([50,1])
    call('usart1_baud_init',pc)
    assert getword(pc+36)==500
    if loaded:
        prepare_sweep()
    else:
        assert configure(0)==7
    # Program a native speed below the floor, independently of the test rate.
    m.mem_write(sr+48,struct.pack('<H',120));m.mem_write(sr+64,bytes(3))
    word(native_motor,symbols['motor_calibrate_vtable'])
    word(symbols['encoder_ctrl_arr']+4,start);word(pc+8,start);word(pid,0)
    native_write(46,struct.pack('<H',2));native_tick()
    assert getword(pid+16)==500
    call('position_pid_reset',pid);call('pid_output_apply',pc)
    assert bank(56,2)==struct.pack('<H',start) and bank(67,2)==struct.pack('<H',start)
    token=3900+rate+direction
    initial=tick if loaded else 36000
    ready(initial,start)
    armed=motion(6 if loaded else 1,token,uid+struct.pack('<HHB',start-100,start+100,60))
    assert armed[3]==0,(armed,bank(0xa0,32),bank(0xa7,24))
    seq=1
    assert step(2,token,seq,direction*90,rate)[3]==0
    native_tick()
    assert getword(pid+16)==rate*10,('A5 loaded planner speed',rate,getword(pid+16))
    references=[]
    for ms in range(1,8001):
        now=initial+ms*6000
        ready(now,start)
        call('motion_poll',now)
        call('motion_deadline_irq',now)
        if ms%100==0:
            seq+=1
            assert motion(4,token,struct.pack('<H',seq))[3]==0
        native_tick();call('position_motion_guard',pid)
        if ms%100==0:
            call('pid_output_apply',pc)
            value=int.from_bytes(bank(67,2),'little')
            assert abs(value-(start+direction*rate*ms/1000))<=1.1,(rate,direction,ms,value)
            references.append(value)
    assert all((b-a)*direction>=0 for a,b in zip(references,references[1:]))
    assert bank(48,2)==struct.pack('<H',60) and bank(82,2)==bytes([50,1])
    assert motion(5,token)[3]==0
    native_tick()
    assert bank(40,1)==bytes(1) and bank(46,4)==struct.pack('<HH',2,120)
    assert getword(pid+16)==500 and getword(pc+36)==500
    call('position_pid_reset',pid)
    native_write(42,struct.pack('<H',start-direction*90));native_tick()
    for _ in range(1000):call('position_motion_guard',pid)
    call('pid_output_apply',pc)
    after=int.from_bytes(bank(67,2),'little')
    assert abs(after-(start-direction*50))<=1,(after,start,direction)
    print(f'A5 {rate} counts/s, direction {direction:+d}, opcode {6 if loaded else 1}, R67 at 0/1/8 s: {start}/{references[9]}/{references[-1]}; normal STS at 1 s: {after}.')

for low_rate in (6,8,10):
    for sign in (-1,1):
        check_low_rate(low_rate,sign,400 if sign<0 else 1600)
m.mem_write(0x20000000,native_initial_ram)

# A routed command writes the speed and the continuous goal in the same foreground dispatch.
m.mem_write(sr+33,b'\0'); m.mem_write(sr+30,b'\1'); m.mem_write(sr+18,b'\x0c')
m.mem_write(sr+55,b'\1'); m.mem_write(sr+64,bytes(2)); word(pid,0)
m.mem_write(sr+9,struct.pack('<HH',0,4095)); word(pc+44,1); word(pc+40,100000); word(pc+36,0)
word(native_motor,symbols['motor_calibrate_vtable'])
enc=symbols['encoder_ctrl_arr']
def route(kind,token,goal,rate=64,identity=uid,turns=None,**kw):
    payload=identity+struct.pack('<HH',goal,rate)
    if turns is not None:
        payload+=struct.pack('<h',turns)
    request(kind,token,payload,command_bank=0xa9,**kw)
    return struct.unpack('<3sBIiHH',bank(0xa9,16))
def measured(value):
    word(enc+4,value&0xffffffff)
    word(pc+8,value&0xffffffff)
def routed_goal():
    return (current_word(pc),struct.unpack('<q',m.mem_read(pid+32,8))[0])
def native_go(value):
    native_write(42,struct.pack('<H',value))
    native_tick()
# Exercise the active output encoder unwrap across zero with a nonzero native offset.
word(enc,symbols['encoder_vtable']); word(enc+32,73); word(enc+8,0); word(enc+16,4070)
for phase,expected in ((25,4121),(4070,4070)):
    word(enc+20,(phase+73)%4096)
    assert call('encoder_multiturn_track',enc)==expected
ready(50000)
token=2000
for controller in (0,1):
    m.mem_write(sr+40,b'\0')
    for n in range(1,33):
        call('dual_motor_sample',50000+n*3000,0,3000)
        call('dual_output_sample',50000+n*3000)
    assert configure(controller)==7
    m.mem_write(sr+40,b'\x01')
    for start,target,kind,goal in ((4070,25,1,4121),(25,4070,1,-26),(4070,25,0,25),
                                   (-26,25,0,-4071),(4096,2048,1,6144),(2048,0,1,4096)):
        token+=1
        measured(start)
        result=route(kind,token,target)
        assert result==(b'RT\1',0,token,goal,target,64),result
        assert routed_goal()==(goal,goal*10000)
        assert bank(42,2)==struct.pack('<H',target) and bank(46,2)==struct.pack('<H',64)
        assert current_word(pid+16)==640
    # Ordinary STS moves/hold at the measured angle follow the scale of the present turn.
    for start,target,goal in ((4070,25,25),(4121,4070,8166),(-26,4070,-26)):
        measured(start);native_go(target)
        assert routed_goal()==(goal,goal*10000)
    # Full output turns start from the position measured when each request is accepted.
    for start,target,turns,goal in ((4095,0,30,31*4096),(0,4095,-30,-30*4096-1),
                                   (1024,512,30,31*4096+512),(-17,4079,-30,-30*4096-17)):
        token+=1
        measured(start)
        result=route(2,token,target,rate=4095,turns=turns)
        assert result==(b'RT\1',0,token,goal,target,4095) and routed_goal()==(goal,goal*10000)
        receipt=bank(0xa9,20)
        assert receipt[:16]==bank(0xa9,16) and struct.unpack_from('<i',receipt,16)==(start,)
        measured(start+150)
        assert route(2,token,target,rate=4095,turns=turns)==result
        assert bank(0xa9,20)==receipt and routed_goal()==(goal,goal*10000)
        if controller==1 and start in (4095,0):
            # Run the actual trajectory to its endpoint with a finite speed and acceleration.
            # The output feedback loop receives this position; a modulo-only target stops early.
            m.mem_write(pid+24,struct.pack('<q',start*10000))
            word(pid+12,0)
            word(pid+8,100)
            previous=start
            for trajectory_tick in range(34000):
                call('position_motion_guard',pid)
                profiled=current_word(pc+12)
                assert 0 <= (profiled-previous)*(1 if turns>0 else -1) <= 5
                previous=profiled
                if profiled==goal:
                    break
            assert profiled==goal and trajectory_tick>30000, (start,profiled,goal,trajectory_tick)
    # A fresh Enter (new token) starts another relative move from the new position.
    token+=1
    measured(goal)
    assert route(2,token,target,turns=turns)[3]==goal+turns*4096
    token+=1
    measured(0)
    assert route(2,token,0,turns=30)[3]==30*4096
    assert route(2,token,0,turns=-30)[1]==1 and routed_goal()[0]==30*4096
    # Exercise both continuous goal boundaries with scaled values above 32 bits.
    for start,turns,phase,goal in ((0,2047,4095,8388607),(2,-2047,1,-8384511),
                                  (-4094,-2047,1,-8388607)):
        token+=1
        measured(start)
        assert route(2,token,phase,turns=turns)[3]==goal and routed_goal()==(goal,goal*10000)
        m.mem_write(pid+24,struct.pack('<q',start*10000))
        word(pid+12,0)
        word(pid+8,0)
        call('position_motion_guard',pid)
        integrator=struct.unpack('<q',m.mem_read(pid+24,8))[0]
        assert (integrator-start*10000)*(1 if turns>0 else -1)>0
    for start,turns in ((8388600,1),(-8388600,-1),(0,0),(0,2048),(0,-2048)):
        measured(start);token+=1
        assert route(2,token,0,turns=turns)[1]==4 and routed_goal()[0]==goal
    for kind,turns in ((2,None),(0,30),(1,-30),(3,30)):
        token+=1
        assert route(kind,token,0,turns=turns)[1]==1 and routed_goal()[0]==goal
measured(4070); m.mem_write(sr+9,struct.pack('<HH',10,4090))
assert route(2,2200,25,turns=1)[1]==4 and routed_goal()[0]==goal
assert route(1,2100,25)[1]==4
assert route(0,2101,25)[1]==0
assert route(1,2102,4050)[1]==0
before=routed_goal()
for address,value in ((33,1),(40,0),(55,0),(64,1),(65,2),(30,2),(18,16)):
    old=bank(address,1)
    m.mem_write(sr+address,bytes([value]));token+=1
    assert route(0,token,30)[1] in (3,4) and routed_goal()==before
    m.mem_write(sr+address,old)
assert route(0,2103,30,identity=bytes(12))[1]==2 and routed_goal()==before
assert route(0,2104,9)[1]==4 and routed_goal()==before
assert route(0,2105,30,rate=0)[1]==4 and routed_goal()==before
assert route(0,2106,30,rate=4096)[1]==4 and routed_goal()==before
last=route(0,2107,30)
measured(-4096+30)
assert route(0,2107,30)==last and routed_goal()==(30,300000)
for inst,addr in ((3,2),(3,254),(4,1),(0x83,254)):
    assert route(1,2108,4000,instruction=inst,target=addr)==last

# Drive the actual USART IDLE interrupt with the received bytes in its DMA ring.
m.mem_map(0x40004000,4096)
m.mem_map(0x40020000,4096)
usart, dma_count = 0x40004400, 0x4002005c
ring=symbols['uart_state_arr']
call('ring_buf_obj_init',ring)
call('uart_state_init',native_motor)
word(native_motor,symbols['motor_calibrate_vtable'])
rx=120
m.mem_write(ring+8,struct.pack('<H',rx))
word(usart+28,0x10)
def irq_receive(chunk):
    global rx
    for byte in chunk:
        m.mem_write(ring+16+rx,bytes([byte]))
        rx=(rx+1)%128
    word(dma_count,128-rx)
    call('USART1_IRQHandler')
def sts_write(parameters,node=1):
    data=bytes([node,len(parameters)+2,3])+parameters
    return b'\xff\xff'+data+bytes([~sum(data)&255])
def wire_turns(token,turns,node=1):
    return sts_write(b'\xa9'+struct.pack('<BI12sHHh',2,token,uid,1024,64,turns),node)
m.mem_write(sr+9,struct.pack('<HH',0,4095)); m.mem_write(sr+8,b'\0')
measured(1024)
for token,turns in ((3011,1),(3012,-1),(0x01ffff30,-30),(0xffffffff,30)):
    frame=wire_turns(token,turns)
    # Unchanged STS framing, including split headers/parameters and DMA wraparound.
    for chunk in (frame[:1],frame[1:8],frame[8:-1],frame[-1:]):
        irq_receive(chunk)
    receipt=struct.unpack('<3sBIiHHi',bank(0xa9,20))
    assert receipt==(b'RT\1',0,token,1024+4096*turns,1024,64,1024), (turns,receipt)
before=bank(0xa9,20)
bad=wire_turns(3016,-1)
irq_receive(bad[:-1]+bytes([bad[-1]^1]))
assert bank(0xa9,20)==before
irq_receive(wire_turns(3017,-1,node=2))
assert bank(0xa9,20)==before
irq_receive(wire_turns(3018,-1))
assert struct.unpack_from('<Ii',bank(0xa9,20),4)==(3018,-3072)
# A missing checksum consumes the next FF, then the header recovers on the
# following FF and address. Complete foreign packets consume their own length.
irq_receive(wire_turns(3019,-1)[:-1]+wire_turns(3020,1))
assert struct.unpack_from('<Ii',bank(0xa9,20),4)==(3020,5120)
irq_receive(sts_write(b'\xf0'+wire_turns(3021,-1),node=2)+wire_turns(3022,1))
assert struct.unpack_from('<Ii',bank(0xa9,20),4)==(3022,5120)
# Explicitly exercise a checksum equal to FF immediately before another prefix.
ff_token=next(t for t in range(4000,4600) if wire_turns(t,-1)[-1]==255)
irq_receive(wire_turns(ff_token,-1)+wire_turns(3023,1))
assert struct.unpack_from('<Ii',bank(0xa9,20),4)==(ff_token,-3072)
irq_receive(b'')
assert struct.unpack_from('<Ii',bank(0xa9,20),4)==(3023,5120)
irq_receive(wire_turns(3024,-30)[:9])
ready(400000)  # A truncated frame times out before the next addressed request.
irq_receive(wire_turns(3025,-30))
assert struct.unpack_from('<Ii',bank(0xa9,20),4)==(3025,1024-30*4096)
print('Compiled USART IDLE IRQ accepted binary signed turns through DMA wrap, split reads, embedded FF FF, checksum errors, foreign traffic, adjacent frames and truncated-frame recovery.')
m.mem_write(0x20000000,native_initial_ram)
print('Compiled UART passed scale, shortest and signed relative turns, including full +30 and -30 turn trajectories, both controllers, signed target bounds, sector limits, anchored receipts, and duplicate commands.')

# Two independently clocked encoder streams, driven through the compiled estimator.
# Start just before the uint32 clock wraps and cross each sensor's zero in both directions.
m.mem_write(symbols['axes'],bytes(80))
assert call('reg_read',0xaa,scratch,71)==0xffffffff
start=0xffff0000
def shaft_bank(t):
    tick=t&0xffffffff
    word(symbols['cycles'],tick)
    set_time(tick)
    raw=bank(0xaa,72)
    assert raw[:4]==b'SK\1\0' and struct.unpack_from('<I',raw,4)==(tick,)
    return [struct.unpack_from('<IIqiiiHBB',raw,at) for at in (8,40)]

def feed(axis,t,phase):
    call('kinematics_sample',axis,t&0xffffffff,phase)

assert [r[7] for r in shaft_bank(start)]==[0,0]
for n in range(81):
    t=start+3000*n
    feed(0,t,(16200+205*n)%16384)
    if n%2==0:
        feed(1,t+150,(40-100*(n//2))%4096)
    if n in (0,40,80):
        # 40 half-millisecond steps per 20 ms window.
        motor, output=shaft_bank(t+150)
        assert [motor[7],output[7]]==[{0:1,40:3,80:7}[n]]*2
        assert (motor[2],output[2])==(n*205,-(n//2)*100)
        assert (motor[6],output[6])==(1,1)
        assert ((motor[0]-output[0])&0xffffffff)==(2**32-150)
        if n:
            assert motor[3:6]==(144140,24023,0),motor
            assert output[3:6]==(-140625,-23437,0),output
# Reversal produces negative angular acceleration, without zeroing accumulated turns.
prior=motor
for n in range(1,41):
    feed(0,t+n*3000,(16200+205*(80-n))%16384)
later=t+40*3000
motor,output=shaft_bank(later)
assert motor[2]==8200 and motor[3]==0 and motor[5]<0 and motor[6:8]==(1,7)
assert output[7]==0  # stale independently of the healthy motor
feed(1,later,650)
feed(0,later+3000,(16200+205*40+8192)%16384)  # exactly half a turn is ambiguous
motor,output=shaft_bank(later+3000)
assert all(row[2]==0 and row[6:8]==(2,1) for row in (motor,output))
print('Compiled shaft telemetry passed independent angles, signed turns, RPM, speed and acceleration, timer wrap, zero crossing, warmup, staleness and continuity resets.')

# Boot-referenced winding and phase must describe the same acquisition, even
# when a UART read is dispatched from an interrupt midway through estimation.
axes=symbols['axes']
def boot_phase(t):
    output=shaft_bank(t)[1]
    classic=bank(0xaa,72)
    extended=bank(0xaa,76)
    assert extended[:72]==classic and extended[74:]==bytes(2)
    return int.from_bytes(extended[72:74],'little'),output
def fresh_axes():
    m.mem_write(axes,bytes(80))
    m.mem_write(symbols['encoder_output_reversed'],bytes(1))
def check_publish(machine, access, address, size, value, data):
    assert machine.reg_read(UC_ARM_REG_PRIMASK)&1, (hex(address),size)
fresh_axes()
assert boot_phase(start)[0]==65535
publication=m.hook_add(UC_HOOK_MEM_WRITE,check_publish,begin=axes,end=axes+79)
t=start
# Raw 775 at boot, native zero 800. The initial dial is 4071, in turn 0.
# Simulate a host joining after two seam crossings in both directions.
for displacement in (0,50,2020,4030,4100,5900,4100,2500,520,-1180,-3075,-5050,-7020,-8080):
    raw=(775+displacement)%4096
    feed(1,t,raw)
    reported,reading=boot_phase(t)
    assert reported==raw and reading[2]==displacement and reading[6]==1
    dial_start=(reported-reading[2]-800)%4096
    assert dial_start==4071
    total=dial_start+reading[2]
    assert total%4096==(raw-800)%4096 and total//4096==(4071+displacement)//4096
    t+=6000
m.hook_del(publication)
# A stale read becomes unavailable. A full timer wrap without a sample must
# not make the old phase fresh again; the foreground latches this gap.
late=t+24001
assert boot_phase(late)[0]==65535
call('kinematics_watch_output',late&0xffffffff)
assert boot_phase(t-6000+(1<<32))[0]==65535
feed(1,t-3000+(1<<32),raw)
phase,reading=boot_phase(t-3000+(1<<32))
assert phase==65535 and reading[2]==0 and reading[6:8]==(2,1)
# Even the legacy 16-bit epoch returning to 1 cannot restore boot continuity.
m.mem_write(axes+40+28,struct.pack('<H',65535))
feed(1,t+30000,raw)
phase,reading=boot_phase(t+30000)
assert phase==65535 and reading[6:8]==(1,1)
# Sampling polarity is a property of the actual raw reading. The decoder
# publishes it with the angle so a changed direction ends the boot reference.
fresh_axes()
m.mem_write(sr+18,b'\0')
def sensor_sample(t,config,raw):
    word(symbols['cycles'],t);word(symbols['origin_counter'],0);set_time(t)
    word(symbols['started'],t);m.mem_write(symbols['stock_pending'],b'\1')
    m.mem_write(sr+18,bytes([config]))
    m.mem_write(symbols['encoder_i2c_arr'],bytes([6,raw>>8,raw&255]))
    assert call('encoder_read_complete',enc)==1
    return boot_phase(t)
assert sensor_sample(111000,0x80,3000)[0]==1095
phase,reading=sensor_sample(117000,0x80,3005)
assert phase==1090 and reading[2]==-5
phase,reading=sensor_sample(123000,0x00,3005)
assert phase==65535 and reading[6:8]==(2,1)
print('Compiled 76-byte SK snapshot passed late reads, signed dial-zero crossings, reversed sensing, IRQ-safe publication, stale and lost origins, and epoch wrap while preserving the 72-byte bank.')

# Model ADC completion at the real TIMER0 software trigger. All multiplexing,
# conversion, filtering and thermal alarm decisions execute on the compiled ARM.
def verify_temperature(alternate):
    adc = 0x40012400
    trigger = 0x42248158
    other_alarm = 0x02
    temp_pin, volt_pin, current_pin = (5, 3, 4) if alternate else (1, 4, 3)
    temp_raw = None
    temp_slots = 0
    def complete_adc(machine, access, address, size, value, data):
        nonlocal temp_slots
        channel = getword(adc + 0x34)
        if channel == temp_pin:
            temp_slots += 1
            if temp_raw is None:  # The ADC never asserted end-of-conversion.
                return
            reading = temp_raw
        else:
            reading = {volt_pin: 1920, current_pin: 400}[channel]
        word(adc + 0x4c, reading)
        word(adc, 2)

    saved_ram = bytes(m.mem_read(0x20000000, 4096))
    m.mem_write(0x20000000, initial_ram)
    call('i2c_ctrl_init')
    m.mem_write(sr+13, bytes([70]))
    m.mem_write(sr+18, bytes([0x2c if alternate else 0x0c]))
    ctrl = symbols['i2c_ctrl_arr']
    # Apply the production channel mapping without waiting for hardware calibration.
    hw_init = symbols['i2c_hw_init'] & ~1
    skip_hw = m.hook_add(UC_HOOK_CODE,
        lambda machine, *args: machine.reg_write(UC_ARM_REG_PC, machine.reg_read(UC_ARM_REG_LR)),
        begin=hw_init, end=hw_init)
    call('i2c_mode_init', ctrl)
    m.hook_del(skip_hw)
    m.mem_write(sr+65, bytes([other_alarm]))
    m.mem_map(trigger & ~4095, 4096)
    hook = m.hook_add(UC_HOOK_MEM_WRITE, complete_adc, begin=trigger, end=trigger+3)
    def sample(raw):
        nonlocal temp_raw
        temp_raw = raw
        previous = temp_slots
        for _ in range(256):
            call('TIMER0_BRK_UP_TRG_COM_IRQHandler')
            call('update_temperature')
            if temp_slots != previous:
                return
        raise AssertionError('No temperature conversion in 256 PWM periods')

    def status():
        return m.mem_read(sr+63, 1)[0], m.mem_read(sr+65, 1)[0]

    # Inject 12-bit thermistor readings, including a 37→120→37 °C transient.
    hot, limit, clear_boundary, cool = (v*4 for v in (0x48, 0x5e, 0x6b, 0x7b))
    room, spike = 234*4, 0x1b*4
    tripped = other_alarm | 4
    try:
        sample(hot)
        for _ in range(300):
            call('update_temperature')
        sample(None)
        sample(hot)
        assert status()[1] == other_alarm  # Only two valid conversions since startup.
        sample(hot)
        assert status() == (80, tripped)
        sample(cool)
        assert status() == (80, tripped)
        for _ in range(3):
            sample(clear_boundary)
        assert status() == (65, tripped)
        sample(cool)
        sample(cool)
        assert status() == (60, other_alarm)
        for _ in range(3):
            sample(room)
        for raw in (spike, room, room):
            sample(raw)
            assert status() == (37, other_alarm)
        for _ in range(3):
            sample(limit)
        assert status() == (70, other_alarm)
        sample(0)  # Single rail excursion above the threshold.
        for _ in range(300):
            call('update_temperature')
        assert status() == (70, other_alarm)
        sample(limit)
        sample(limit)
        sample(hot)
        assert status() == (70, other_alarm)
        sample(hot)
        assert status() == (80, tripped)
        assert call('adc_read_voltage', ctrl) == 120
        assert int.from_bytes(m.mem_read(symbols['adc_on_phase_peak'], 2), 'little') == 400
    finally:
        m.hook_del(hook)
        m.mem_unmap(trigger & ~4095, 4096)
        m.mem_write(0x20000000, saved_ram)

for alternate in (False, True):
    verify_temperature(alternate)
print('Compiled thermal path passed both ADC layouts, missing EOC, isolated 120°C spikes, sustained heat, hot startup and alarm hysteresis.')

# Exercise 0xAB from native UART dispatch to AS5600 wire bytes. The modeled
# sensor has nondefault CONF/HYST, different RAW/ANGLE and a real read pointer.
m.mem_write(0x20000000,initial_ram)
m.mem_write(0x08006800,b'\xff'*2048)
word(i2c,0); word(i2c+24,0)
call('encoder_bus_init'); call('profile_boot')
control=symbols['encoder_ctrl_arr']; sensor=symbols['encoder_i2c_arr']
assert bank(0xa2,40)[38]&8
def as_bank():
    return struct.unpack('<2sBBIIIIHHHBBHBB',bank(0xab,32))
def as_write(op,identity=uid,target=1,inst=3):
    state=symbols['motor_ctrl_arr']
    payload=bytes([0xab,op])+identity
    m.mem_write(state+0x85,payload)
    m.mem_write(state+0x105,bytes([len(payload),1,0,target,inst]))
    call('uart_dispatch',state)
conf_original=0x2caa
chip={7:conf_original,11:0x2003,14:602,26:0x8a02,27:0x0367}
writes=[]
def as_transfer(fail=False):
    reg=m.mem_read(sensor+5,1)[0]
    assert reg in (*chip,8),hex(reg)
    call('encoder_start_read',control)
    def irq(flags):
        word(i2c+20,flags)
        call('i2c_service_output',sensor)
    irq(1); assert getword(i2c+16)==0x6c
    irq(2); assert getword(i2c+16)==reg
    if fail:
        irq(0x400); assert call('encoder_read_complete',control)==0
        word(i2c,0); return
    irq(4)
    if reg==8:
        value=getword(i2c+16)
        assert (chip[7]^value)&0xf3==0 and value<256
        chip[7]=(chip[7]&0xff00)|value
        writes.append(value)
        irq(4)
    else:
        irq(1); assert getword(i2c+16)==0x6d
        irq(2)
        data=iter(chip[reg].to_bytes(2,'big'))
        def data_read(machine,access,address,size,value,user):
            word(address,next(data))
        hook=m.hook_add(UC_HOOK_MEM_READ,data_read,begin=i2c+16,end=i2c+19)
        try: irq(4)
        finally: m.hook_del(hook)
    assert call('encoder_read_complete',control)==0
    word(i2c,0)
def scan_ms(n,fail=False):
    tick=n*6000; set_time(tick); word(i2c,0)
    assert event(0)==1 and m.mem_read(sensor+5,1)[0]==12
    call('encoder_start_read',control)
    m.mem_write(sensor,bytes([6,0x02,0x54]))
    assert call('encoder_read_complete',control)==1
    for dt in (100,1500,1800,4500,4800):
        set_time(tick+dt)
        if dt in (1500,4500):
            transaction(3,0x14); transaction(4,0x78)
        elif event(0):
            as_transfer(fail)
            fail=False

assert as_bank()[0:3]==(b'AS',1,0)
for n in range(0,7): scan_ms(n)
record=as_bank()
assert record[2]==9 and record[7:]==(596,602,conf_original,32,138,0x367,2,0)
assert record[4]==6*6000 and record[5]!=record[4] and record[6]!=record[4]
for identity,target,inst in ((bytes(12),1,3),(uid,2,3),(uid,254,3),(uid,1,4),(uid,254,0x83)):
    as_write(1,identity,target,inst)
    assert not as_bank()[2]&2
m.mem_write(sr+40,b'\1'); as_write(1); assert not as_bank()[2]&2
m.mem_write(sr+40,b'\0'); as_write(1); assert as_bank()[2]&2
for n in range(7,14): scan_ms(n)
assert writes==[0xa6] and as_bank()[9]==0x2ca6 and as_bank()[13]==2
assert timing()[2:4]==(28,0) and timing()[6:8]==(14,0)
# A failed auxiliary transfer must preserve control health and subsequently
# refresh all fields. No diagnostic READ can renew the HYST lease.
scan_ms(14,True); assert not as_bank()[2]&1 and not m.mem_read(sr+65,1)[0]&2
for n in range(15,122): scan_ms(n)
assert as_bank()[2]==11
for n in range(122,1014): scan_ms(n)
assert writes==[0xa6,0xaa] and as_bank()[9]==conf_original and as_bank()[2]==9
for n in range(1014,1020): scan_ms(n)
assert as_bank()[2]==9
as_write(1)
for n in range(1020,1026): scan_ms(n)
assert writes[-1]==0xa6
as_write(0)
for n in range(1026,1032): scan_ms(n)
assert writes[-1]==0xaa and as_bank()[2]==9
print('Compiled AS5600 native bank passed distinct RAW/ANGLE acquisition, magnetic registers, verified HYST-only writes, UID/torque guards, error recovery, lease expiry and explicit restoration.')

# Confirm profile acceptance and rollback without losing an existing native
# HYST of two. Opcode 7 uses a reversible profile preview, independent of 0xAB.
def prepare_as_profile(tx,generation,value):
    data=bytearray(factory)
    data[0]=2
    data.extend(bytes([0,0,0,0,0,value,0,0]))
    assert start_profile(tx,generation,data)[3]==0
    fill(tx,data)
    return request(3,tx)[3]
assert prepare_as_profile(901,0,2)==7
assert request(5,901)[3]==0
assert prepare_as_profile(902,0,0)==0 and request(4,902)[3]==0
assert prepare_as_profile(903,1,1)==0 and request(7,903)[3]==0
for n in range(1032,1038): scan_ms(n)
assert as_bank()[9]==0x2ca6 and not as_bank()[2]&2
call('motion_stop')
for n in range(1038,1044): scan_ms(n)
assert as_bank()[9]==conf_original and not as_bank()[2]&6
assert request(4,903)[3]==0 and bank(0xb8,16)[13]==1
for n in range(1044,1050): scan_ms(n)
assert chip[7]==0x2ca6

def reset_as_board(keep_sensor):
    # Reset_Handler restores .data, clears .bss and leaves .noinit untouched.
    cookie=getword(symbols['saved_hyst']) if keep_sensor else 0
    m.mem_write(0x20000000,initial_ram)
    word(symbols['saved_hyst'],cookie)
    if not keep_sensor: chip[7]=conf_original
    call('encoder_bus_init'); call('profile_boot')
reset_as_board(False)
for n in range(0,6): scan_ms(n)
assert chip[7]==0x2ca6 and bank(0xb8,16)[13]==1
reset_as_board(True)
for n in range(0,6): scan_ms(n)
assert request(6,904,uid+struct.pack('<I',2))[3]==0
for n in range(6,12): scan_ms(n)
assert chip[7]==conf_original and bank(0xb8,16)[13]==0
assert getword(symbols['saved_hyst'])==0
as_bank()
for n in range(12,17): scan_ms(n)
as_write(1)
for n in range(17,23): scan_ms(n)
assert chip[7]==0x2ca6
reset_as_board(True)
for n in range(0,6): scan_ms(n)
assert chip[7]==conf_original and getword(symbols['saved_hyst'])==0
print('Compiled AS5600 profile passed preview, cancellation, commit, power-cycle reapplication, rollback and MCU-only reset during a temporary trial.')

# Simulate a loaded foreground loop. After each raw or motor acquisition, the
# next control deadline is always <150 us away. The old slack-only scheduler
# never issued an optional read for this exact event cadence.
reset_as_board(False)
as_bank()
diagnostics=[]
def short_window(at):
    set_time(at)
    if event(0):
        diagnostics.append((at,m.mem_read(sensor+5,1)[0]))
        set_time(at+700)   # 117 us for the two-byte I2C transfer
        as_transfer()
        return at+700
    return at

angles=set()
for n in range(120):
    base=n*6000
    set_time(base)
    assert event(0)==1 and m.mem_read(sensor+5,1)[0]==12
    call('encoder_start_read',control)
    set_time(base+1200)
    m.mem_write(sensor,bytes([6,2,84]))
    assert call('encoder_read_complete',control)==1
    end=short_window(base+1250)
    set_time(max(base+1500,end)); transaction(3,0x14)
    set_time(base+3825); transaction(4,0x78)
    end=short_window(base+3860)
    set_time(max(base+4500,end)); transaction(3,0x14)
    set_time(base+5850); transaction(4,0x78)
    rec=as_bank()
    if rec[2]&1: angles.add(rec[5])
assert {reg for _,reg in diagnostics}=={7,11,14,26,27}
assert all(b-a>=18000 for (a,_),(b,_) in zip(diagnostics,diagnostics[1:]))
ordered=sorted(angles)
assert len(ordered)>=7 and max(b-a for a,b in zip(ordered,ordered[1:]))<=16*6000
_,_,mc,me,_,mg,sc,se,_,sg=timing()
assert (mc,me,sc,se,sg)==(240,0,120,0,6000) and mg<6000
print('Compiled loaded-schedule case passed fresh AS5600 scans with zero ordinary slack windows, 1 kHz RAW, 2 kHz motor and sub-1 ms motor gaps.')

# Exercise model coefficients through the same addressed flash transaction as
# real hardware, then enter the native precision controller at both shaft seams.
m.mem_write(0x08006800,b'\xff'*2048)
reset_as_board(False)
m.mem_write(sr+5,b'\1')
m.mem_write(sr+40,b'\0')
models=bytearray(424)
models[:272]=advanced
models[0]=3
models[7]=1|4|8
models[6]=0
models[272:400]=struct.pack('128b',*([8]+[0]*126+[-8]))
models[400:417]=bytes(min(i,16-i) for i in range(17))
models[417]=176
struct.pack_into('<HH',models,418,250,800)
models[422]=16
def prepare_model(tx,image):
    generation=int.from_bytes(bank(0xa3,32)[4:8],'little')
    assert start_profile(tx,generation,image)[3]==0
    fill(tx,image)
    return request(3,tx)[3]
for offset,value in [(7,15),(400,1),(416,1),(417,16),(423,1),(405,255-40)]:
    changed=bytearray(models);changed[offset]=value
    assert prepare_model(1100+offset,changed)==7
    assert request(5,1100+offset)[3]==0
changed=bytearray(models);changed[399:400]=b'\x80'
assert prepare_model(1555,changed)==7 and request(5,1555)[3]==0  # nonmonotone seam
changed=bytearray(models);struct.pack_into('<H',changed,418,400)
assert prepare_model(1556,changed)==7 and request(5,1556)[3]==0
# Generate a durable old-format predecessor so rollback also exercises migration.
assert start_profile(1560,0,factory)[3]==0
fill(1560,factory)
assert request(3,1560)[3]==0 and request(4,1560)[3]==0
assert prepare_model(1561,models)==0 and request(7,1561)[3]==0
assert bank(0xa8,24)[4]==13 and bank(0xa2,40)[36:39]==bytes((2,255,255))
call('motion_stop')
assert bank(0xa8,24)[4]==0  # preview unwinds even before commit
assert request(4,1561)[3]==0
reset_as_board(False)
m.mem_write(sr+5,b'\1')
caps=bank(0xa2,40)
assert caps[32:34]==struct.pack('<H',424) and caps[36:39]==bytes((3,255,255))
assert b''.join(bank(0xb0+o//32,min(32,424-o)) for o in range(0,424,32))==models
assert call('reg_read',0xbe,scratch,1)==0xffffffff
def expect_model(u,v):
    from math import trunc
    sign=-1 if u<0 else 1
    mag=abs(u)
    if not 16<mag<176 or abs(v)>=800: return u
    r=250*v*sign
    fade_u=min(256,min(mag-16,176-mag)*2048//160)
    fade_v=min(256,(800-abs(v))*2048//800)
    x=mag+trunc(trunc(mag*r/((1<<20)-r))*fade_u*fade_v/65536)
    pos=(x-16)*16
    if 0<pos<16*160:
        i,f=divmod(pos,160)
        x+=models[400+i]+trunc((models[401+i]-models[400+i])*f/160)
    return sign*x
for v in (-801,-800,-713,-256,0,256,713,800,801):
    for u in range(-182,183,7):
        assert pwm32(call('model_effort',u&0xffffffff,v&0xffffffff))==expect_model(u,v)
# With the motor stopped, AS5600 phases 0, 16, 32 have errors +2,+1,0
# counts. Physical PWM follows the corrected position even at the same goal.
for raw,offset in [(0,2),(16,1),(32,0),(4064,-2),(4080,0),(4095,1.875)]:
    m.mem_write(sr+40,b'\0')
    m.mem_write(symbols['encoder_as_raw'],struct.pack('<H',raw))
    setup_precision(500)
    assert precision()[3]==-int(offset*1380), (raw,precision())
    acquisition()
    assert (applied()<0 if offset>0 else applied()>0 if offset<0 else applied()==0)
# A command for eight actual native counts generates 72 linear PWM and then
# the requested inverse PWM curve. Independent native current/effort caps win.
m.mem_write(sr+40,b'\0');m.mem_write(symbols['encoder_as_raw'],struct.pack('<H',32))
setup_precision(500)
call('dual_output_sample',tick);call('dual_position_output',500,508);acquisition()
assert applied()==-expect_model(72,0)
m.mem_write(sr+48,struct.pack('<H',17))
acquisition()
assert applied()==-17 and precision()[1]
m.mem_write(sr+28,struct.pack('<H',10));m.mem_write(symbols['adc_on_phase_peak'],struct.pack('<H',30))
acquisition()
assert applied()==0
m.mem_write(sr+28,bytes(2));m.mem_write(symbols['adc_on_phase_peak'],bytes(2))

# The loaded-sweep lease freezes only static bias while the motor-position
# loop runs. Use the same fixed rotor, applied error and nonzero model maps.
def loaded_arm(token):
    return motion(6,token,uid+struct.pack('<HHB',470,530,60))

def prepare_sweep():
    m.mem_write(sr+40,b'\0')
    setup_precision(500)
    m.mem_write(sr+40,b'\0')
    call('dual_watch',tick)
    m.mem_write(sr+9,struct.pack('<HH',0,4095))
    m.mem_write(sr+55,b'\1')
    m.mem_write(sr+56,struct.pack('<H',500))
    m.mem_write(sr+64,bytes(2))
    m.mem_write(symbols['pid_state_arr'],bytes(4))
    ready(tick,500)

prior_loaded_test=bytes(m.mem_read(0x20000000,4096))
check_low_rate(6,-1,500,loaded=True)
m.mem_write(0x20000000,prior_loaded_test)

for token,loaded in ((1601,True),(1602,False)):
    prepare_sweep()
    assert (loaded_arm if loaded else arm)(token)[3]==0
    assert bank(0xa5,33)[32]==loaded and not m.mem_read(sr+40,1)[0]
    if loaded:
        assert step(3,token,1,30,20)[3]!=0 and not m.mem_read(sr+40,1)[0]
        assert step(2,token,1,38,24)[3]!=0  # outside the armed window
    assert step(2,token,1,4,64)[3]==0 and bank(0xa5,33)[32]==loaded
    m.mem_write(symbols['pid_state_arr'],bytes(4))
    before_count=precision()[-1]
    sequence=1
    for j in range(1000):
        acquisition();acquisition()
        call('dual_output_sample',tick);call('dual_position_output',500,504)
        ready(tick,500);call('motion_poll',tick)
        if j%100==99:
            sequence+=1
            assert motion(4,token,struct.pack('<H',sequence))[3]==0
    assert precision()[-1]-before_count>=1998 and applied()!=0 and abs(applied())<=60
    assert not precision()[1] and (precision()[4]==0 if loaded else precision()[4]>0),precision()
    assert motion(5,token)[3]==0 and bank(0xa5,33)[32]==0 and not m.mem_read(sr+40,1)[0]

for token,stop in ((1611,'disconnect'),(1612,'alarm'),(1613,'torque-off'),(1614,'travel'),(1615,'reset')):
    prepare_sweep()
    assert loaded_arm(token)[3]==0 and step(2,token,1,3,24)[3]==0
    if stop=='disconnect':
        end=int.from_bytes(bank(0xa5,32)[16:20],'little')
        call('motion_deadline_irq',end)
        assert bank(0xa5,33)[11]==2
        call('motion_poll',end)
    elif stop=='alarm':
        m.mem_write(sr+65,b'\1')
        call('motion_poll',tick)
        assert bank(0xa5,33)[11]==5
    elif stop=='torque-off':
        state=symbols['motor_ctrl_arr']
        m.mem_write(state+0x85,bytes((40,0)))
        m.mem_write(state+0x105,bytes((2,1,0,1,3)))
        call('uart_dispatch',state)
        assert bank(0xa5,33)[11]==1
    elif stop=='travel':
        ready(tick,532);call('motion_poll',tick)
        assert bank(0xa5,33)[11]==4
    else:
        reset_as_board(False)
        m.mem_write(sr+5,b'\1')
        assert bank(0xa5,33)[10]==0
    assert bank(0xa5,33)[32]==0 and not m.mem_read(sr+40,1)[0]
assert b''.join(bank(0xb0+o//32,min(32,424-o)) for o in range(0,424,32))==models
m.mem_write(sr+40,b'\0')
assert request(6,1562,uid+struct.pack('<I',2))[3]==0
assert bank(0xa2,40)[32:34]==struct.pack('<H',264) and bank(0xa8,24)[4]==0
prepare_sweep()
assert loaded_arm(1699)[3]==6 and bank(0xa5,33)[32]==0
assert bytes(m.mem_read(0x08007000,4096))==factory_region
print('Compiled schema 3 passed bounded output and drive maps, native PWM/current limits, profile preview, reboot, rollback and untouched legacy flash.')
print('Compiled loaded-sweep lease preserved motor control, limits and ordinary bias; STOP, release, alarm, travel, expiry and reset cleared the override.')

# Reproduce the host's unloaded rotor acquisition with a calibrated incumbent.
# These use real addressed A4/A5 dispatch and every byte in the emulated flash.
rotor_incumbent=bytearray(models)
rotor_incumbent[6]=57
rotor_incumbent[8:264]=bytes((17,18))*128
assert prepare_model(1701,rotor_incumbent)==0 and request(4,1701)[3]==0
before_capture=struct.unpack_from('<II',bank(0xa3,32),4)
rotor_capture=bytearray(rotor_incumbent)
rotor_capture[6]=0
assert prepare_model(1702,rotor_capture)==0
for rep in range(8):
    transaction=1710+rep
    ready(tick,500)
    assert bank(0xa0,40)[36]==57 and not bank(0xa3,32)[22]&8
    assert request(7,1702)[3]==0
    assert struct.unpack_from('<III',bank(0xa7,16),4)==(zlib.crc32(rotor_capture),zlib.crc32(rotor_capture),before_capture[0])
    assert bank(0xa0,40)[4:9]==rotor_incumbent[1:6] and bank(0xa0,40)[36]==0
    assert bank(0xa8,24)[4]==rotor_incumbent[7]
    assert loaded_arm(transaction)[3]==0 and step(2,transaction,1,4,40)[3]==0
    assert bank(0xa5,33)[32]==1
    if rep==3:
        deadline=int.from_bytes(bank(0xa5,32)[16:20],'little')
        call('motion_deadline_irq',deadline);call('motion_poll',deadline)
    else:
        assert motion(5,transaction)[3]==0
    assert bank(0xa0,40)[36]==57 and bank(0xa5,33)[32]==0 and m.mem_read(sr+40,1)==bytes(1)
assert request(5,1702)[3]==0
assert not bank(0xa3,32)[22]&11 and struct.unpack_from('<II',bank(0xa3,32),4)==before_capture
assert b''.join(bank(0xb0+o//32,min(32,424-o)) for o in range(0,424,32))==rotor_incumbent
assert arm(1799)[3]==0 and not bank(0xa5,33)[32] and motion(5,1799)[3]==0
print('Compiled GD32 restored the saved rotor-map strength after eight isolated preview/ARM cycles, including host loss; ordinary comparison ARM retained the original profile.')

# Use the actual schema-4 transaction and the signed bridge timer differential.
# Synthetic rotor trajectories below are in MT6701 ticks (1380 per output count).
observed=bytearray(models[:424])
observed[0],observed[7]=4,1|16|32|64
observed.extend(struct.pack('<4H8B3H',20*16,25*16,300,256,1,100,0,20,3,4,0,0,3932,2458,512))
for tx,(index,value) in enumerate(((7,32),(7,16),(7,32|16|2|1),(432,100),
                                   (434,7),(435,61),(436,0),(437,33),(438,1),(441,128),(445,255)),1800):
    bad=observed.copy();bad[index]=value
    assert prepare_model(tx,bad)==7 and request(5,tx)[3]==0
assert prepare_model(1820,observed)==0 and request(7,1820)[3]==0
assert bank(0xa8,24)[4]==observed[7] and bank(0xa2,40)[36]==3
call('motion_stop')
assert bank(0xa8,24)[4]==rotor_incumbent[7] and request(4,1820)[3]==0
reset_as_board(False)
m.mem_write(sr+5,b'\1')
assert bank(0xa2,40)[32:34]==struct.pack('<H',446) and bank(0xa2,40)[36:39]==bytes((4,255,255))
assert b''.join(bank(0xb0+o//32,min(32,446-o)) for o in range(0,446,32))==observed

def observation():
    packet=bank(0xac,32)
    assert packet[:3]==b'OB\1' and bank(0xac,24)==packet[:24]
    return struct.unpack_from('<B5iIhBB',packet,3)

def observe_output(actual=500,goal=500):
    call('dual_output_sample',tick)
    call('dual_position_output',actual,goal)

def physical_pwm(edge,duty):
    edge &= 0xffffffff
    word(symbols['cycles'],edge)
    word(symbols['origin_counter'],0)
    set_time(edge)
    word(0x48000014,0x40)
    word(0x40012c3c,max(duty,0));word(0x40012c34,max(-duty,0))
    call('encoder_pwm_update')

# Signed area across multiple real PWM IRQ edges and both tick/area wraps.
for edge in (20000,0xfffffa00):
    physical_pwm(edge,0);call('encoder_capture_drive',edge,0)
    physical_pwm(edge+600,30);physical_pwm(edge+1800,-10)
    call('encoder_capture_drive',(edge+3000)&0xffffffff,3000)
    assert struct.unpack('<hhh',m.mem_read(symbols['motor_drive'],6))==(8,-10,30)
    call('encoder_capture_drive',(edge+6000)&0xffffffff,3000)
    assert struct.unpack('<hhh',m.mem_read(symbols['motor_drive'],6))==(-10,-10,-10)

def plant_tick(duty,delta):
    call('encoder_capture_drive',tick,0)  # The manual ARM fixture bypasses the I2C scheduler.
    physical_pwm(tick,duty)
    call('encoder_capture_drive',(tick+3000)&0xffffffff,3000)
    acquisition(delta)
    report=observation()
    assert report[6:8]==(tick,duty) and abs(applied())<=120,report
    return report

setup_precision(500)
word(symbols['pid_state_arr']+12,0)
for duty in (10,-10,10):
    # A fixed load prevents movement. Disturbance converges to -B*u.
    signs=[]
    for i in range(1800):
        report=plant_tick(duty,0)
        if i%2==0: observe_output()
        signs.append(report[5])
    assert abs(report[3]+25*duty)<25,(duty,report)
    assert max(abs(r) for r in signs)<=64
    if duty<0:
        assert min(signs)<0 and not max(signs)>0 and report[0]&32
assert report[0]&48==48
assert not any(plant_tick(0,0)[5] for _ in range(2))
assert observation()[3]==0 and observation()[8]==0

# Compare the moving outer loop at different commanded speeds. A rigidly
# lagging pair produces no correction. A measured intershaft split also needs
# an output error of the same sign and qualified unsaturated motor feedback.
def moving_bias(speed,split=1):
    setup_precision(500)
    p=symbols['pid_state_arr']
    m.mem_write(p,bytes(48))
    for j in range(1600):
        plant_tick(10,split*690 if j<2 else 0)
        if j%2==0:
            word(p+12,speed*10)
            observe_output(500,504)
    return precision()[4]

slow,mid,fast,unqualified=[moving_bias(s) for s in (10,150,300,301)]
assert slow>mid>fast>0 and unqualified==0,(slow,mid,fast,unqualified)
assert moving_bias(10,0)==moving_bias(10,-1)==0
print('Moving bias Q4 over 0.8 s at 10, 150, 300 and 301 counts/s:',slow,mid,fast,unqualified)

# A pure encoder position ramp in and out of the qualified PWM interval.
for sign in (1,-1):
    setup_precision(500)
    for n in range(180):
        if not n%2: observe_output()
        report=plant_tick(sign*12,sign*7)
    assert report[8] and sign*report[2]>6*256 and report[0]&(1 if sign>0 else 2),report
    for n in range(120):
        if not n%2: observe_output()
        report=plant_tick(sign*101,sign*7)
    assert not report[8] and report[3]==0 and sign*report[2]>6*256, report
    assert abs(report[1]/65536-sign*300*7/1380)<.05
    observe_output(500+sign,500+sign)
    report=plant_tick(0,0)
    assert abs(report[1]/65536-sign*(300*7/1380-1))<.06

# The prospective trajectory uses a copy. A stationary motor can get positive
# and negative FF for both acceleration and braking without any sensor derivative.
state=symbols['pid_state_arr']
for direction in (1,-1):
    for braking in (False,True):
        setup_precision(500)
        image=bytearray(48)
        struct.pack_into('<iii',image,8,0,direction*(100 if braking else 0),100)
        struct.pack_into('<qq',image,24,5000000,5000000+direction*(0 if braking else 10000))
        # A stationary planner step with an unbounded accel uses its target directly.
        if braking: struct.pack_into('<i',image,8,100)
        m.mem_write(state,bytes(image))
        acquisition();acquisition()
        observe_output()
        assert bytes(m.mem_read(state,len(image)))==image
        acquisition(); ff=observation()[4]
        assert ff*(direction if not braking else -direction)>0 and abs(ff)<=20,(direction,braking,ff,observation())
        assert observation()[0]&(4 if ff>0 else 8)
        m.mem_write(sr+48,struct.pack('<H',2));acquisition()
        assert abs(applied())<=2 and observation()[4]==0

m.mem_write(sr+40,b'\0');call('dual_watch',tick)
assert not bank(0xa8,24)[5]
generation=int.from_bytes(bank(0xa3,32)[4:8],'little')
assert request(6,1850,uid+struct.pack('<I',generation))[3]==0
assert bank(0xa8,24)[4]==rotor_incumbent[7] and bank(0xa2,40)[36]==3
assert prepare_model(1830,observed)==0 and request(4,1830)[3]==0
independent=observed.copy()
independent[7]=1|32
independent[440:]=bytes(6)
assert prepare_model(1840,independent)==0 and request(7,1840)[3]==0
setup_precision(500)
image=bytearray(48)
struct.pack_into('<i',image,16,100)
struct.pack_into('<qq',image,24,5000000,5010000)
m.mem_write(state,bytes(image))
acquisition();acquisition();observe_output();acquisition()
flags,x,v,d,ff,takeup,*_=observation()
assert flags==4 and ff>0 and d==takeup==0,observation()
m.mem_write(sr+40,b'\0');call('dual_watch',tick)
assert request(5,1840)[3]==0 and bank(0xa8,24)[4]==observed[7]
assert observation()==(0,)*10
assert bank(0xa2,40)[36]==4
# A UART STOP can release the servo after the control loop prepared its
# arguments. The GPIO gate rechecks torque inside its critical section.
word(0x48000018,0);word(0x48000028,0)
m.mem_write(symbols['timer_ctrl_arr']+6,bytes(1))
call('pwm_apply_output',symbols['timer_ctrl_arr'],75,1)
assert getword(0x48000018)==0 and getword(0x48000028)==0x40
assert bytes(m.mem_read(0x08007000,4096))==factory_region
print('Compiled schema 4 passed signed observer, predicted acceleration/braking, gradual backlash reversals, domain exit, PWM caps, preview/reboot/rollback and legacy preservation.')

# Exercise the shipped ARM controller at a constant one-count/s velocity error.
output=observe_output
# Integer area remains measurable even when one sample is below a Q8 PWM step.
def signed_reg(address):
    return struct.unpack('<i',m.mem_read(address,4))[0]

def numeric_start(kp=1,ki=7):
    setup_precision(500)
    m.mem_write(sr+40,bytes(1));call('dual_watch',tick)
    m.mem_write(scratch,bytes((68,1,1,kp,1,ki,12,0)))
    assert call('reg_write',0xa0,scratch,8)==8
    m.mem_write(sr+40,b'\1')
    output(500,500)

# Use an existing ordinary motor-position profile; no observer feedback or PWM FF.
plain=bytearray(observed);plain[7]=1
assert prepare_model(1900,plain)==0 and request(7,1900)[3]==0
for direction in (1,-1):
    numeric_start()
    word(pid+12,100)                         # Pause slow output trim during the isolated test.
    for i in range(60):
        output(500,500+direction);acquisition()
    integral=struct.unpack_from('<i',dual_state(),28)[0]
    assert integral==direction*(60*16*7*3000//375000),(direction,integral)
    # Equal opposite error cancels both whole and substep contributions.
    for i in range(60):
        output(500,500-direction);acquisition()
    assert struct.unpack_from('<i',dual_state(),28)[0]==0
    m.mem_write(sr+40,bytes(1));call('dual_watch',tick)
    assert signed_reg(symbols['integral_remainder'])==0
    # An invalid interval restarts a continuous speed measurement at zero.
    call('dual_motor_sample',tick,0,300)
    for delta in [direction]*80+[0]*40:
        acquisition(delta)
        if delta: plateau=struct.unpack_from('<i',dual_state(),12)[0]
    assert plateau==direction*(69565//3000)
    assert struct.unpack_from('<i',dual_state(),12)[0]==0
assert request(5,1900)[3]==0

# Exercise the signed speed increment and the fractional position reference with
# the integer reference and motor measurements held at the same output angle.
def planner_error16(position):
    whole=int(position/10000)
    return int((position-whole*10000)*16/10000)

for chunk,flags in enumerate((1,129,129|32)):
    image=bytearray(observed);image[7]=flags;tx=1901+chunk
    assert prepare_model(tx,image)==0 and request(7,tx)[3]==0
    for sign in (-1,1):
        tick=0xffffffff-70*3000-12000
        numeric_start()
        # The actual 64-bit native reference crosses zero during the trajectory.
        start=-sign*500;end=sign*1025
        word(pc+44,1);word(pc+36,0);im=bytearray(44)
        struct.pack_into('<i',im,16,375)
        struct.pack_into('<qq',im,24,start,end)
        m.mem_write(pid,bytes(im));m.mem_write(sr+46,struct.pack('<H',256))
        sequence=[]
        for n in range(8):
            dt=(6000,4500,7500,6000)[n%4]
            previous_tick=tick
            tick=(tick+dt)&0xffffffff
            if n==2: assert tick<previous_tick
            word(symbols['cycles'],tick);word(symbols['origin_counter'],0);set_time(tick)
            before=struct.unpack('<q',m.mem_read(pid+24,8))[0]
            call('position_motion_guard',pid)
            after=struct.unpack('<q',m.mem_read(pid+24,8))[0]
            output(500,500);call('dual_motor_sample',tick,0,3000)
            actual=struct.unpack_from('<i',dual_state(),16)[0]
            expected=0 if flags==1 or n==0 else int((after-before)*9600/dt)+planner_error16(after)
            assert actual==expected,(sign,flags,n,before,after,actual,expected)
            sequence.append(after-before)
        assert sequence==[sign*375]*4+[sign*25,0,0,0],sequence
        # Restart the actual native trapezoidal planner and compare every slope,
        # including acceleration and the clamp on the *total* speed request.
        m.mem_write(sr+46,struct.pack('<H',5))
        im=bytearray(44);struct.pack_into('<iii',im,8,20,0,300)
        struct.pack_into('<qq',im,24,0,sign*10000)
        m.mem_write(pid,bytes(im));increments=[]
        for n in range(8):
            tick=(tick+6000)&0xffffffff
            word(symbols['cycles'],tick);set_time(tick)
            before=struct.unpack('<q',m.mem_read(pid+24,8))[0]
            call('position_motion_guard',pid)
            increment=struct.unpack('<q',m.mem_read(pid+24,8))[0]-before
            increments.append(increment);output(500,500);call('dual_motor_sample',tick,0,3000)
            pos=struct.unpack('<q',m.mem_read(pid+24,8))[0]
            demand=int(increment*9600/6000)+planner_error16(pos)
            want=0 if flags==1 else max(-80,min(80,demand))
            assert struct.unpack_from('<i',dual_state(),16)[0]==want
        assert len(set(increments))>=3 and max(map(abs,increments))>50,increments
        # Fresh shaft observations alone cannot revive a stale planner update.
        for _ in range(3): acquisition();output(500,500)
        acquisition()
        assert struct.unpack_from('<i',dual_state(),16)[0]==0 and dual_state()[9]==0
        m.mem_write(sr+40,bytes(1));call('dual_watch',tick)
        assert struct.unpack_from('<i',dual_state(),16)[0]==0
    assert request(5,tx)[3]==0
print('Compiled ARM preserved signed substep PI area, converged velocity IIR to zero, and added the signed native planner increment once at reversals, fractional endpoints and rest.')

# A rotor following the native planner exactly must receive the same signed
# speed demand throughout a slow ramp, including the transition at each R67
# count. Read the actual native register and both A0 values from the shipped ELF.
ramp=bytearray(observed);ramp[7]=129
assert prepare_model(1960,ramp)==0 and request(7,1960)[3]==0
for sign in (-1,1):
    numeric_start(kp=9,ki=7)
    m.mem_write(sr+46,struct.pack('<H',6))
    word(pc+44,1);word(pc+36,0)
    trajectory=bytearray(44)
    struct.pack_into('<i',trajectory,16,60)
    struct.pack_into('<qq',trajectory,24,500*10000,(500+sign*2)*10000)
    m.mem_write(pid,bytes(trajectory))
    previous_motor=0
    for n in range(1,337):
        tick=(tick+6000)&0xffffffff
        word(symbols['cycles'],tick);word(symbols['origin_counter'],0);set_time(tick)
        call('position_motion_guard',pid)
        travel=sign*min(60*n,20000)
        assert struct.unpack('<q',m.mem_read(pid+24,8))[0]==500*10000+travel
        native_goal=signed_reg(pc+12)
        assert native_goal==(500*10000+travel)//10000
        motor=round(travel*1380/10000)
        output(500+round(travel/10000),native_goal)
        call('dual_motor_sample',tick,motor-previous_motor,6000)
        previous_motor=motor
        expected=sign*int((min(n*60,20000)-min((n-1)*60,20000))*9600/6000)
        if n>1:
            frame=dual_state()
            assert frame[9]==0 and struct.unpack_from('<i',frame,16)[0]==expected,(sign,n,frame)
    m.mem_write(sr+40,bytes(1));call('dual_watch',tick)
assert request(5,1960)[3]==0
print('Both perfect 6-count/s rotor trajectories retained the proper signed velocity through each native goal code and reached zero at the whole-count endpoint.')

# A stationary reference can coexist with real sub-output-count rotor motion
# and AS changing one code. Replay that measured failure *shape* for six seconds;
# this is not a simulated mechanical plant or proof of physical stability.
# Force compensation must remain active while position error crosses zero, and
# must never switch the complete Coulomb term at a stopped native trajectory.
import math
for flags in (1,129):
    image=bytearray(observed);image[7]=flags;image[6]=100
    image[8:264]=bytes((3,32))*128
    tx=2000+flags
    assert prepare_model(tx,image)==0 and request(7,tx)[3]==0
    setup_precision(500)
    m.mem_write(sr+40,bytes(1));call('dual_watch',tick)
    m.mem_write(scratch,bytes((68,1,1,6,12,5,12,100)))
    assert call('reg_write',0xa0,scratch,8)==8
    m.mem_write(sr+40,b'\1');output(500,500)
    word(pid+12,0)
    previous=0;targets=set();measured=[];outputs=[]
    for n in range(12000):
        rotor=round(450*math.sin(2*math.pi*n/2600))
        if not n%2:
            actual=500+int(rotor>420)
            output(actual,500)
            outputs.append(actual)
        acquisition(rotor-previous);previous=rotor
        if not n%40:
            frame=mapped_detail()
            assert frame[9]==0 and int.from_bytes(frame[37:38],'little',signed=True)==-3,(flags,n,frame)
            target=struct.unpack_from('<i',frame,16)[0]
            targets.add((target>0)-(target<0))
            measured.append(rotor)
            assert abs(applied())<=120
    assert {-1,1}<=targets and max(measured)-min(measured)>850
    assert max(outputs)-min(outputs)==1
    m.mem_write(sr+40,bytes(1));call('dual_watch',tick)
    assert mapped_detail()[37]==0
    # A stale nonzero reference cannot energize a released controller; the
    # native restart resets its speed before the next regulated trajectory.
    word(pid+12,100)
    output(500,501);acquisition()
    assert mapped_detail()[37]==0 and m.mem_read(sr+40,1)==b'\0'
    assert call('dual_protected_effort',75)==0
    word(pc+44,1);call('position_pid_reset',pid)
    assert getword(pid+12)==0 and request(5,tx)[3]==0
print('Six-second ARM holds preserved force-only compensation during 900-tick MT reversals and one-code AS changes, with planner velocity both disabled and enabled.')

# Exact continuous AS quantization-bin calculation against the independent
# rational reference, including negative packed Q4 corrections and knot seams.
import runpy
mapped_interval_q8=runpy.run_path(str(Path(__file__).resolve().parents[2]/'calibration/output_bin.py'))['mapped_interval_q8']
physical_fixture=json.loads((Path(__file__).resolve().parents[2]/'calibration/tests/data/holding_profile_gen19.json').read_text())
holding_image=bytes.fromhex(physical_fixture['payload_hex'])
assert zlib.crc32(holding_image)==physical_fixture['crc32']
holding_knots=list(struct.unpack('128b',holding_image[272:400]))
bin_maps=([0]*128,[round(110*math.sin(i*2*math.pi/128)) for i in range(128)],
          [-128,-1,126,127]+[-128]*124,holding_knots)
bin_cases=0
def trunc_div(value,denominator):
    return (abs(value)//denominator)*(-1 if value<0 else 1)
for number,knots in enumerate(bin_maps):
    image=bytearray(holding_image);image[272:400]=struct.pack('128b',*knots)
    tx=2200+number
    assert prepare_model(tx,image)==0 and request(7,tx)[3]==0
    setup_precision(0)
    for raw in range(4096):
        m.mem_write(symbols['encoder_as_raw'],struct.pack('<H',raw))
        low,high=mapped_interval_q8(raw,knots)
        center=(low+high)/512
        i,f=divmod(raw,32);product=(knots[(i+1)&127]-knots[i])*f
        q4=knots[i]*4+(abs(product)//8)*(-1 if product<0 else 1)
        goals=(math.floor(center)-1,math.floor(center),math.ceil(center),math.ceil(center)+1)
        for error in tuple(goal-raw for goal in goals)+(-8191,8191):
            # Exercise the real outer loop: GCC may inline output_reference.
            # actual=0 corresponds to a canonical zero at this physical raw
            # code; integer error then removes that frame offset exactly.
            m.mem_write(symbols['regulating'],b'\0')
            tick=(tick+6000)&0xffffffff
            output(0,error)
            assert signed_reg(symbols['rotor_gap'])==-trunc_div(q4*1380,16),(raw,error,q4)
            word(symbols['bias_time'],0);word(symbols['bias_rate256'],64)
            word(symbols['bias_rate_remainder'],0)
            m.mem_write(symbols['saturated'],b'\0')
            tick=(tick+6000)&0xffffffff
            output(0,error)
            inside=low<=(raw+error)*256<=high
            bias_error=0 if inside else error*16+q4
            requested=max(-32,min(32,bias_error))*16
            rate=64+trunc_div((requested-64)*6000,187500) if bias_error else 0
            expected=trunc_div(rate*6000,256) if bias_error else 0
            assert signed_reg(symbols['bias_rate256'])==rate,(raw,error,inside,rate,signed_reg(symbols['bias_rate256']))
            assert signed_reg(symbols['bias_time'])==expected,(raw,error,inside,expected)
            bin_cases+=1
    m.mem_write(sr+40,b'\0');call('dual_watch',tick)
    assert request(5,tx)[3]==0
print('Compiled mapped-bin/unchanged signed Q4 parity:',bin_cases,'cases, including full raw wrap and error limits.')

# The exact saved map now has an equilibrium inside its AS code bin. Preserve
# an already earned quarter-count bias and a nonzero inner integral; clear only
# the outer bias RATE. Both sensors are still sampled and the motor loop runs.
for number,(raw,goal) in enumerate(((2612,2527),(2613,2528))):
    tx=2300+number
    assert prepare_model(tx,holding_image)==0 and request(7,tx)[3]==0
    m.mem_write(symbols['encoder_as_raw'],struct.pack('<H',raw))
    setup_precision(goal)
    m.mem_write(sr+40,bytes(1));call('dual_watch',tick)
    m.mem_write(scratch,bytes((68,1,1,6,12,5,12,100)))
    assert call('reg_write',0xa0,scratch,8)==8
    m.mem_write(sr+40,b'\1');output(goal,goal)
    word(pid+12,0)
    word(symbols['bias_time'],1500000)  # 1/4 output count in six-MHz time units.
    word(symbols['bias_rate256'],64)
    word(symbols['rotor_gap'],345)
    word(symbols['integral256'],7*256)
    word(symbols['integral_remainder'],0)
    for n in range(12000):
        if not n%2:output(goal,goal)
        acquisition()
        if not n%40:
            assert signed_reg(symbols['bias_time'])==1500000,(raw,n,precision())
            assert signed_reg(symbols['bias_rate256'])==0
            assert signed_reg(symbols['integral256'])==7*256
            assert struct.unpack_from('<i',dual_state(),16)[0]==0
            assert dual_state()[9]==0 and not bank(0xa8,24)[6]
    # A real neighboring-code displacement outside the mapped bin still
    # drives the outer loop in its original correcting direction.
    for direction in (-1,1):
        word(symbols['bias_time'],0);word(symbols['bias_rate256'],0)
        word(symbols['integral256'],0);word(symbols['integral_remainder'],0)
        m.mem_write(symbols['encoder_as_raw'],struct.pack('<H',raw-direction))
        for n in range(80):
            if not n%2:output(goal-direction,goal)
            acquisition()
        assert direction*signed_reg(symbols['bias_time'])>0,(raw,direction,precision())
    m.mem_write(sr+40,bytes(1));call('dual_watch',tick)
    assert request(5,tx)[3]==0
print('Six-second exact gen19 holds at2527/2528 froze only outer rate, preserved bias and inner integral, and corrected both neighboring-code displacement signs.')
