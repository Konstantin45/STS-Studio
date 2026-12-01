"""Continuous output observation through accepted AS/MT callbacks, on ARM.

--offline-oversize is research-only: it never permits profile flash tests or
packaging, and requires an explicitly OFFLINE-OVERSIZE directory.
"""
import json
import runpy
import struct
import sys
from pathlib import Path

here=Path(__file__).resolve()
prefix=here.with_name('test_device_elf.py').read_text().split('# Compare the flash-efficient divider')[0]
if '--offline-oversize' in sys.argv:
    assert 'OFFLINE-OVERSIZE' in str(Path(sys.argv[1]).name)
    prefix=prefix.replace('len(binary) <= 0x6800', 'len(binary) <= 0x6c00')
context={'__name__':'output_estimate_fixture'}
exec(prefix,context)
m,s,call=context['m'],context['symbols'],context['call']
for base in (0x40013000,0x1ffff000,0x40022000):m.mem_map(base,4096)
m.mem_write(s['_sdata'],bytes(m.mem_read(s['_sidata'],s['_edata']-s['_sdata'])))
sr,ec,pc,pid,ei=(s[x] for x in ('servo_regs_arr','encoder_ctrl_arr','pwm_ctrl_arr','pid_state_arr','encoder_i2c_arr'))
call('servo_defaults_init')
initial=bytes(m.mem_read(0x20000000,4096))
profile=bytes.fromhex(json.loads((here.parents[2]/'calibration/tests/data/holding_profile_gen19.json').read_text())['payload_hex'])
PAGE_A,PAGE_B=0x08007000,0x08007200  # immutable RAM-model data, never physical flash writes
assert len(profile)<=512
m.mem_write(PAGE_A,profile)

def word(address,value):m.mem_write(address,struct.pack('<I',value&0xffffffff))
def signed(address):return struct.unpack('<i',m.mem_read(address,4))[0]
def trunc(value,divisor):return (abs(value)//divisor)*(-1 if value<0 else 1)
def estimate():return struct.unpack('<3iIhB',m.mem_read(s['output_estimate'],19))
def absolute():
    q=estimate();return q[0]+q[2]*65536
def clock(tick):
    word(s['cycles'],tick);word(s['origin_counter'],0);word(0xe000e018,(-tick)&0xffffff)
def motor(tick,delta=0):
    global last_motor,now
    interval=(tick-last_motor)&0xffffffff
    count=struct.unpack('<I',m.mem_read(s['motor'],4))[0]
    m.mem_write(s['motor'],struct.pack('<4I',count+1,0,tick,interval))
    phase=(struct.unpack('<H',m.mem_read(s['previous_motor'],2))[0]+delta)&16383
    m.mem_write(s['previous_motor'],struct.pack('<H',phase))
    clock(tick);call('dual_motor_sample',tick,delta,interval)
    last_motor=now=tick
def output(tick,raw):
    global now
    clock(tick);word(s['started'],(tick-300)&0xffffffff)
    m.mem_write(s['stock_pending'],b'\1')
    m.mem_write(ei,bytes((6,raw>>8,raw&255)));m.mem_write(ei+5,b'\x0c')
    assert call('encoder_read_complete',ec)==1
    call('encoder_publish');call('pid_output_apply',pc)
    now=tick
def cycle(raw,delta=0):
    t=now
    motor((t+3000)&0xffffffff,delta)
    motor((t+6000)&0xffffffff,delta)
    output((t+6001)&0xffffffff,raw)
def reset(raw=2612,zero=85,image=None,tick=1_000_000):
    global now,last_motor
    m.mem_write(0x20000000,initial)
    m.mem_write(PAGE_A,profile if image is None else bytes(image))
    m.mem_write(ec,struct.pack('<9i',s['encoder_vtable'],0,0,0,0,0,0,0,zero))
    m.mem_write(sr+18,b'\x0c');m.mem_write(sr+30,b'\1');m.mem_write(sr+33,b'\0');m.mem_write(sr+40,b'\0')
    m.mem_write(sr+16,struct.pack('<H',500));m.mem_write(sr+48,struct.pack('<H',120))
    now=last_motor=tick
    clock(tick);call('dual_load_profile',PAGE_A)
    for _ in range(20):motor((now+3000)&0xffffffff)
    output((now+1000)&0xffffffff,raw)
    assert estimate()[-1]==1

# First post-epoch motor interval is a baseline, not post-seed movement.
reset()
before=estimate();m.mem_write(sr+40,b'\1')
assert call('dual_position_output',signed(pc+8),2527)==0
assert m.mem_read(s['regulating'],1)==b'\0' and estimate()==before
before=estimate();motor(now+3000,17)
assert estimate()[0]==before[0] and estimate()[-1]==2
assert m.mem_read(s['regulating'],1)==b'\0'
output(now+1000,2612);call('dual_position_output',signed(pc+8),2527)
assert m.mem_read(s['regulating'],1)==b'\1'
m.mem_write(sr+40,b'\0');call('dual_watch',now)
before=estimate();motor(now+3000,17)
assert estimate()[0]-before[0]==trunc(17*65536,1380)
assert estimate()[4]==17*65536-trunc(17*65536,1380)*1380
print('PASS explicit cold epoch baseline; subsequent MT motion feeds through while released')

# Exact continuous center, not the midpoint of an asymmetric transformed bin.
for left,right,raw in ((0,-1,1),(-1,0,1),(-1,0,31),(0,127,0)):
    image=bytearray(profile);knots=[0]*128
    knots[0],knots[1]=left,right
    if raw==0:knots[127]=127
    image[272:400]=struct.pack('128b',*knots)
    reset(raw,0,image)
    correction=(left*32+(right-left)*(raw&31))*512
    assert estimate()[0]==-correction,(left,right,raw,estimate())
print('PASS exact Q7 map center, signed interpolation and unequal knot-side slopes')

# Constant-denominator anchor conversion must keep C signed truncation, not
# an arithmetic shift that rounds a negative fractional tick down.
reset();motor(now+3000);m.mem_write(sr+40,b'\1')
values=set(range(-70000,70001,137)) | {0,1,-1,8388608,-8388608,8388607,-8388607,4095,-4095,4096,-4096,65535,-65535,65536,-65536}
for value in values:
    word(s['output_estimate'],value);m.mem_write(s['regulating'],b'\0')
    call('dual_position_output',signed(pc+8),2527)
    assert signed(s['rotor_gap'])==trunc(value*1380,65536),value
print('PASS exact signed Q16-to-MT anchor conversion:',len(values),'fractional and accepted-bound cases')

# Wide AS innovation area crosses the low-word boundary in both directions.
# Its final signed remainder must equal arbitrary-precision division exactly.
plain_bounds=bytearray(profile);plain_bounds[7]=129;plain_bounds[272:400]=bytes(128)
for value in (-8388608,-65537,-1,0,1,65537,8388608):
    for remainder in (-5999999,0,5999999):
        for dt in (6000,9000):
            reset(500,0,plain_bounds)
            word(s['output_estimate'],value);word(s['output_estimate']+4,remainder)
            word(s['motor_at'],now+dt)  # fresh zero-delta observation at this boundary
            numerator=-value*dt+remainder;step=trunc(numerator,6000000)
            output(now+dt,500)
            assert estimate()[0]==value+step
            assert estimate()[1]==numerator-step*6000000
print('PASS 42 wide signed AS-innovation/remainder boundary cases')

# Common released history makes the final AS code a small measurement update,
# rather than choosing a new one-count motor reference at enable.
reset();motor(now+3000)
for n in range(1600):cycle(2612+(n&1))
assert m.mem_read(sr+40,1)==b'\0'
history=bytes(m.mem_read(0x20000000,4096));history_now,history_motor=now,last_motor
starts=[]
for raw in (2612,2613):
    m.mem_write(0x20000000,history);now,last_motor=history_now,history_motor
    cycle(raw)
    position=absolute()
    m.mem_write(sr+40,b'\1')
    call('dual_position_output',signed(pc+8),2527)
    seed=signed(s['rotor_gap'])
    motor(now+3000)
    starts.append((position,signed(s['target16']),signed(pc+8)*1380+seed))
assert abs(starts[0][0]-starts[1][0])<=70,starts
assert abs(starts[0][1]-starts[1][1])<=6,starts
assert abs(starts[0][2]-starts[1][2])<=3,starts
print('PASS shared-history adjacent-code startup: Q16 estimate, target Q4 and absolute MT anchor:',starts)

# STOP/release and gain-only changes preserve observation, while I and trim
# reset. Repeated control enable cannot reset the estimator to the current AS.
m.mem_write(sr+40,b'\0');call('dual_watch',now)
saved=estimate();assert signed(s['integral256'])==signed(s['bias_time'])==0
m.mem_write(0x20000c40,bytes((68,1,1,6,24,5,12,100)))
assert call('reg_write',0xa0,0x20000c40,8)==8
assert estimate()==saved
changed=bytearray(profile);changed[3]=24
m.mem_write(PAGE_B,bytes(changed));call('dual_load_profile',PAGE_B)
assert estimate()==saved
m.mem_write(sr+40,b'\1');call('dual_position_output',signed(pc+8),2527)
assert estimate()==saved
m.mem_write(sr+40,b'\0');call('dual_watch',now)
assert estimate()==saved
print('PASS torque release/enable and gain-only A0/profile preserve continuous observation')

def uart_motion(packet):
    state=s['motor_ctrl_arr'];scratch=0x20000c40
    m.mem_write(state+0x85,b'\xa5'+packet)
    m.mem_write(state+0x105,bytes((len(packet)+1,1,0,1,3)))
    call('uart_dispatch',state)
    assert call('reg_read',0xa5,scratch,32)==32
    receipt=bytes(m.mem_read(scratch,32))
    assert receipt[3]==0,receipt
    return receipt

# Full native UART ARM/MOVE/STOP transitions use the same persistent estimate.
# The MT fixture publishes its accepted count/time before the actual callback,
# exactly as encoder_bus does; AS publication itself uses the real callback.
saved=estimate();token=41251
m.mem_write(sr+9,bytes(2));m.mem_write(sr+11,struct.pack('<H',4095));m.mem_write(sr+55,b'\1')
receipt=uart_motion(b'\1'+struct.pack('<I',token)+bytes(12)+struct.pack('<HHB',2500,2550,120))
origin=struct.unpack_from('<H',receipt,20)[0]
assert receipt[10]==1 and estimate()==saved
uart_motion(b'\2'+struct.pack('<IHhH',token,1,2527-origin,32))
call('pid_compute',pid);call('motor_output_apply',s['adc_state_arr'])
assert estimate()==saved and m.mem_read(s['regulating'],1)==b'\1'
uart_motion(b'\5'+struct.pack('<I',token))
assert estimate()==saved and m.mem_read(sr+40,1)==b'\0'
print('PASS actual UART ARM/MOVE/STOP and native control dispatch retain released observation history')

# Constant output displacement still reconciles with AS at DC. Motor-only
# sub-code motion above passed through immediately; these are separate paths.
plain=bytearray(profile);plain[7]=129;plain[272:400]=bytes(128)
reset(500,0,plain);motor(now+3000);output(now+1000,500)
start=absolute()
for n in range(1000):cycle(501)
change=(absolute()-start)/65536
assert 0.62<change<0.65,change
saved=estimate()
for _ in range(20):call('dual_output_position',501)
assert estimate()==saved  # repeated control/read calls are not new observations

# An actual target outside the accepted AS bin retains signed static-load
# correction; the estimator neither suppresses DC error nor fabricates motion.
for goal,sign in ((2526,-1),(2529,1)):
    reset(2613);motor(now+3000)
    for _ in range(50):cycle(2613)
    m.mem_write(sr+40,b'\1');call('dual_position_output',2528,goal)
    for _ in range(150):
        cycle(2613);call('dual_position_output',2528,goal)
    assert sign*signed(s['bias_time'])>0,(goal,estimate(),signed(s['bias_time']))
    assert sign*signed(s['integral256'])>0
    assert not m.mem_read(s['saturated'],1)[0]
print('PASS one-second DC reconciliation, one update per AS and both signed static-load corrections')

# Output-map epochs, real R31 callback, native modes and sensor failures are
# distinct from ordinary control release. None may retain an old anchor.
reset();motor(now+3000)
m.mem_write(PAGE_B,bytes(changed));call('dual_load_profile',PAGE_B)
changed[272]+=1;m.mem_write(PAGE_A,bytes(changed));call('dual_load_profile',PAGE_A)
assert not estimate()[-1]
output(now+1000,2613);assert estimate()[-1]==1
motor(now+3000);assert estimate()[-1]==2
m.mem_write(sr+31,struct.pack('<h',86))
call('uart_parse_byte',s['motor_ctrl_arr'],31,2)
assert not estimate()[-1]
call('dual_position_output',signed(pc+8),2527)
assert estimate()[-1]==1 and signed(ec+32)==86
assert estimate()[2]==signed(ec+4)
for reason in ('mode','polarity','scale','stale_motor','stale_output','invalid_motor','fault'):
    reset();motor(now+3000)
    if reason=='mode':m.mem_write(sr+33,b'\3');call('dual_output_position',signed(ec+4))
    elif reason=='polarity':m.mem_write(sr+18,b'\x8c');call('uart_parse_byte',s['motor_ctrl_arr'],18,1)
    elif reason=='scale':m.mem_write(sr+30,b'\2');call('uart_parse_byte',s['motor_ctrl_arr'],30,1)
    elif reason=='stale_motor':clock(now+10000);call('dual_output_position',signed(ec+4))
    elif reason=='stale_output':call('dual_watch',now+10000)
    elif reason=='invalid_motor':motor(now+10000)
    else:
        m.mem_write(sr+40,b'\1');m.mem_write(sr+65,b'\2');call('dual_watch',now)
    assert not estimate()[-1],reason
print('PASS map/offset/native-frame/health epochs invalidate; actual R31 callback reseeds new native frame')

# The other native-zero writer is the EEPROM/runtime initializer; it must
# invalidate even when called with an already populated observation history.
reset();motor(now+3000)
m.mem_write(sr+31,struct.pack('<h',86));call('usart1_baud_init',pc)
assert not estimate()[-1] and signed(ec+32)==86
print('PASS native EEPROM initialization invalidates a populated estimator')

# Constant velocity: use causal AS/MT orderings and the real clock wrap. The
# estimate is not an atomic two-sensor observation; one unresolved seed interval
# and quantized AS bins bound its startup/skew error, rather than interpolation.
for skew in (-1000,1000):
    for origin in (1000000,0xffff0000):
        reset(500,0,plain,origin)
        start=now;start_motor=last_motor
        events=[(j*3000,'motor') for j in range(1,1201)]
        events += [(j*6000+skew,'output') for j in range(1,600)]
        steps=0;worst=0
        for relative,kind in sorted(events):
            tick=(start+relative)&0xffffffff
            if kind=='motor':
                steps+=1;motor(tick,10)
            else:
                raw=round(500+relative*10/(3000*1380))
                output(tick,raw)
            if estimate()[-1]:
                truth=500+steps*10/1380
                worst=max(worst,abs(absolute()/65536-truth))
        assert worst<0.6,(skew,origin,worst)
print('PASS causal constant-speed AS/MT orderings and device-clock wrap; no invented simultaneous sample')
