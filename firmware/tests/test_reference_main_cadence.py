"""Replay FD1 ordering through an untouched full ARM main loop, offline.

Usage: python test_reference_main_cadence.py RELEASE SP4_SLOT [--expect-old]
Reuses the existing reset/UART peripheral fixture. Acquisition fields and a
completed MT transaction are explicit inputs; no electrical timing is modeled.
"""
import contextlib,hashlib,io,json,runpy,struct,sys
from pathlib import Path
from unicorn import UC_HOOK_CODE,UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_PC,UC_ARM_REG_LR,UC_ARM_REG_R0,UC_ARM_REG_R1

with contextlib.redirect_stdout(io.StringIO()):
    fixture=runpy.run_path(str(Path(__file__).with_name('test_reference_tx_completion.py')))
g=fixture['interrupt'].__globals__;m=g['m'];s=g['symbols']
old='--expect-old' in sys.argv
manifest=json.loads((g['release']/'manifest.json').read_text())
for name in ('sts3215-reference.bin','sts3215-reference.elf'):
    assert hashlib.sha256((g['release']/name).read_bytes()).hexdigest()==manifest['artifacts'][name]['sha256']
assert s['_ebss']<=0x20000900

def put(name,value,offset=0,size=4):
    m.mem_write(s[name]+offset,int(value & ((1<<(size*8))-1)).to_bytes(size,'little'))

def get(name,offset=0,size=4):
    return int.from_bytes(m.mem_read(s[name]+offset,size),'little')

def fresh(cpu,address,size,user):
    now=(get('cycles')+((get('origin_counter')+g['ticks']-get('cycles'))&0xffffff))&0xffffffff
    for name in ('motor','stock'):
        put(name,10);put(name,0,4);put(name,now,8)
    for name in ('current_tick','voltage_tick','temperature_tick'):put(name,now)
    for name,value in (('current_valid',1),('voltage_valid',1),('temperature_samples',3)):
        put(name,value,size=1)
    put('current_native',0,size=2);put('servo_regs_arr',0,65,1)

h=m.hook_add(UC_HOOK_CODE,fresh,begin=s['clock_sample'],end=s['clock_sample'])
fresh(None,0,0,None)
payload=struct.pack('<4s12sIIiiiiIIIH',b'ARM1',g['uid'],1,1500000,
                    -20000000,20000000,-8192,12288,310,18000,18000,120)
assert g['request'](3,b'\xa4'+payload,6)[4]==0
command=bytearray(84)
struct.pack_into('<4s12sIIIHHHH',command,0,b'BC\1\0',g['uid'],1,1,60000,0xffff,0xffff,0,0)
assert g['request'](3,b'\xae'+command,126)[5:9]==b'SR\1\0'

# Stop AFTER the real watchdog feed, at the beginning of the next main iteration.
def boundary(cpu,access,address,size,value,user):
    if value==0xaaaa:g['pause']=True

m.hook_add(UC_HOOK_MEM_WRITE,boundary,begin=0x40003000,end=0x40003003)
g['pause']=False;m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=200000)
assert g['pause']
m.hook_del(h)
base_context=m.context_save();base_ram=bytes(m.mem_read(0x20000000,4096));base_regs=dict(g['regs'])
now=141007374

# Freeze only the existing fixture's clock. All application code stays intact.
def read(cpu,offset,size,base):
    if base+offset==0xe000e018:return (get('origin_counter')-now)&0xffffff
    return g['read'](cpu,offset,size,base)

m.mem_unmap(0xe000e000,4096)
m.mmio_map(0xe000e000,4096,read,0xe000e000,g['write'],0xe000e000)
checks=0
def inspected(cpu,address,size,user):
    global checks
    checks+=1
m.hook_add(UC_HOOK_CODE,inspected,begin=s['inspect'],end=s['inspect'])

def loops():
    context=m.context_save();pause=g['pause'];g['pause']=False
    m.reg_write(UC_ARM_REG_R0,0);m.reg_write(UC_ARM_REG_R1,0x20000900)
    m.reg_write(UC_ARM_REG_LR,0x08007ff1)
    m.emu_start(s['board_snapshot']|1,0x08007ff0,count=2000)
    assert m.reg_read(UC_ARM_REG_PC)==0x08007ff0
    value=int.from_bytes(m.mem_read(0x20000900,4),'little')
    m.context_restore(context);g['pause']=pause
    return value

def reset(*,pending=True,due=8,stale=False):
    global now,checks
    now=141007374;checks=0
    m.context_restore(base_context);m.mem_write(0x20000000,base_ram)
    g['regs'].clear();g['regs'].update(base_regs)
    put('cycles',now);put('profile_bound',1,size=1)
    put('next_tick',now+due);put('loop_tick',now-3592)
    # Retain the recorded old CORE frame below. The pending acquisition's
    # preceding publication/start is explicit and within the new unwrap bound.
    put('motor',44555);put('motor',34,4);put('motor',now-7000,8);put('motor',now-8000,12)
    put('stock',30000);put('stock',0,4);put('stock',now-5996,8)
    put('current_tick',now-1318);put('voltage_tick',now);put('temperature_tick',now)
    put('current_native',0,size=2);put('current_valid',1,size=1)
    put('voltage_valid',1,size=1);put('temperature_samples',3,size=1)
    put('servo_regs_arr',0,65,1);put('faults',0)
    # Frame layout is the actual lean_sensor_snapshot ABI (52 bytes).
    paired_layout=tuple(map(int,manifest['version'].split('.'))) >= (0,5,19)
    put('frame',now-3592);put('frame',now-18047,4)
    put('frame',now-5996,12 if paired_layout else 8)
    put('frame',44555,20 if paired_layout else 12)
    put('frame',30000,24 if paired_layout else 16)
    put('frame',34,28 if paired_layout else 20)
    put('source_bank',now-100,220);put('source_bank',now+60000,192)
    put('source_bank',1,226,1);put('source_bank',0,227,1)
    put('stock_pending',0,size=1);put('stock_due',now+6000);put('motor_due',now+3000)
    put('encoder_i2c_arr',0,size=1)
    g['regs'][0x40005400]=1;g['regs'][0x40005414]=0;g['regs'][0x40005418]=0
    if pending:
        # Both bytes already received; actual main must execute STOPPED/publication.
        put('phase',3,size=1);put('reg',4,size=1);put('high',0,size=1);put('low',0,size=1)
        put('started',now-1000)
    else:
        put('phase',0,size=1)
        put('motor',now-(18047 if stale else 100),8)

def iteration():
    global checks
    checks=0;before=loops();g['pause']=False
    m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=200000)
    assert g['pause'],'Real main did not reach its next watchdog feed'
    return dict(source_faults=get('source_bank',204),board_faults=get('faults'),
                stopped=get('source_bank',227,1),leased=get('source_bank',226,1),
                motor_count=get('motor'),motor_tick=get('motor',8),frame_motor_tick=get('frame',4),
                loops_advanced=loops()-before,inspections=checks)

reset();first=iteration()
assert first['motor_count']==44556 and first['motor_tick']==now,first
assert first['source_faults']==(2 if old else 0) and first['stopped']==int(old),first
assert first['loops_advanced']==0,first
now+=8;second=iteration()
if not old:
    assert not second['source_faults'] and not second['board_faults'] and not second['stopped'],second
    assert second['loops_advanced']==1 and second['frame_motor_tick']==now-8,second

# The same actual loop still refuses genuinely stale physical data when due.
reset(pending=False,due=0,stale=True);stale=iteration()
assert stale['source_faults']&2 and stale['stopped'] and not stale['leased'],stale
print(json.dumps(dict(elf_sha256=hashlib.sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),
    negative_control=old,fd1_now=141007374,old_frame_motor_age=18047,old_loop_age=3592,
    completion_iteration=first,due_iteration=second,true_stale=stale,
    scope='Actual unchanged Reset/ARM1/read-only AE/leased main; explicit pending MT completion and frozen time; no electrical timing'),indent=2))
