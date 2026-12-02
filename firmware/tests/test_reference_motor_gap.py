"""Actual full ARM main: discard an ambiguous MT epoch before any core step.

Usage: python test_reference_motor_gap.py RELEASE SP4_SLOT [--expect-old]
The UART/reset fixture models peripheral readiness. Pending two-byte MT data
and completion times are explicit inputs, not an electrical timing claim.
"""
import contextlib,hashlib,io,json,runpy,struct,sys
from pathlib import Path
from unicorn import UC_HOOK_CODE,UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_PC,UC_ARM_REG_LR,UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_PRIMASK

with contextlib.redirect_stdout(io.StringIO()):
    f=runpy.run_path(str(Path(__file__).with_name('test_reference_tx_completion.py')))
g=f['interrupt'].__globals__;m=g['m'];s=g['symbols'];old='--expect-old' in sys.argv

def put(name,value,offset=0,size=4):
    m.mem_write(s[name]+offset,int(value&((1<<(size*8))-1)).to_bytes(size,'little'))

def get(name,offset=0,size=4):
    return int.from_bytes(m.mem_read(s[name]+offset,size),'little')

def fresh(cpu,address,size,user):
    now=(get('cycles')+((get('origin_counter')+g['ticks']-get('cycles'))&0xffffff))&0xffffffff
    for name in ('motor','stock'):
        put(name,10);put(name,0,4);put(name,now,8);put(name,now,12)
    for name in ('current_tick','voltage_tick','temperature_tick'):put(name,now)
    for name,value in (('current_valid',1),('voltage_valid',1),('temperature_samples',3)):
        put(name,value,size=1)
    put('current_native',0,size=2);put('servo_regs_arr',0,65,1)

h=m.hook_add(UC_HOOK_CODE,fresh,begin=s['clock_sample'],end=s['clock_sample'])
fresh(None,0,0,None)
arm=struct.pack('<4s12sIIiiiiIIIH',b'ARM1',g['uid'],1,1500000,
                -20000000,20000000,-8192,12288,310,18000,18000,120)
assert g['request'](3,b'\xa4'+arm,6)[4]==0
command=bytearray(84)
struct.pack_into('<4s12sIIIHHHH',command,0,b'BC\1\0',g['uid'],1,1,60000,0xffff,0xffff,0,0)
assert g['request'](3,b'\xae'+command,126)[5:9]==b'SR\1\0'

def boundary(cpu,access,address,size,value,user):
    if value==0xaaaa:g['pause']=True

boundary_hook=m.hook_add(UC_HOOK_MEM_WRITE,boundary,begin=0x40003000,end=0x40003003)
g['pause']=False;m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=200000)
assert g['pause'];m.hook_del(h)
base_context=m.context_save();base_ram=bytes(m.mem_read(0x20000000,4096));base_regs=dict(g['regs'])
now=1000000

def read(cpu,offset,size,base):
    if base+offset==0xe000e018:return (get('origin_counter')-now)&0xffffff
    return g['read'](cpu,offset,size,base)

m.mem_unmap(0xe000e000,4096)
m.mmio_map(0xe000e000,4096,read,0xe000e000,g['write'],0xe000e000)

def loops():
    context=m.context_save();pause=g['pause'];g['pause']=False
    m.reg_write(UC_ARM_REG_R0,0);m.reg_write(UC_ARM_REG_R1,0x20000900)
    m.reg_write(UC_ARM_REG_LR,0x08007ff1)
    m.emu_start(s['board_snapshot']|1,0x08007ff0,count=2000)
    assert m.reg_read(UC_ARM_REG_PC)==0x08007ff0
    value=int.from_bytes(m.mem_read(0x20000900,4),'little')
    m.context_restore(context);g['pause']=pause
    return value

def pending(angle):
    put('stock_pending',0,size=1);put('stock_due',now+6000);put('motor_due',now+3000)
    put('encoder_i2c_arr',0,size=1)
    g['regs'][0x40005400]=1;g['regs'][0x40005414]=0;g['regs'][0x40005418]=0
    put('phase',3,size=1);put('reg',4,size=1)
    put('high',angle>>6,size=1);put('low',(angle<<2)&255,size=1);put('started',now-100)

def reset(origin,window,active=True):
    global now
    now=origin;m.context_restore(base_context);m.mem_write(0x20000000,base_ram)
    g['regs'].clear();g['regs'].update(base_regs)
    put('cycles',now);put('profile_bound',1,size=1);put('next_tick',now);put('loop_tick',now-3600)
    put('motor',107);put('motor',0,4);put('motor',now-window+5999,8);put('motor',now-window,12)
    put('total_motor',400);put('previous_motor',400,size=2)
    put('stock',300);put('stock',now-200,8)
    for name in ('current_tick','voltage_tick','temperature_tick'):put(name,now-100)
    put('frame',now-3600);put('frame',now-3001,4);put('frame',now-200,12)
    put('frame',107,20);put('frame',300,24)
    put('source_bank',now-100,220);put('source_bank',now+60000,192)
    put('source_bank',int(active),226,1);put('source_bank',0,227,1)
    if not active:put('source_bank',0,224,1)
    put('faults',0);pending(5000)
    if active:
        m.mem_write(0x48000014,(64).to_bytes(4,'little'))
        g['regs'][0x40012c34]=50;g['regs'][0x40012c3c]=0

def iteration():
    before=loops();g['pause']=False
    if 'encoder_acquisition_irq' in s:
        # Current firmware's timer owns acquisition; run its non-ADC slot
        # before foreground control, exactly as a pending IRQ would preempt it.
        put('adc_counter',1,size=2)
        context=m.context_save();g['irq_active']=True
        m.reg_write(UC_ARM_REG_LR,0x08007ff1)
        m.emu_start(s['TIMER0_BRK_UP_TRG_COM_IRQHandler']|1,0x08007ff0,count=20000)
        assert m.reg_read(UC_ARM_REG_PC)==0x08007ff0
        m.context_restore(context);g['irq_active']=False
    m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=200000)
    assert g['pause']
    return dict(board_faults=get('faults'),source_faults=get('source_bank',204),
                stopped=get('source_bank',227,1),leased=get('source_bank',226,1),
                count=get('motor'),tick=get('motor',8),total=get('total_motor'),
                loops=loops()-before,primask=m.reg_read(UC_ARM_REG_PRIMASK))

cases=[]
for origin in (1000000,0x1000):
    for window in (8999,9000,9001):
        reset(origin,window);result=iteration()
        if window<=9000 or old:
            assert result['count']==108 and result['total']==5000 and result['tick']==now,result
            assert result['loops']==1 and not result['board_faults'],result
        else:
            assert result['count']==0 and result['total']==400 and result['tick']==(now-window+5999)&0xffffffff,result
            assert result['board_faults']&2 and result['source_faults']&2 and result['stopped'] and not result['leased'],result
            assert result['loops']==0 and result['primask']==0,result
            assert m.mem_read(0x48000028,4)==(64).to_bytes(4,'little')
            assert g['regs'][0x40012c34]==0 and g['regs'][0x40012c3c]==0
        cases.append(dict(origin=origin,window=window,**result))

if not old:
    # Idle gaps also discard the epoch. A fresh acquisition cannot clear fault.
    reset(1000000,9001,active=False);idle=iteration()
    assert idle['board_faults']&2 and idle['count']==0 and idle['loops']==0,idle
    now+=3600;pending(23);put('stock',now,8)
    for name in ('current_tick','voltage_tick','temperature_tick'):put(name,now)
    seeded=iteration()
    assert seeded['count']==1 and seeded['total']==23 and seeded['tick']==now,seeded
    assert seeded['board_faults']&2 and seeded['loops']==0,seeded
    # Explicit ARM invokes the real released board_bind/AS realignment path.
    m.hook_del(boundary_hook);m.mem_write(0x48000014,b'\0'*4)
    m.mem_unmap(0xe000e000,4096)
    m.mmio_map(0xe000e000,4096,g['read'],0xe000e000,g['write'],0xe000e000)
    g['ticks']=now-get('origin_counter')
    put('phase',0,size=1);put('stock_due',now+10000);put('motor_due',now+10000)
    assert g['request'](3,b'\xa4'+arm,6)[4]==0
    assert get('faults')==0 and get('source_bank',224,1)==1 and get('source_bank',226,1)==0
    assert get('total_motor')==23 and get('motor')==1
else:idle=seeded=None

print(json.dumps(dict(elf_sha256=hashlib.sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),
    negative_control=old,cases=cases,idle=idle,reseed=seeded,explicit_rearm=not old,
    scope='Actual reset/UART ARM/AE/main/board release/bind; explicit acquisition completion; no physical speed certification'),indent=2))
