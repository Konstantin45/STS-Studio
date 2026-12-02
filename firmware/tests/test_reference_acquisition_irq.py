"""Actual full-image IRQ acquisition with explicit 400 kHz events and STOP tail.
No foreground service runs during the observation window. Instruction counts
are exact executed ARM counts, not measured hardware cycles.
"""
import collections,contextlib,hashlib,heapq,io,json,runpy,sys
from pathlib import Path
from unicorn import UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_PC,UC_ARM_REG_LR,UC_ARM_REG_SP,UC_ARM_REG_PRIMASK
with contextlib.redirect_stdout(io.StringIO()):
    f=runpy.run_path(str(Path(__file__).with_name('test_reference_tx_completion.py')))
g=f['interrupt'].__globals__;m=g['m'];s=g['symbols'];r=g['regs']
def put(name,v,off=0,n=4):m.mem_write(s[name]+off,(v&((1<<(8*n))-1)).to_bytes(n,'little'))
def get(name,off=0,n=4):return int.from_bytes(m.mem_read(s[name]+off,n),'little')
old='--expect-old' in sys.argv
now=1000000;events=[];serial=0;data=[];read_address=False;last_read=0;inst=0;masked=0;maxmasked=0;active='';counts=collections.defaultdict(list);adc=[];publ=[]
adc_ready=True
read0=g['read'];write0=g['write']
def later(dt,kind,value=0):
    global serial
    serial+=1;heapq.heappush(events,(now+dt,serial,kind,value))
def read(cpu,offset,size,base):
    global last_read
    a=base+offset
    if a==0xe000e018:return (-now)&0xffffff
    if a==0x40005410 and data:return data.pop(0)
    if a==0x40005418 and last_read==0x40005414 and r.get(0x40005414,0)&2:
        r[0x40005414]&=~2
        if read_address:
            length=m.mem_read(s['encoder_i2c_arr']+3,1)[0]
            later(135*length,'rx',length)
    if a==0x40012400:return 2 if adc_ready else 0
    if a==0x4001244c:
        ch=r.get(0x40012434,3)
        return 1060 if ch==1 else 2400 if ch==4 else 0
    last_read=a
    return read0(cpu,offset,size,base)
def write(cpu,offset,size,v,base):
    global read_address,last_read
    a=base+offset;previous=r.get(a,0);write0(cpu,offset,size,v,base)
    if a==0x40005400:
        if v&0x8000:
            r[0x40005404]=0;r[0x40005414]=r[0x40005418]=0
        if v&0x100 and not previous&0x100:
            r[a]=v&~0x100;r[0x40005418]=2;later(6,'flag',1)
        if v&0x200 and not previous&0x200:
            # Single-byte STOP is commanded before RXNE; two-byte after BTF.
            if m.mem_read(s['encoder_i2c_arr']+3,1)[0]==2:later(12,'stop')
    if a==0x40005410:
        state=m.mem_read(s['encoder_i2c_arr'],1)[0]
        r[0x40005414]=0
        if state in (1,2):read_address=bool(v&1);later(135,'flag',2)
        else:later(135,'flag',4)
    if a==0x42248158 and v:adc.append((now,r.get(0x40012434)))
    last_read=0
m.mmio_map(0x42248000,4096,read,0x42248000,write,0x42248000)
m.mem_unmap(0x40000000,0x30000);m.mmio_map(0x40000000,0x30000,read,0x40000000,write,0x40000000)
m.mem_unmap(0xe000e000,4096);m.mmio_map(0xe000e000,4096,read,0xe000e000,write,0xe000e000)
def executed(cpu,address,size,u):
    global inst,masked,maxmasked
    inst+=1
    if cpu.reg_read(UC_ARM_REG_PRIMASK):masked+=1;maxmasked=max(maxmasked,masked)
    else:masked=0
m.hook_add(UC_HOOK_CODE,executed)
def call(address,kind):
    global inst,active,masked
    context=m.context_save();g['irq_active']=True;active=kind;inst=0;masked=0
    m.reg_write(UC_ARM_REG_SP,m.reg_read(UC_ARM_REG_SP)-32)
    m.reg_write(UC_ARM_REG_LR,0x08007ff1);m.emu_start(address|1,0x08007ff0,count=200000)
    assert m.reg_read(UC_ARM_REG_PC)==0x08007ff0
    counts[kind].append(inst);m.context_restore(context);g['irq_active']=False
for name in ('motor','stock'):m.mem_write(s[name],bytes(16))
for name in ('cycles','origin_counter','total_motor','total_output','stock_due','motor_due'):put(name,0)
for name in ('phase','stock_pending','valid_output'):put(name,0,n=1)
put('adc_counter',0,n=2);m.mem_write(s['encoder_i2c_arr'],bytes(8));r[0x40005400]=1;r[0x40005404]=0;r[0x40005414]=r[0x40005418]=0
# Start on an exact 125us tick. The retained board runs ADC on every eighth.
period=6000 if old else 750;end=now+120000
later(0,'timer');before=(0,0)
while events and events[0][0]<end:
    now,_,kind,value=heapq.heappop(events)
    if kind=='timer':
        call(s['TIMER0_BRK_UP_TRG_COM_IRQHandler'],'timer');later(period,'timer')
    elif kind=='stop':r[0x40005400]&=~0x200;r[0x40005418]=0
    else:
        if kind=='flag':r[0x40005414]=value
        else:
            data[:]=[2,188] if value==2 else [100 if m.mem_read(s['encoder_i2c_arr']+5,1)[0]==3 else 0]
            r[0x40005414]=4 if value==2 else 64
            if value==1:later(12,'stop')
        if r.get(0x40005404,0)&0x200:call(s['I2C0_ER_IRQHandler'],'i2c')
    pair=(get('motor'),get('stock'))
    if pair!=before:publ.append((now,*pair,get('motor',8),get('stock',8)));before=pair
assert not get('motor',4) and not get('stock',4),(get('motor',4),get('stock',4))
assert get('motor')==0 if old else get('motor')==40, (get('motor'),get('stock'),get('phase',n=1),get('encoder_i2c_arr',n=1),publ[-8:])
assert get('stock')==0 if old else get('stock')>=19
assert len(adc)==20 and [v for _,v in adc]==[1 if i%256==0 else 4 if i%8==0 else 3 for i in range(20)]
adc_ready=False;put('adc_counter',0,n=2)
prior=(get('temperature_tick'),get('temperature_filter',n=2),get('temperature_samples',n=1))
call(s['TIMER0_BRK_UP_TRG_COM_IRQHandler'],'adc_missing_eoc')
assert prior==(get('temperature_tick'),get('temperature_filter',n=2),get('temperature_samples',n=1))
adc_ready=True
from unicorn.arm_const import UC_ARM_REG_R0
m.reg_write(UC_ARM_REG_R0,0x20000c00);call(s['lean_sensor_snapshot'],'snapshot')
result=dict(elf_sha256=hashlib.sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),negative_control=old,
    motor_count=get('motor'),output_count=get('stock'),duration_ms=20,irq={k:dict(calls=len(v),total_instructions=sum(v),max_instructions=max(v),mean_instructions=sum(v)/len(v)) for k,v in counts.items()},
    max_continuous_masked_instructions=maxmasked,adc_conversions=20,adc_channels=[v for _,v in adc[:20]],missing_eoc_did_not_publish=True,
    publication=publ,scope='Actual full ARM reset/UART and IRQ13/23; foreground paused20ms; explicit400k bus events and2us STOPclear. Exact instruction counts, not hardware cycles or latency qualification.')
print(json.dumps(result,indent=2))
