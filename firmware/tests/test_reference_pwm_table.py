"""Actual release ELF: original uint16 LUT admission and independent physical cap.

Usage: python test_reference_pwm_table.py RELEASE SP4_SLOT ORIGINAL_BODY OUT [--expect-old]
Explicit fresh sensor inputs and MMIO registers; no electrical/timing claim.
"""
import contextlib,hashlib,io,json,runpy,struct,sys
from pathlib import Path
from unicorn import UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3,UC_ARM_REG_SP,UC_ARM_REG_LR,UC_ARM_REG_PC

with contextlib.redirect_stdout(io.StringIO()):
    f=runpy.run_path(str(Path(__file__).with_name('test_reference_tx_completion.py')))
g=f['interrupt'].__globals__;m=g['m'];s=g['symbols']
old='--expect-old' in sys.argv
body=Path(sys.argv[3]).read_bytes();assert len(body)==4844
original=list(struct.unpack_from('<256H',body,4098));assert original[0]==0 and original[-1]==1025
assert all(a<=b for a,b in zip(original,original[1:]))

def put(name,value,off=0,n=4):m.mem_write(s.get(name,name)+off,(value&((1<<(8*n))-1)).to_bytes(n,'little'))
def get(name,off=0,n=4):return int.from_bytes(m.mem_read(s.get(name,name)+off,n),'little')
def call(name,*args):
    g['pause']=False
    m.ctl_flush_tb()
    for r,v in zip((UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3),args):m.reg_write(r,v&0xffffffff)
    m.reg_write(UC_ARM_REG_SP,0x20001000);m.reg_write(UC_ARM_REG_LR,0x08007ff1)
    m.emu_start(s[name]|1,0x08007ff0,count=100000)
    assert m.reg_read(UC_ARM_REG_PC)==0x08007ff0,name
    return m.reg_read(UC_ARM_REG_R0)
def fresh():
    g['ticks']=1000000;put('cycles',0);put('origin_counter',0)
    for name in ('motor','stock'):put(name,10);put(name,0,4);put(name,1000000,8);put(name,999900,12)
    for name in ('current_tick','voltage_tick','temperature_tick'):put(name,1000000)
    for name,value in (('current_valid',1),('voltage_valid',1),('temperature_samples',4)):put(name,value,n=1)
    put('current_native',0,n=2);put('servo_regs_arr',0,65,1)
def mirror_gate(cpu,access,address,size,value,user):
    if address==0x48000018:put(0x48000014,get(0x48000014)|value)
    elif address==0x48000028:put(0x48000014,get(0x48000014)&~value)
m.hook_add(UC_HOOK_MEM_WRITE,mirror_gate)
def duty(table,u):
    t=u*255;i=min(t//1023,254);t-=i*1023
    value=(table[i]*(1023-t)+table[i+1]*t+511)//1023
    return (value*1000+511)//1023

cases=[]
for label,table in [('original_f161',original),('uint16_linear',[(i*65535+127)//255 for i in range(256)]),('uint16_step',[0]+[65535]*255)]:
    m.mem_write(0x08006410+4098,struct.pack('<256H',*table));fresh()
    bound=call('board_bind',0x08006410,1)
    assert bound==(0 if old else 1),(label,bound)
    values=[call('board_pwm_value',0x08006410+4098,u) for u in range(1024)]
    assert values==[duty(table,u) for u in range(1024)]
    results=[]
    if not old:
        for cap,saved in ((300,1000),(1000,1000),(1000,20)):
            fresh();call('board_release',0,0)
            assert not get(0x48000014)&64,('release',label,cap,get(0x48000014))
            put('native_enabled',1,n=1)
            put('servo_regs_arr',cap,48,2);put('servo_regs_arr',saved,16,2)
            effective=min(cap,saved,970)
            charge=call('board_output',0,1023,0,0)
            assert charge==0,(label,cap,saved,charge,get(0x48000014),get('faults'))
            assert [g['regs'][a] for a in (0x40012c34,0x40012c3c)]==[970,970]
            for sign in (-1,1):
                fresh();raw=call('board_output',0,sign*1023,0,0)
                limited=raw if raw<0x80000000 else raw-0x100000000
                a,b=[g['regs'][a] for a in (0x40012c34,0x40012c3c)]
                assert not get('faults') and get(0x48000014)&64
                assert a<=effective and b<=effective and (not a or not b)
                assert a+b==duty(table,abs(limited))
                assert abs(limited)<=1023 and (not limited or (limited<0)==(sign<0))
                if abs(limited)<1023:assert duty(table,abs(limited)+1)>effective
                results.append(dict(cap=cap,saved=saved,nominal=sign*1023,limited=limited,physical=a+b))
    cases.append(dict(table=label,endpoint=table[-1],bound=bool(bound),cases=results))
for label,table in [('nonzero_origin',[1]+original[1:]),('nonmonotonic',original[:128]+[0]+original[129:])]:
    m.mem_write(0x08006410+4098,struct.pack('<256H',*table));fresh()
    assert call('board_bind',0x08006410,1)==0,label
    assert not get(0x48000014)&64,label
report=dict(elf_sha256=hashlib.sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),
    original_body_sha256=hashlib.sha256(body).hexdigest(),negative_control=old,cases=cases,
    scope='Actual final ARM bind, interpolation and physical output. Explicit sensor/MMIO inputs; no electrical qualification.')
Path(sys.argv[4]).write_text(json.dumps(report,indent=2)+'\n')
print('PASS actual ARM uint16 LUT admission, all nominal interpolation, physical caps/signs, malformed rejection')
