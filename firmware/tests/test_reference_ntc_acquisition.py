"""Real startup/ISR with delayed EOC; instruction counts are conservative bounds.

Usage: python test_reference_ntc_acquisition.py RELEASE SLOT OUT [--sample-code 7]
Each executed instruction is charged only one48MHz cycle. Actual instruction,
Flash/APB and interrupt costs can only increase the available conversion time.
No electrical settling or measured MCU latency is claimed.
"""
import argparse,contextlib,io,json,runpy,sys
from pathlib import Path
from unicorn import UC_HOOK_CODE
from unicorn.arm_const import *
p=argparse.ArgumentParser();p.add_argument('release',type=Path);p.add_argument('slot',type=Path)
p.add_argument('out',type=Path);p.add_argument('--sample-code',type=int,default=7);a=p.parse_args()
sys.argv=['test_reference_startup.py',str(a.release),str(a.slot),'--uid','564a574c30343107484b3735']
with contextlib.redirect_stdout(io.StringIO()):
    g=runpy.run_path(str(Path(__file__).with_name('test_reference_startup.py')))
m,s,regs=g['m'],g['sym'],g['regs']
assert regs[0x40012410]==0x1200|(a.sample_code<<3),hex(regs[0x40012410])
assert regs.get(0x4002102c,0)&256==0 and regs[0x40021034]&1 # IRC14M ADC
assert regs[0x40012c28]==1 and regs[0x40012c2c]==999 and regs[0x40012c30]==23
count=started=0;delay=None;raw=1060;conversion_end=None
def bitwrite(cpu,off,size,value,base):
    global started,conversion_end
    assert base+off==0x42248158 and value==1
    started=count;conversion_end=None;regs[0x40012400]=0
def executed(cpu,address,size,user):
    global count,conversion_end
    count+=1
    if started and delay is not None and conversion_end is None and count-started>=delay:
        regs[0x40012400]=2;regs[0x4001244c]=raw;conversion_end=count-started
m.mmio_map(0x42248000,4096,lambda *args:0,0x42248000,bitwrite,0x42248000)
m.hook_add(UC_HOOK_CODE,executed)
def put(name,value,n=4,offset=0):m.mem_write(s[name]+offset,int(value).to_bytes(n,'little'))
def get(name,n=4,offset=0):return int.from_bytes(m.mem_read(s[name]+offset,n),'little')
def sample(wait):
    global count,started,delay,conversion_end
    count=started=0;delay=wait;conversion_end=None
    put('adc_counter',0,2);put('older_temperature',1060,2);put('previous_temperature',1060,2)
    put('temperature_samples',2,1);put('servo_regs_arr',0,1,65)
    old=get('temperature_tick');before=get('temperature_observation')
    old_filter=get('temperature_filter',2) if 'temperature_filter' in s else None
    regs[0x40012400]=0
    m.reg_write(UC_ARM_REG_XPSR,0x01000000);m.reg_write(UC_ARM_REG_SP,0x20001000)
    m.reg_write(UC_ARM_REG_LR,0x08007ff1);m.ctl_flush_tb()
    m.emu_start(s['TIMER0_BRK_UP_TRG_COM_IRQHandler']|1,0x08007ff0,count=3000)
    assert m.reg_read(UC_ARM_REG_PC)==0x08007ff0
    if wait is None:
        assert get('temperature_tick')==old and get('temperature_observation')==before
        assert get('temperature_samples',1)==2
        if old_filter is not None:assert get('temperature_filter',2)==old_filter
        assert count-started>=1000,(count,started)
    else:
        assert get('temperature_tick')!=old
        assert get('servo_regs_arr',1,63)==32 and not get('servo_regs_arr',1,65)&4
        assert get('temperature_observation')==1060|(1060<<12)|(32<<24)
    return dict(eoc_delay_minimum_cycles=wait,total_instructions=count,
        post_trigger_instructions=count-started,eoc_published=conversion_end is not None)
# 18us at nominal14MHz, then1%slowerADC /1%fasterCPU (882minimumcycles).
cases=[sample(t) for t in (864,882,None)]
report=dict(elf_sha256=g['manifest']['artifacts']['sts3215-reference.elf']['sha256'],
    sampt1=hex(regs[0x40012410]),adc_source='IRC14M',pwm_hz=24000,adc_irq_hz=1000,
    ntc_hz=1000/256,cases=cases,scope=__doc__)
a.out.parent.mkdir(parents=True,exist_ok=True)
a.out.write_text(json.dumps(report,indent=2)+'\n');print('PASS NTC-only sample register, real IRQ delayed EOC at18us with margin, timeout does not publish')
