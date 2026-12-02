"""Compare actual full ARM ELF IRQ spans and frozen banks; never device timing.

Usage: python test_irq_spans.py BASELINE CANDIDATE SP4_SLOT OUTPUT_JSON
The exact released profile is initialized against deterministic fresh physical
inputs. Clock values do not advance with instructions; counts are not MCU cycles.
"""
import sys,struct,json,subprocess
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
if sys.argv[1]!='--measure':
    baseline,candidate,slot,output=map(Path,sys.argv[1:])
    results={label:json.loads(subprocess.check_output(
        [sys.executable,__file__,'--measure',str(directory),str(slot)],text=True))
        for label,directory in (('baseline',baseline),('candidate',candidate))}
    before,after=results.values()
    for name in ('snapshot_members','AF1','AF2','AF3','AF4'):
        assert before[name]==after[name],name
    for name,row in after.items():
        if isinstance(row,dict) and 'max_masked' in row:
            assert row['max_masked']<=256,(name,row)
    assert before['AE3']['max_masked']>480,'Negative control lacks long masked capture'
    assert before['sb_check_healthy']['max_masked']>480,'Negative control lacks masked memset'
    assert after['output_fault_injected_unmasked']
    assert after['output_fault']['result']==0 and after['output_fault_gate']==0
    assert not before['output_fault_injected_unmasked']
    Path(output).write_text(json.dumps(results,indent=2)+'\n')
    print('PASS actual ARM snapshots/AF bytes, warm AE, bounded IRQ spans and fault during PWM math')
    print(json.dumps({name:[before[name]['max_masked'],after[name]['max_masked']]
          for name in ('sb_check_healthy','AE1','AE3','output_cap20','board_micros')},indent=2))
    sys.exit()
from research.servoproject_sts.timing_core import ArmImage
from unicorn import UC_HOOK_CODE
from unicorn.arm_const import *
base=Path(sys.argv[2]);slot=Path(sys.argv[3]).read_bytes()
name='sts3215-reference.elf' if (base/'sts3215-reference.elf').exists() else 'boot-probe.elf'
x=ArmImage(base,name);m=x.uc;s=x.symbols
for a,n in ((0x48000000,4096),(0xe000e000,4096),(0x40000000,0x30000)):m.mem_map(a,n)
m.mem_write(0x08006400,slot)
def w(a,v):m.mem_write(s.get(a,a) if isinstance(a,str) else a,struct.pack('<I',v&0xffffffff))
def b(a,v):m.mem_write(s[a],bytes([v]))
now=1000000
for name in ('cycles','current_tick','voltage_tick','temperature_tick'):w(name,now)
w('origin_counter',0);w(0xe000e018,(-now)&0xffffff)
for name in ('current_valid','voltage_valid'):b(name,1)
b('temperature_samples',3)
for name in ('stock','motor'):m.mem_write(s[name],struct.pack('<4I',1,0,now,0))
m.mem_write(s['servo_regs_arr'],slot[5048:5088]);m.mem_write(s['servo_regs_arr']+78,slot[5088:5097])
m.mem_write(s['servo_regs_arr']+65,b'\0')
count=span=maximum=masked=0;spmin=0x20001000;segments=[];start=0
inject_pwm=False;injected_pwm=False

def hook(cpu,a,z,u):
 global count,span,maximum,masked,spmin,start,inject_pwm,injected_pwm
 if inject_pwm and a==s['board_pwm_value']:
  inject_pwm=False
  if not cpu.reg_read(UC_ARM_REG_PRIMASK):
   w('faults',256)  # ADC/deadline IRQ latches physical off while math runs.
   w(0x48000018,0);w(0x40012c34,0);w(0x40012c3c,0)
   injected_pwm=True
 count+=1;spmin=min(spmin,cpu.reg_read(UC_ARM_REG_SP))
 if cpu.reg_read(UC_ARM_REG_PRIMASK):
  if not span:start=a
  span+=1;masked+=1;maximum=max(maximum,span)
 elif span:
  segments.append((span,hex(start),hex(a)));span=0
m.hook_add(UC_HOOK_CODE,hook)
def call(name,*args):
 global count,span,maximum,masked,spmin,segments
 count=span=maximum=masked=0;spmin=0x20001000;segments=[]
 for reg,v in zip((UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3),args):m.reg_write(reg,v)
 stack=0x20001000-8*max(0,len(args)-4)
 if len(args)>4:m.mem_write(stack,struct.pack('<'+'I'*(len(args)-4),*args[4:]))
 m.reg_write(UC_ARM_REG_SP,stack);m.reg_write(UC_ARM_REG_LR,0x081ff001)
 m.emu_start(s[name]|1,0x081ff000,count=4000000)
 assert m.reg_read(UC_ARM_REG_PC)==0x081ff000,(name,hex(m.reg_read(UC_ARM_REG_PC)))
 assert not m.reg_read(UC_ARM_REG_PRIMASK)
 return dict(result=m.reg_read(UC_ARM_REG_R0),instructions=count,masked=masked,max_masked=maximum,min_sp=hex(spmin),spans=sorted(segments,reverse=True)[:4])
report={'elf':x.elf_sha256}
report['bind']=call('board_bind',0x08006410,1);assert report['bind']['result']==1,report
bank=bytearray(232);struct.pack_into('<12s4I',bank,0,bytes(range(12)),1,6000000,3600,600000)
struct.pack_into('<4i3IH2x',bank,28,-1000000,1000000,-1000000,1000000,4095,18000,18000,1000)
struct.pack_into('<II',bank,60,s['ops.0'],0);struct.pack_into('<I',bank,220,now);bank[224]=1
m.mem_write(s['source_bank'],bytes(bank))
report['sb_check_healthy']=call('sb_check',s['source_bank']) if 'sb_check' in s else call('check',s['source_bank'],1);assert report['sb_check_healthy']['result']==1
report['physical_healthy']=call('physical',s['source_bank'],0x20010000)
report['snapshot_members']=bytes(m.mem_read(0x20010000,85)).hex()
report['capture_initial']=call('board_capture_bank',0,0x20010000,0x20010100,0)
report['capture_cycle']=call('board_capture_bank',0,0x20010000,0x20010100,1)
fun=next(k for k in s if '_FUN' in k and 'createThread' in k);callable_name=next(k for k in s if 'callable' in k)
report['core_released']=call(fun,s[callable_name])
m.mem_write(s['router'],struct.pack('<6I',s['source_bank'],0,s['parser'],0,0,0))
w(s['parser']+360,now)
q=bytearray(84);struct.pack_into('<4s12sIIIHHHH',q,0,b'BC\1\0',bytes(range(12)),1,1,60000,0xffff,0xffff,1,0)
m.mem_write(0x20011000,bytes(q))
for sequence in range(1,5):
 struct.pack_into('<I',q,16,sequence);m.mem_write(0x20011000,bytes(q))
 report['AE'+str(sequence)]=call('write_bank',s['router'],0xae,0x20011000,84,1)
 assert report['AE'+str(sequence)]['result']==1,report
 report['AF'+str(sequence)]=bytes(m.mem_read(s['source_bank']+68,120)).hex()
 now+=3600
 for n in ('cycles','current_tick','voltage_tick','temperature_tick'):w(n,now)
 w(0xe000e018,(-now)&0xffffff)
 for n in ('stock','motor'):w(s[n]+8,now)
 w(s['frame'],now);w(s['frame']+4,now);w(s['frame']+8,now)
 w('loop_tick',now);w(s['parser']+360,now)
 report['enabled_step'+str(sequence)]=call(fun,s[callable_name])
# Tight cap exercises all monotone table-search iterations before the gate write.
for cap in (20,1000):
 m.mem_write(s['source_bank']+56,struct.pack('<H',cap))
 report['output_cap'+str(cap)]=call('board_output',0,1023,0,0)
report['board_micros']=call('board_micros',0)
inject_pwm=True;w(0x48000018,0)
report['output_fault']=call('board_output',0,1023,0,0)
report['output_fault_injected_unmasked']=injected_pwm
report['output_fault_gate']=int.from_bytes(m.mem_read(0x48000018,4),'little')
print(json.dumps(report,indent=2))

