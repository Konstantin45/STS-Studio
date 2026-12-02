"""Exhaust the real release NTC ISR arithmetic, without electrical simulation.

Usage: python test_reference_temperature.py RELEASE [--sanitize-dir BUILD]
The ADC readiness/result is supplied explicitly; the compiled IRQ, median,
lookup, clamp, threshold and native register publication execute unchanged.
"""
import argparse, hashlib, json, re, struct, subprocess
from pathlib import Path
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_XPSR

parser=argparse.ArgumentParser()
parser.add_argument('release',type=Path)
parser.add_argument('--sanitize-dir',type=Path)
parser.add_argument('--observation-only',action='store_true')
parser.add_argument('--filter-only',action='store_true')
args=parser.parse_args()
root=Path(__file__).resolve().parents[2]
image=(args.release/'sts3215-reference.bin').read_bytes()
manifest=json.loads((args.release/'manifest.json').read_text())
for name in ('sts3215-reference.bin','sts3215-reference.elf'):
    assert hashlib.sha256((args.release/name).read_bytes()).hexdigest()==manifest['artifacts'][name]['sha256']
symbols={}
for row in (args.release/'symbols.txt').read_text().splitlines():
    fields=row.split()
    if len(fields)>=3:symbols[fields[-1]]=int(fields[0],16)
m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
for address,size in ((0x08000000,32768),(0x20000000,4096),(0x48000000,4096)):
    m.mem_map(address,size)
m.mem_write(0x08000000,image)
m.mem_write(symbols['_sdata'],image[symbols['_sidata']-0x08000000:symbols['_sidata']-0x08000000+symbols['_edata']-symbols['_sdata']])
table=list(struct.unpack('<32H',m.mem_read(symbols['position_lut'],64)))
retained=(root/'firmware/src/main.c').read_text(encoding='utf-8')
retained=re.search(r'uint16_t position_lut\[32\] = \{(.*?)\};',retained,re.S)[1]
assert table==[int(v,16) for v in re.findall(r'0x[0-9A-Fa-f]+',retained)]
assert table[-1]==0 and all(a>b for a,b in zip(table,table[1:]))
regs={}
raw=0
def read(cpu,offset,size,base):return regs.get(base+offset,0)
def write(cpu,offset,size,value,base):
    address=base+offset
    regs[address]=value
    if address==0x42248158:
        regs[0x40012400]=2
        regs[0x4001244c]=raw
for base,size in ((0x40000000,0x30000),(0x42248000,4096),(0xe000e000,4096)):
    m.mmio_map(base,size,read,base,write,base)
def put(name,value,offset=0,size=1):m.mem_write(symbols[name]+offset,int(value).to_bytes(size,'little'))
def get(name,offset=0,size=1):return int.from_bytes(m.mem_read(symbols[name]+offset,size),'little')
put('i2c_ctrl_arr',5,0x24)
put('servo_regs_arr',70,13)
def expected(value):
    value=max(15,min(592,value>>2))
    index=next(i for i in range(31) if value>=table[i]) if value>=15 else 30
    if value==table[index]:return index*5
    index-=1
    return index*5+5*(table[index]-value)//(table[index]-table[index+1])
def sample(value,history=None,alarm=0):
    global raw
    raw=value
    if history is not None:
        put('older_temperature',history[0],size=2)
        put('previous_temperature',history[1],size=2)
        put('temperature_samples',2)
    put('adc_counter',0,size=2)
    put('servo_regs_arr',alarm,65)
    regs[0x40012400]=0
    m.reg_write(UC_ARM_REG_SP,0x20001000)
    m.reg_write(UC_ARM_REG_LR,0x08007ff1)
    m.emu_start(symbols['TIMER0_BRK_UP_TRG_COM_IRQHandler']|1,0x08007ff0,count=2000)
    assert m.reg_read(UC_ARM_REG_PC)==0x08007ff0
    return get('servo_regs_arr',63),get('servo_regs_arr',65)&4

if args.observation_only:
    cases=[]
    for value,history in ((1060,(1060,1060)),(4095,(1060,1060)),(4095,(1060,4095)),
                          (0,(1060,0)),(360,(360,360))):
        temperature,alarm=sample(value,history)
        median=sorted((*history,value))[1]
        word=median|(value<<12)|(temperature<<24)
        assert get('temperature_observation',size=4)==word
        m.reg_write(UC_ARM_REG_SP,0x20001000);m.reg_write(UC_ARM_REG_LR,0x08007ff1)
        m.reg_write(UC_ARM_REG_R0,0);m.reg_write(UC_ARM_REG_R1,0x20000a00)
        m.emu_start(symbols['board_snapshot']|1,0x08007ff0,count=2000)
        assert m.reg_read(UC_ARM_REG_PC)==0x08007ff0
        assert int.from_bytes(m.mem_read(0x20000a58,4),'little')==word
        assert int.from_bytes(m.mem_read(0x20000a4e,2),'little')&4==alarm
        cases.append(dict(raw=value,median=median,temperature=temperature,alarm=alarm,word=word))
    print(json.dumps(dict(elf_sha256=manifest['artifacts']['sts3215-reference.elf']['sha256'],
        cases=cases,scope='Actual ADC IRQ and board snapshot; supplied ADC input/EOC, no electrical timing'),indent=2))
    raise SystemExit

if args.filter_only:
    assert 'temperature_filter' in symbols
    codes={t:next(v for v in range(1,4095) if expected(v)==t) for t in (32,64,65,70,71,80,100,150)}
    baseline=codes[32]
    def fresh(value):
        # A completed NTC conversion every256ms, with no same-sample replay.
        regs[0xe000e018]=(regs.get(0xe000e018,0)-1536000)&0xffffff
        m.ctl_flush_tb()
        return sample(value,alarm=get('servo_regs_arr',65))
    def initialize(t):
        m.ctl_flush_tb();return sample(codes[t],(codes[t],codes[t]))
    report=[]
    for hot in (70,71,80,100,150):
        initialize(32);q=32*256;history=[baseline,baseline];trip=None
        for n in range(1,101):
            value=codes[hot];median=sorted((*history,value))[1];history=[history[-1],value]
            q=(7*q+expected(median)*256)//8
            t,alarm=fresh(value)
            assert get('temperature_filter',size=2)==q
            assert t==(q+128)//256 and bool(alarm)==(t>70),(hot,n,t,q,alarm)
            assert get('temperature_observation',size=4)==median|(value<<12)|(t<<24)
            if alarm:trip=n-1;break # First hot raw still has a cold median.
        expected_trip={70:None,71:33,80:13,100:7,150:3}[hot]
        assert trip==expected_trip,(hot,trip)
        report.append(dict(sustained_c=hot,hot_median_updates_to_trip=trip,q8=q))
    for hot in (80,100,150):
        initialize(32);peak=32
        for value in (codes[hot],codes[hot],baseline,baseline):
            t,alarm=fresh(value);peak=max(peak,t);assert not alarm
        report.append(dict(two_hot_raw_c=hot,peak_published_c=peak))
    for rail in (0,4095):
        initialize(32);assert not fresh(rail)[1];assert fresh(rail)[1]==4
    assert initialize(100)==(100,4) # Hot startup is not hidden by cold EMA state.
    initialize(80)
    for _ in range(100):assert fresh(codes[65])[1]==4
    assert get('servo_regs_arr',63)==65
    for _ in range(30):fresh(codes[64])
    assert get('servo_regs_arr',63)==64 and not get('servo_regs_arr',65)&4
    initialize(32)
    for _ in range(3):fresh(codes[150])
    held=get('temperature_filter',size=2)
    put('faults',0,size=4)
    m.reg_write(UC_ARM_REG_XPSR,0x01000000);m.reg_write(UC_ARM_REG_SP,0x20001000)
    m.reg_write(UC_ARM_REG_LR,0x08007ff1);m.reg_write(UC_ARM_REG_R0,0);m.reg_write(UC_ARM_REG_R1,0)
    release=next(k for k in symbols if k=='board_release' or k.startswith('board_release.constprop.'))
    m.ctl_flush_tb();m.emu_start(symbols[release]|1,0x08007ff0,count=2000)
    assert get('temperature_filter',size=2)==held,'STOP reset thermal history'
    print(json.dumps(dict(elf_sha256=manifest['artifacts']['sts3215-reference.elf']['sha256'],
        cases=report,scope='Actual IRQ Q8 EMA, median rails, hot startup, STOP continuity; supplied ADC inputs'),indent=2))
    raise SystemExit

outputs=[]
for value in range(4096):
    temperature,alarm=sample(value,(value,value))
    assert temperature==expected(value),(value,temperature,expected(value))
    assert bool(alarm)==(temperature>70 or value in (0,4095)),(value,temperature,alarm)
    # Retained hysteresis: exactly 65 C does not clear a prior 70 C limit fault.
    assert bool(sample(value,(value,value),4)[1])==(not(temperature+5<70) or value in (0,4095))
    outputs.append(temperature)
assert all(a>=b for a,b in zip(outputs,outputs[1:]))
for spike in (0,4095):
    assert sample(spike,(1060,1060))==(expected(1060),0)
    assert sample(spike)[1]==4

sanitized=False
if args.sanitize_dir:
    args.sanitize_dir.mkdir(parents=True,exist_ok=True)
    source=(root/'firmware/src/adc.c').read_text(encoding='utf-8')
    functions=source[source.index('uint32_t lut_bsearch(uint32_t value, uint16_t *lut, uint32_t max_idx)\n{'):]
    harness='#include <stdint.h>\n#include <assert.h>\nuint16_t position_lut[32]={'+','.join(map(str,table))+'};\n'+functions
    harness+='''
int main(void){uint8_t step=5;
 for(unsigned value=0;value<4096;++value){
  unsigned index=0;
  while(index<30 && position_lut[index+1]>value)++index;
  if(index<30 && position_lut[index+1]==value)++index;
  assert(lut_bsearch(value,position_lut,31)==index);
  unsigned bounded=value>592?592:value;
  unsigned want=index==30?150:5*index+5*(position_lut[index]-bounded)/(position_lut[index]-position_lut[index+1]);
  assert(adc_linearize_temp(&step,value)==want);
 }
 return 0;}
'''
    path=args.sanitize_dir/'temperature_arithmetic.c';path.write_text(harness)
    binary=args.sanitize_dir/'temperature_arithmetic'
    subprocess.run(['cc','-O1','-g','-fsanitize=undefined,address','-fno-sanitize-recover=all',str(path),'-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
    sanitized=True
print(json.dumps(dict(elf_sha256=manifest['artifacts']['sts3215-reference.elf']['sha256'],
    raw_inputs=4096,temperature_range=[min(outputs),max(outputs)],
    largest_adjacent_change=max(a-b for a,b in zip(outputs,outputs[1:])),
    above_70_raw=[i for i,t in enumerate(outputs) if t>70][-1],
    raw_32_range=[min(i for i,t in enumerate(outputs) if t==32),max(i for i,t in enumerate(outputs) if t==32)],
    original_table_exact=True,median_single_rail_rejected=True,median_two_rails_fault=True,
    asan_ubsan_original_functions=sanitized,
    scope='Actual full ARM IRQ, all raw inputs and hysteresis; supplied ADC values, no electrical timing'),indent=2))
