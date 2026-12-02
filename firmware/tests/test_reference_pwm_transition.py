"""Compare real legacy/current PWM MMIO and zero-effort enable transition.

Usage: python test_reference_pwm_transition.py OLD_RELEASE NEW_RELEASE SP4_SLOT OUT
No serial access, automatic peripheral timing or H-bridge electrical simulation.
"""
import hashlib,json,struct,subprocess,sys
from pathlib import Path
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_MEM_WRITE,UC_HOOK_MEM_INVALID
from unicorn.arm_const import *
old,new,slot_path,out=map(Path,sys.argv[1:])
def image(directory,name):
    blob=(directory/name).read_bytes();m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
    for a,n in ((0x08000000,0x200000),(0x20000000,0x40000),(0x48000000,4096),(0x40000000,0x30000),(0xe000e000,4096)):m.mem_map(a,n)
    off=struct.unpack_from('<I',blob,28)[0];size,num=struct.unpack_from('<HH',blob,42)
    for i in range(num):
        typ,o,a,_,f,n,_,_=struct.unpack_from('<8I',blob,off+i*size)
        if typ==1 and n:m.mem_write(a,blob[o:o+f]+bytes(n-f))
    s={}
    for row in subprocess.check_output(['arm-none-eabi-nm',str(directory/name)],text=True).splitlines():
        q=row.split()
        if len(q)==3:s[q[2]]=int(q[0],16)
    def w(a,v,n=4):m.mem_write(s.get(a,a),int(v&((1<<(8*n))-1)).to_bytes(n,'little'))
    def call(name,*args):
        m.ctl_flush_tb()
        m.reg_write(UC_ARM_REG_XPSR,0x01000000)
        for r,v in zip((UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3),args):m.reg_write(r,v&0xffffffff)
        m.reg_write(UC_ARM_REG_SP,0x20001000);m.reg_write(UC_ARM_REG_LR,0x081ff001)
        m.emu_start(s[name]|1,0x081ff000,count=100000)
        assert m.reg_read(UC_ARM_REG_PC)==0x081ff000,(name,hex(m.reg_read(UC_ARM_REG_PC)))
        return m.reg_read(UC_ARM_REG_R0)
    trace=[]
    def store(cpu,access,address,size,value,user):
        if address in (0x48000018,0x48000028,0x40012c34,0x40012c3c,0x40012c14):
            trace.append([hex(address),size,value])
        if address==0x48000018:w(0x48000014,int.from_bytes(m.mem_read(0x48000014,4),'little')|value)
        if address==0x48000028:w(0x48000014,int.from_bytes(m.mem_read(0x48000014,4),'little')&~value)
    m.hook_add(UC_HOOK_MEM_WRITE,store)
    def invalid(cpu,access,address,size,value,user):
        raise RuntimeError(('unmapped',hex(cpu.reg_read(UC_ARM_REG_PC)),hex(address),size))
    m.hook_add(UC_HOOK_MEM_INVALID,invalid)
    return m,s,w,call,trace,hashlib.sha256(blob).hexdigest()
for directory,prefix in ((old,'sts3215-f6p6'),(new,'sts3215-reference')):
    manifest=json.loads((directory/'manifest.json').read_text())
    assert hashlib.sha256((directory/(prefix+'.bin')).read_bytes()).hexdigest()==manifest['artifacts'][prefix+'.bin']['sha256']
report={'scope':'Actual installed matching ELF calls and MMIO write order. No automatic timer/ADC behavior or H-bridge/electrical simulation.'}
m,s,w,call,t,sha=image(old,'sts3215-f6p6.elf')
w(s['servo_regs_arr']+18,0x0d,1);w(s['servo_regs_arr']+40,1,1)
ctrl=s['timer_ctrl_arr'];w(ctrl+4,1000,2);w(ctrl+6,0,1);w(ctrl+7,0,1);w(ctrl+8,0,1)
cases=[]
for label,duty,torque in [('enable68',68,1),('same68',68,1),('reverse68',-68,1),('release',0,0),('reenable0',0,1),('then68',68,1)]:
    w(s['servo_regs_arr']+40,torque,1);t.clear();call('pwm_apply_output',ctrl,duty,torque,0)
    cases.append({'case':label,'writes':list(t)})
report['legacy_0410']={'elf_sha256':sha,'cases':cases}
m,s,w,call,t,sha=image(new,'sts3215-reference.elf')
slot=slot_path.read_bytes();m.mem_write(0x08006400,slot)
now=1000000
for name in ('cycles','current_tick','voltage_tick','temperature_tick'):w(name,now)
w('origin_counter',0);w(0xe000e018,-now)
for name in ('current_valid','voltage_valid'):w(name,1,1)
w('temperature_samples',3,1)
for name in ('stock','motor'):m.mem_write(s[name],struct.pack('<4I',1,0,now,0))
m.mem_write(s['servo_regs_arr'],slot[5048:5088]);m.mem_write(s['servo_regs_arr']+78,slot[5088:5097])
w(s['servo_regs_arr']+65,0,1);w(s['servo_regs_arr']+18,0x0d,1);w(s['servo_regs_arr']+48,120,2)
assert call('board_bind',0x08006410,1)==1
cases=[]
for label,nominal,enabled in [('enable70',70,1),('same70',70,1),('reverse70',-70,1),('release',0,0),('reenable0',0,1),('then70',70,1)]:
    w('native_enabled',enabled,1);w(s['servo_regs_arr']+40,enabled,1);t.clear()
    if enabled:result=call('board_output',0,nominal,0,0)
    else:result=call('board_release',0,0)
    writes=list(t)
    w(0x4002200c,1) # Actual timer IRQ publishes PWM; explicitly skip unrelated ADC.
    call('TIMER0_BRK_UP_TRG_COM_IRQHandler')
    w(0x4002200c,0)
    physical=struct.unpack('<h',m.mem_read(s['applied_pwm'],2))[0]
    cases.append({'case':label,'returned':result,'writes':writes,'published_pwm':physical})
report['reference']={'elf_sha256':sha,'cases':cases}
assert any(x[0]=='0x40012c14' for x in report['legacy_0410']['cases'][0]['writes'])
charge=[['0x40012c3c',4,970],['0x40012c34',4,970],['0x40012c14',4,1],['0x48000018',4,64]]
for i in (0,4):
    assert cases[i]['writes']==charge,cases[i]
    assert cases[i]['returned']==cases[i]['published_pwm']==0,cases[i]
for i in (1,2,5):
    assert not any(x[0]=='0x40012c14' for x in cases[i]['writes']),cases[i]
assert [c['published_pwm'] for c in cases]==[0,68,-68,0,0,68],cases
# A pending fault or stale current must never enter the charge branch.
call('board_release',0,0);w('native_enabled',1,1);w('faults',4);t.clear()
assert call('board_output',0,70,0,0)==0
assert not any(x[0] in ('0x48000018','0x40012c14') for x in t)
w('faults',0);w('native_enabled',1,1);w('current_tick',now-18001);t.clear()
assert call('board_output',0,70,0,0)==0
assert not any(x[0] in ('0x48000018','0x40012c14') for x in t)
report['fault_before_enable']='gate remains off; no symmetric charge or UG'
out.write_text(json.dumps(report,indent=2)+'\n');print('PASS exact ARM legacy/current enable, repeated duty, reversal, release, zero command, truthful PWM and failed-current gate')
