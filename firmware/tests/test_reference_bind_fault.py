"""An IRQ fault arriving after rebind health cannot be cleared by rebind.
The IRQ's latched fields are injected at the exact health-return instruction;
actual UART ARM/board_bind/source admission then finish without substitution.
"""
import contextlib,hashlib,io,json,runpy,struct,sys
from pathlib import Path
from unicorn import UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_LR
with contextlib.redirect_stdout(io.StringIO()):f=runpy.run_path(str(Path(__file__).with_name('test_reference_tx_completion.py')))
g=f['interrupt'].__globals__;m=g['m'];s=g['symbols'];old='--expect-old' in sys.argv
def put(name,v,off=0,n=4):m.mem_write(s[name]+off,(v&((1<<(8*n))-1)).to_bytes(n,'little'))
def get(name,off=0,n=4):return int.from_bytes(m.mem_read(s[name]+off,n),'little')
g['ticks']=1000000;put('cycles',0);put('origin_counter',0)
for name in ('motor','stock'):put(name,10);put(name,0,4);put(name,1000000,8);put(name,999900,12)
for name in ('current_tick','voltage_tick','temperature_tick'):put(name,1000000)
for name,value in (('current_valid',1),('voltage_valid',1),('temperature_samples',4),('bound',0),('profile_bound',1)):put(name,value,n=1)
put('servo_regs_arr',0,65,1);put('faults',0)
return_to=None;injected=False
def seam(cpu,address,size,u):
    global return_to,injected
    if address==s['health'] and not injected:return_to=cpu.reg_read(UC_ARM_REG_LR)&~1
    elif address==return_to:
        assert get('faults')==0
        put('faults',2);put('motor',0);put('motor',1,4);injected=True;return_to=None
m.hook_add(UC_HOOK_CODE,seam)
arm=struct.pack('<4s12sIIiiiiIIIH',b'ARM1',g['uid'],1,1500000,-20000000,20000000,-8192,12288,310,18000,18000,120)
reply=g['request'](3,b'\xa4'+arm,6)
assert injected
assert get('faults')==(0 if old else 2)
assert reply[4]==(0 if old else 0x40),(reply.hex(),get('faults'))
print(json.dumps(dict(elf_sha256=hashlib.sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),negative_control=old,reply=reply.hex(),faults=get('faults'),motor_count=get('motor'),injected_after_fresh_health=True),indent=2))
