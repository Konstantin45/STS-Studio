"""Actual main: MT IRQ completion between bus poll and AS consumer.

Usage: python test_reference_motor_owner.py RELEASE SP4_SLOT [--expect-old]
Peripheral events/readiness are modeled; no hardware timing claim.
"""
import contextlib,hashlib,io,json,runpy,sys
from pathlib import Path
from unicorn import UC_HOOK_CODE,UC_HOOK_MEM_READ,UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_PC,UC_ARM_REG_LR,UC_ARM_REG_PRIMASK

with contextlib.redirect_stdout(io.StringIO()):
    f=runpy.run_path(str(Path(__file__).with_name('test_reference_tx_completion.py')))
g=f['interrupt'].__globals__;m=g['m'];s=g['symbols'];old='--expect-old' in sys.argv

def put(name,value,offset=0,size=4):
    m.mem_write(s[name]+offset,(value&((1<<(8*size))-1)).to_bytes(size,'little'))

def get(name,offset=0,size=4):
    return int.from_bytes(m.mem_read(s[name]+offset,size),'little')

def boundary(cpu,access,address,size,value,user):
    if value==0xaaaa:g['pause']=True

m.hook_add(UC_HOOK_MEM_WRITE,boundary,begin=0x40003000,end=0x40003003)
g['pause']=False;m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=200000)
assert g['pause']
context=m.context_save();ram=bytes(m.mem_read(0x20000000,4096));regs=dict(g['regs'])
irq=int.from_bytes(m.mem_read(0x08000000+(16+23)*4,4),'little')
assert irq==s['I2C0_ER_IRQHandler']|1
armed=False;reads=0;loaded_at=None;seam=False

def shared_state_read(cpu,access,address,size,value,user):
    global reads,loaded_at
    if armed:
        reads+=1
        # service() reads state, then motor_step captures its return state.
        if reads==2:loaded_at=cpu.reg_read(UC_ARM_REG_PC)

def after_load(cpu,address,size,user):
    global seam,armed
    if armed and loaded_at is not None and address!=loaded_at:
        armed=False;seam=True;cpu.emu_stop()

m.hook_add(UC_HOOK_MEM_READ,shared_state_read,begin=s['encoder_i2c_arr'],end=s['encoder_i2c_arr'])
m.hook_add(UC_HOOK_CODE,after_load)
cases=[]
for register in (3,4):
    for error in (False,True):
        m.context_restore(context);m.mem_write(0x20000000,ram)
        g['regs'].clear();g['regs'].update(regs);g['ticks']=1000000
        put('cycles',0);put('origin_counter',0)
        put('bound',0,size=1);put('profile_bound',1,size=1)
        put('stock_pending',0,size=1);put('stock_due',1020000);put('motor_due',1020000)
        put('phase',2,size=1);put('reg',register,size=1);put('started',999900)
        put('motor',5);put('motor',0,4);put('motor',999700,8);put('motor',999500,12)
        put('stock',7);put('stock',999800,8);put('previous_motor',400,size=2);put('total_motor',400)
        put('paired_output',700,size=2);put('servo_regs_arr',0,65,1)
        p=s['encoder_i2c_arr'];m.mem_write(p,bytes([8,99,188,1,0,register,6]))
        g['regs'][0x40005400]=1;g['regs'][0x40005404]=0x700
        g['regs'][0x40005414]=0;g['regs'][0x40005418]=0
        armed=True;reads=0;loaded_at=None;seam=False;g['pause']=False
        m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=200000)
        assert seam and reads==2,(seam,reads,hex(m.reg_read(UC_ARM_REG_PC)))
        # The foreground already captured state8, but has not reached the AS
        # accessor. Deliver the final MT byte/error through the real vector.
        saved=m.context_save();g['irq_active']=True
        g['regs'][0x40005414]=0x400 if error else 0x40
        g['regs'][0x40005410]=255
        m.reg_write(UC_ARM_REG_LR,0x08007ff1);m.emu_start(irq,0x08007ff0,count=20000)
        assert m.reg_read(UC_ARM_REG_PC)==0x08007ff0
        m.context_restore(saved);g['irq_active']=False
        terminal=7 if error else 6
        assert get('encoder_i2c_arr',size=1)==terminal
        m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=200000)
        assert g['pause']
        result=dict(register=register,error=error,state=get('encoder_i2c_arr',size=1),
                    alarm=get('servo_regs_arr',65,1),motor_count=get('motor'),
                    motor_errors=get('motor',4),output_count=get('stock'),
                    output_raw=get('paired_output',size=2),primask=m.reg_read(UC_ARM_REG_PRIMASK))
        assert result['motor_count']==5 and result['motor_errors']==0 and result['output_count']==7
        assert result['output_raw']==700 and result['primask']==0
        if old:assert result['state']==0 and result['alarm']==2,result
        else:
            assert result['state']==terminal and result['alarm']==0,result
            # Next foreground iteration, not AS, owns terminal retirement.
            g['pause']=False;m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=200000)
            assert g['pause'] and get('encoder_i2c_arr',size=1)==0
            assert get('motor',4)==int(error) and get('servo_regs_arr',65,1)==0
        cases.append(result)

print(json.dumps(dict(elf_sha256=hashlib.sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),
    negative_control=old,cases=cases,
    scope='Actual reset/UART/main and IRQ23; inject MT terminal event after foreground state capture and before AS consumer; modeled peripheral events'),indent=2))
