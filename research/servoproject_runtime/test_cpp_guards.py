"""Run numerical-boundary checks on the actual ARM core fixture, without I/O."""
from pathlib import Path
import struct
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from research.servoproject_sts.timing_core import ArmImage
from host.test_servoproject_profile import fixture
from host import servoproject_profile as codec
from unicorn.arm_const import UC_ARM_REG_R0

def main():
    m=ArmImage(Path(sys.argv[1]),'NONFLASHABLE-cpp-core.elf')
    g,a=fixture();a['force']=[0]*512;a['output']=[0]*1025;a['internal_ff']=False
    body,_=codec.from_artifacts(g,**a)
    def init(data=body,position=0):
        m.uc.mem_write(0x08100000,data);m.uc.mem_write(0x2003d000,struct.pack('<ffH2x',position,position,0))
        m.call('core_test_init',0x08100000,0x2003d000)
    def healthy():
        m.call('sp_cpp_healthy');return m.uc.reg_read(UC_ARM_REG_R0)
    def bank(im,cm):
        m.uc.mem_write(0x2003d200,bytes(32));m.uc.mem_write(0x2003d240,bytes(16))
        m.call('sp_cpp_receive_bank',0,0x2003d200,0x2003d240,im,cm)
    def variant(**fields):
        p=codec.decode(body)
        for key,value in fields.items():p[key]=value
        return codec.encode(p)
    def move(position,time=600):
        m.uc.mem_write(0x2003d000,struct.pack('<ffH2x',position,position,0))
        m.call('core_test_step',time,0x2003d000)
    init();assert healthy()
    m.call('sp_cpp_native_reference',0,0,0,0,1);assert healthy()
    m.call('core_test_step',600,0x2003d000);assert healthy()
    m.call('sp_cpp_native_reference',0,0x7fc00000,0,0,1);assert not healthy()
    init();m.uc.mem_write(0x2003d000,struct.pack('<ffH2x',float('nan'),0,0))
    m.call('core_test_step',600,0x2003d000);assert not healthy()
    bad=bytearray(body);struct.pack_into('<f',bad,codec.OFFSETS['stall_current'],0)
    init(bytes(bad));assert not healthy()
    # These finite bodies may be stored structurally, but their actual source
    # construction/enable arithmetic must fail before any motor output.
    for section,index,value in [('a',1,0.),('a',1,-1.),('a',1,1.),('a',4,0.),
                                ('b',1,0.),('b',1,1e-45),('poly_k',0,1e30)]:
        p=codec.decode(body);p['plant'][section][index]=value
        init(codec.encode(p));assert not healthy(),(section,index,value)
    for fields in (dict(maximum_velocity=0.),dict(stall_current=1e8),dict(back_emf=10000.)):
        init(variant(**fields));assert not healthy(),fields
    for fields in (dict(velocity_speed=0),dict(filter_speed=0),dict(inertia=.5)):
        gains=dict(codec.decode(body)['initial_gains'],**fields)
        init(variant(initial_gains=gains));assert not healthy(),fields
    # No whole-uint16 polynomial scan on the MCU: only the selected gain is
    # evaluated. Host admission still owns whether this model may be written.
    p=codec.decode(body);p['plant']['poly_k'][0]=1e14
    init(codec.encode(p));assert healthy();move(0);assert healthy()
    p=codec.decode(body);p['plant']['a'][4]=1.
    p['initial_gains'].update(inertia=1.,velocity_speed=1,filter_speed=1)
    for steps in range(1,81):
        p['plant']['a'][1]=steps*.0002
        init(codec.encode(p));assert healthy(),('actual rounded hardware clock',steps)
        m.call('sp_cpp_cycle_us');assert 200<=m.uc.reg_read(UC_ARM_REG_R0)<=16000
    init(variant(stall_current=5000.));assert healthy()
    m.call('sp_cpp_native_reference',0,0,80,2,1);move(0);assert not healthy()
    m.call('core_test_diagnostics',0x2003d100)
    diagnostics=struct.unpack('<7i',m.uc.mem_read(0x2003d100,28))
    assert diagnostics[1]==0 and diagnostics[4]>0
    # Source maxVel is command saturation, not a sensor/observer speed limit.
    for mode in (0,2):
        init(variant(maximum_velocity=1.0));assert healthy()
        m.call('sp_cpp_native_reference',0,0,20,mode,1)
        for i in range(1,21):move(i*.01,i*600)
        assert healthy(),('legitimate overshoot / direct PWM',mode)
    init(variant(maximum_velocity=.00001));assert healthy()
    m.call('sp_cpp_native_reference',0,0,0,0,1)
    for i in range(1,129):move((i%2)/1380.0,i*600)
    assert healthy(),'stationary adjacent MT6701 counts'
    # Direct identification never uses the current-model inverse. A nominal
    # maxVel above its singular point is legal until actual inversion needs it.
    init(variant(maximum_velocity=20000.0));assert healthy()
    m.call('sp_cpp_native_reference',0,0,20,2,1);move(.01);assert healthy()
    # Protect the actual arithmetic despite removing the nominal-speed gate.
    for emf in (-1.0,1.0,8000.0):
        init(variant(back_emf=emf));assert healthy()
        m.call('sp_cpp_native_reference',0,0,20,0,1)
        move(100.0);assert not healthy(),('unsafe active current model',emf)
    gains=dict(codec.decode(body)['initial_gains'],inertia=1.0,filter_speed=65535)
    init(variant(initial_gains=gains));assert healthy(),'rounded uint16 filter boundary'
    # Cancelling /b,*b changes a rounded pole of zero to +2.98e-8 here.
    # The old guard accepted this, then the source converted round(+inf) to u16.
    p=codec.decode(body)
    p['plant']['a'][1]=.0006000000284984708
    p['plant']['a'][4]=.9940133690834045
    p['plant']['b'][1]=25.407957077026367
    p['initial_gains'].update(inertia=1.0,velocity_speed=32489,filter_speed=20)
    init(codec.encode(p));assert not healthy(),'source /b,*b pole rounding'
    # The source Nyquist limiter uses scaled units per MOTOR revolution, not
    # the output encoder's nominal 4096 counts. Same reference, different units.
    requests=[]
    for units in (4096.0,.001):
        init(variant(maximum_velocity=20000.0))
        m.call('core_test_init_units',0x08100000,0x2003d000,struct.unpack('<I',struct.pack('<f',units))[0])
        m.call('sp_cpp_native_reference',struct.unpack('<I',struct.pack('<f',100.0))[0],0,0,0,1)
        move(0);move(0,1200)
        assert healthy()
        m.call('core_test_diagnostics',0x2003d100)
        requests.append(struct.unpack('<i',m.uc.mem_read(0x2003d100,4))[0])
    assert requests[0]>100 and abs(requests[1])<10,requests
    m.call('core_test_init_units',0x08100000,0x2003d000,0);assert not healthy()
    for position in (8192.,12000.,-8193.,4000000.):
        init(position=position);move(position);assert healthy(),'unwrapped initial position'
        m.call('sp_cpp_native_state',0x2003d400,0x2003d404,0x2003d408)
        assert struct.unpack('<f',m.uc.mem_read(0x2003d400,4))[0]==position
    init(position=8191.5)
    for i in range(1,21):
        position=8191.5+i*.125;move(position,i*600)
        assert healthy(),'ordinary output turn crossing'
        m.call('sp_cpp_native_state',0x2003d400,0x2003d404,0x2003d408)
        assert struct.unpack('<f',m.uc.mem_read(0x2003d400,4))[0]==position
    gains=dict(codec.decode(body)['initial_gains'],outer_speed=0)
    init(variant(initial_gains=gains))
    m.uc.mem_write(0x2003d000,struct.pack('<ffH2x',0,8192,0))
    m.call('core_test_step',600,0x2003d000);assert not healthy(),'unsafe complementary product'
    # Source settings are stored without recomputing the running controller;
    # invalid division domains are rejected at the next actual enable.
    init();bank(0,8);assert healthy();bank(1,0);assert not healthy()
    # A backlash-only change must retain the profile's control bandwidths.
    init();bank(0,64);assert healthy();bank(1,0);assert healthy()
    m.call('sp_cpp_reference_version');assert m.uc.reg_read(UC_ARM_REG_R0)==1
    bank(0,64);m.call('sp_cpp_reference_version');assert m.uc.reg_read(UC_ARM_REG_R0)==1
    m.call('sp_cpp_unbind');assert not healthy()
    m.call('sp_cpp_reference_version');assert m.uc.reg_read(UC_ARM_REG_R0)==0
    print('PASS ARM actual construction/enable domains, 80 clock bins, overshoot/direct PWM, model overflow/singularities, uint16 filter boundary, multi-turn arithmetic and deferred gain/LOAD semantics')

if __name__=='__main__':main()
