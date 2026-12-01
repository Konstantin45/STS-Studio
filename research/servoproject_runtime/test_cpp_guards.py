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
    def init(data=body):
        m.uc.mem_write(0x08100000,data);m.uc.mem_write(0x2003d000,struct.pack('<ffH2x',0,0,0))
        m.call('core_test_init',0x08100000,0x2003d000)
    def healthy():
        m.call('sp_cpp_healthy');return m.uc.reg_read(UC_ARM_REG_R0)
    def bank(im,cm):
        m.uc.mem_write(0x2003d200,bytes(32));m.uc.mem_write(0x2003d240,bytes(16))
        m.call('sp_cpp_receive_bank',0,0x2003d200,0x2003d240,im,cm)
    init();assert healthy()
    m.call('sp_cpp_native_reference',0,0,0,0,1);assert healthy()
    m.call('core_test_step',600,0x2003d000);assert healthy()
    m.call('sp_cpp_native_reference',0,0x7fc00000,0,0,1);assert not healthy()
    init();m.uc.mem_write(0x2003d000,struct.pack('<ffH2x',float('nan'),0,0))
    m.call('core_test_step',600,0x2003d000);assert not healthy()
    bad=bytearray(body);struct.pack_into('<f',bad,codec.OFFSETS['stall_current'],0)
    init(bytes(bad));assert not healthy()
    # Source settings are stored without recomputing the running controller;
    # invalid division domains are rejected at the next actual enable.
    init();bank(0,8);assert healthy();bank(1,0);assert not healthy()
    # A backlash-only change must retain the profile's control bandwidths.
    init();bank(0,64);assert healthy();bank(1,0);assert healthy()
    m.call('sp_cpp_reference_version');assert m.uc.reg_read(UC_ARM_REG_R0)==1
    bank(0,64);m.call('sp_cpp_reference_version');assert m.uc.reg_read(UC_ARM_REG_R0)==1
    m.call('sp_cpp_unbind');assert not healthy()
    m.call('sp_cpp_reference_version');assert m.uc.reg_read(UC_ARM_REG_R0)==0
    print('PASS ARM core enable/step, nonfinite frame/velocity, profile domain, deferred gain validation, backlash-only update and LOAD version')

if __name__=='__main__':main()
