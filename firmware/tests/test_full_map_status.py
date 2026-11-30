"""DF42 exact map term, legacy layout, and optional old-image read refusal."""
import struct
import sys
from pathlib import Path

fixture=Path(__file__).with_name('test_device_elf.py')
source=fixture.read_text().split('# Compare the flash-efficient divider')[0]
builds=sys.argv[1:]
assert 1<=len(builds)<=2

def load(build):
    sys.argv=[str(fixture),build]
    g={'__name__':'map_fixture'}
    exec(source,g)
    m,s=g['m'],g['symbols']
    m.mem_write(s['_sdata'],bytes(m.mem_read(s['_sidata'],s['_edata']-s['_sdata'])))
    m.mem_map(0x1ffff000,4096)
    return m,s,g['call']

m,s,call=load(builds[0])
scratch=0x20000e00
def bank(size):
    assert call('reg_read',0xa0,scratch,size)==size
    return bytes(m.mem_read(scratch,size))
assert call('reg_read',0xa2,scratch,40)==40
assert m.mem_read(scratch+39,1)[0]&1
count=0
for force in (-128,0,127):
    for friction in (-128,0,127):
        for planned in (-1,0,1):
            for polarity in (-1,1):
                profile=bytes([1,1,6,12,5,100,100,0]+[force&255,friction&255]*128)
                m.mem_write(0x20000c40,profile)
                assert call('coefficients_ok',0x20000c40,264)==1
                call('dual_load_profile',0x20000c40)
                m.mem_write(s['servo_regs_arr']+18,bytes([0x0c|(128 if polarity<0 else 0)]))
                m.mem_write(s['servo_regs_arr']+46,struct.pack('<HH',4095,1000))
                m.mem_write(s['pid_state_arr']+12,struct.pack('<i',planned))
                m.mem_write(s['velocity16'],struct.pack('<i',0))
                expected=-polarity*(force+planned*polarity*friction)
                assert call('velocity_effort',0,3000)==expected&0xffffffff
                full=bank(42)
                assert full[:3]==b'DF\1'
                assert struct.unpack_from('<h',full,40)[0]==expected
                assert full[37]==expected&255
                for size in (32,36,40):assert bank(size)==full[:size]
                count+=1
# Full term remains truthful when the final output is capped.
m.mem_write(s['servo_regs_arr']+48,struct.pack('<H',30))
effort=call('velocity_effort',0,3000)
assert effort==(-30)&0xffffffff
assert struct.unpack_from('<h',bank(42),40)[0]==-254
# Every other byte length must retain rejection and leave globals unchanged.
for size in range(256):
    if size in (32,36,40,42):continue
    before=bytes(m.mem_read(0x20000000,s['_ebss']-0x20000000))
    assert call('reg_read',0xa0,scratch,size)==0xffffffff,size
    assert bytes(m.mem_read(0x20000000,s['_ebss']-0x20000000))==before,size
print('DF42 accepted-map extremes:',count,'cases; legacy prefixes/cap/invalid lengths passed')
if len(builds)==2:
    m,s,call=load(builds[1])
    before=bytes(m.mem_read(0x20000000,s['_ebss']-0x20000000))
    m.mem_write(scratch,bytes([0xa5])*42)
    assert call('reg_read',0xa0,scratch,42)==0xffffffff
    assert bytes(m.mem_read(0x20000000,s['_ebss']-0x20000000))==before
    assert bytes(m.mem_read(scratch,42))==bytes([0xa5])*42
    assert call('reg_read',0xa0,scratch,40)==40
    print('Old image rejects read-only DF42 without state/output-buffer mutation; DF40 still succeeds')
