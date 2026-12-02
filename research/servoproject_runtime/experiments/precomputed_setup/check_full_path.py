"""Focused ARM initial-payload and actual linked staging-route checks; no I/O."""
from pathlib import Path
import argparse,hashlib,json,struct,subprocess,sys,zlib
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3];sys.path.insert(0,str(ROOT))
from research.servoproject_sts.timing_core import ArmImage
from unicorn.arm_const import UC_ARM_REG_R0

def main():
    p=argparse.ArgumentParser();p.add_argument('build',type=Path);p.add_argument('payloads',type=Path);p.add_argument('baseline',type=Path);a=p.parse_args()
    out=a.build.resolve();data=a.payloads.resolve();baseline=a.baseline.resolve()
    proof=json.loads((out/'proof.json').read_text());link=proof['link'];first=next(i for i,x in enumerate(link) if x.endswith('.o'));flags=link[1:first]
    fixture=out/'fixture';fixture.mkdir(exist_ok=True)
    c=fixture/'slot_check.c';c.write_text('''#include "profile_store.h"
static void finish(void *p,const struct sp_profile *v){(void)p;(void)v;}
int test_slot(const uint8_t *slot){struct sp_store s;uint8_t uid[12]={0};
 sp_store_boot(&s,slot,uid,(struct sp_store_io){0,0,0,0,finish,0});return s.valid;}
''')
    objects=[]
    for source in (out/'runtime/cpp_core_fixture.c',c):
        obj=fixture/(source.stem+'.o');subprocess.run(['arm-none-eabi-gcc',*flags,'-I'+str(out/'runtime'),'-c',str(source),'-o',str(obj)],check=True);objects.append(str(obj))
    objects += [str(out/(name+'.o')) for name in ('cpp_core','ComplementaryFilter','CurrentControlLoop','DCServo','KalmanFilter','ReferenceInterpolator','CommunicationHandlers')]
    objects += [str(out/'6-profile_store.o'),str(out/'11-profile_validate.o')]
    roots=['core_test_init_units','core_test_step','core_test_clock','core_test_diagnostics','sp_cpp_healthy','sp_cpp_receive_bank','sp_cpp_idle','sp_setup_prepare','test_slot']
    elf=fixture/'NONFLASHABLE-cpp-core.elf'
    subprocess.run(['arm-none-eabi-gcc',*flags,*objects,'-nostartfiles','-specs=nano.specs','-Wl,--gc-sections','-Wl,-T,'+str(baseline/'core/NONFLASHABLE.ld'),*['-Wl,-u,'+r for r in roots],'-lm','-lnosys','-o',str(elf)],check=True)
    (fixture/'symbols.txt').write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    def r0(m):return m.uc.reg_read(UC_ARM_REG_R0)
    def healthy(m):m.call('sp_cpp_healthy');return bool(r0(m))
    cases=[]
    for direction in ('positive','negative'):
        original=(data/(direction+'-body4844.bin')).read_bytes();body=(data/(direction+'-extended4892.bin')).read_bytes()
        initial=(data/(direction+'-initial48.bin')).read_bytes();changed=(data/(direction+'-changed60.bin')).read_bytes()
        assert body==original+initial and len(body)==4892
        crc=zlib.crc32(body);header=struct.pack('<HHII',0x5a3c,3,19,crc)
        header+=struct.pack('<I',zlib.crc32(header[2:]));slot=header+body+bytes([255])*212
        m=ArmImage(fixture,elf.name);m.uc.mem_write(0x08100000,slot)
        m.call('test_slot',0x08100000);assert r0(m)==1
        wrong=bytearray(slot);struct.pack_into('<H',wrong,2,2);struct.pack_into('<I',wrong,12,zlib.crc32(wrong[2:12]))
        m.uc.mem_write(0x08100000,bytes(wrong));m.call('test_slot',0x08100000);assert not r0(m)
        wrong=bytearray(slot);wrong[16+4844]^=1
        m.uc.mem_write(0x08100000,bytes(wrong));m.call('test_slot',0x08100000);assert not r0(m)
        m.uc.mem_write(0x08100000,slot)
        position=2048. if direction=='positive' else -2048.
        m.uc.mem_write(0x2003d000,struct.pack('<ffH2x',position,position,0))
        units=struct.unpack('<I',struct.pack('<f',4096./345))[0]
        m.call('core_test_init_units',0x08100010,0x2003d000,units);assert healthy(m)
        m.call('core_test_step',600,0x2003d000);assert healthy(m)
        # A CRC-valid persisted payload still cannot contain invalid setup math.
        for offset,value in ((4844,0x7fc00000),(4844+40,199)):
            bad=bytearray(body);struct.pack_into('<I',bad,offset,value)
            bad_header=struct.pack('<HHII',0x5a3c,3,19,zlib.crc32(bad))
            bad_header+=struct.pack('<I',zlib.crc32(bad_header[2:]))
            m.uc.mem_write(0x08100000,bad_header+bad+bytes([255])*212)
            m.call('test_slot',0x08100000);assert r0(m)==1
            m.call('core_test_init_units',0x08100010,0x2003d000,units);assert not healthy(m)
        m.uc.mem_write(0x08100000,slot)
        m.call('core_test_init_units',0x08100010,0x2003d000,units);assert healthy(m)
        m.uc.mem_write(0x2003d100,changed)
        m.call('sp_setup_prepare',0x08100010,0x2003d100,0x2003d10c,crc);assert r0(m)==1
        # An ordinary original source gain packet followed by a reference enable.
        ints=[0]*16;chars=[0]*16
        chars[3:9]=[50,50,50,30,7,3];chars[10]=64
        m.uc.mem_write(0x2003d200,struct.pack('<16H',*ints));m.uc.mem_write(0x2003d240,bytes(chars))
        cm=sum(1<<i for i in (3,4,5,6,7,8,10))
        m.call('sp_cpp_receive_bank',0,0x2003d200,0x2003d240,0,cm);assert healthy(m)
        m.call('sp_cpp_receive_bank',0,0x2003d200,0x2003d240,1,0);assert healthy(m)
        m.call('core_test_step',1200,0x2003d000);assert healthy(m)

        full=ArmImage(out,'NONFLASHABLE-full-setup.elf');full.uc.mem_map(0x48000000,0x1000)
        full.uc.mem_write(0x08100000,slot)
        uid=bytes(range(12));full.uc.mem_write(full.symbols['uid'],uid)
        full.uc.mem_write(full.symbols['profiles'],struct.pack('<I',0x08100000)+bytes(36)+b'\1\0\0\0')
        full.uc.mem_write(full.symbols['profile_bound'],b'\1')
        build_id=bytes(full.uc.mem_read(full.symbols['build_id'],16))
        packet=b'SV01'+uid+struct.pack('<II',19,crc)+build_id+changed;assert len(packet)==100
        def stage(raw=packet):
            full.uc.mem_write(0x2003d000,raw);full.call('extension_write',0xa5,0x2003d000,len(raw));return r0(full)
        assert stage()==1
        assert bytes(full.uc.mem_read(full.symbols['_ZL11setup_cache'],48))==changed[12:]
        for offset in (0,4,16,20,24):
            wrong=bytearray(packet);wrong[offset]^=1;assert not stage(bytes(wrong)),offset
        full.uc.mem_write(0x48000014,struct.pack('<I',64));assert not stage()
        full.uc.mem_write(0x48000014,bytes(4));assert stage()==1
        cases.append(dict(direction=direction,body_sha256=hashlib.sha256(body).hexdigest(),body_crc=crc,
                          verified=['schema3-only','CRC covers initial48','native initial core construction','CRC-valid invalid initial setup rejected','deferred source gain enable','actual full-ELF A5 route','UID/generation/CRC/build mismatch reject','energized gate reject']))
    manifest=json.loads((data/'manifest.json').read_text())
    result=dict(passed=True,cases=cases,full_elf_sha256=proof['elf_sha256'],fixture_elf_sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),
        payload_directory=str(data),payload_manifest_sha256=hashlib.sha256((data/'manifest.json').read_bytes()).hexdigest(),
        calculator_elf_sha256=manifest['calculator_elf_sha256'],
        scope='Same compiled core/store objects with deterministic core I/O; actual linked extension function with explicit released register fixture. Not a hardware boot, serial timing or electrical test.')
    (out/'path-check.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))

if __name__=='__main__':main()
