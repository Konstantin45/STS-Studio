"""Focused ARM persisted-setup and unsupported A5 checks; no device I/O."""
from pathlib import Path
import argparse,hashlib,json,struct,subprocess,sys,zlib
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3];sys.path.insert(0,str(ROOT))
from research.servoproject_sts.timing_core import ArmImage
from unicorn import UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_R0


def slot_image(body):
    assert len(body)==4892
    raw=bytearray(b'\xff'*5120)
    struct.pack_into('<4sIHHI',raw,0,b'SP4\0',19,len(body),49,0)
    raw[16:16+len(body)]=body
    native=bytearray(49);native[0]=3;native[3]=9;native[4]=3;native[5]=1;native[8]=1
    native[11:13]=b'\xff\x0f';native[16]=120
    raw[5048:5112]=native+bytes(15)
    struct.pack_into('<IHH',raw,5112,zlib.crc32(raw[:5112]),0,0x5a3c)
    return bytes(raw)


def main():
    p=argparse.ArgumentParser();p.add_argument('build',type=Path);p.add_argument('payloads',type=Path);p.add_argument('baseline',type=Path);a=p.parse_args()
    out=a.build.resolve();data=a.payloads.resolve();baseline=a.baseline.resolve()
    release_manifest=None
    if (out/'manifest.json').exists():
        release_manifest=json.loads((out/'manifest.json').read_text())
        proof=json.loads((out/'build-inputs.json').read_text())
        elf_name='sts3215-reference.elf'
        proof.update(elf_sha256=release_manifest['artifacts'][elf_name]['sha256'],static_ram=release_manifest['static_ram_end']-0x20000000)
        assert release_manifest['profile_body_bytes']==4892 and release_manifest['application_linked']
    else:
        proof=json.loads((out/'proof.json').read_text());elf_name='NONFLASHABLE-full-setup.elf'
    link=proof['link'];first=next(i for i,x in enumerate(link) if x.endswith('.o'));flags=link[1:first]
    assert hashlib.sha256((out/elf_name).read_bytes()).hexdigest()==proof['elf_sha256']
    fixture=out/'fixture';fixture.mkdir(exist_ok=True)
    c=fixture/'slot_check.c';c.write_text('''#include "profile_store.h"
#include "source_banks.h"
_Static_assert(sizeof(struct sp_store)==24,"SP4 ARM store layout");
_Static_assert(offsetof(struct sp_store,uid)==4 && offsetof(struct sp_store,valid)==16,"SP4 fields");
_Static_assert(offsetof(struct sp_store,body_crc)==20,"SP4 cached CRC");
_Static_assert(offsetof(struct sb_state,ready)==224,"source session ready field");
static struct sp_store checked_store;
int test_slot(const uint8_t *slot){uint8_t uid[12]={0};
 sp_store_boot(&checked_store,slot,uid);return checked_store.valid;}
uint32_t test_slot_crc(void){struct sp_store_status s;
 sp_store_status(&checked_store,&s);return s.body_crc;}
''')
    objects=[]
    for source in (out/'runtime/cpp_core_fixture.c',c):
        obj=fixture/(source.stem+'.o');subprocess.run(['arm-none-eabi-gcc',*flags,'-I'+str(out/'runtime'),'-I'+str(out/'reference'),'-c',str(source),'-o',str(obj)],check=True);objects.append(str(obj))
    for name in ('cpp_core','ComplementaryFilter','CurrentControlLoop','DCServo','KalmanFilter',
                 'ReferenceInterpolator','CommunicationHandlers','profile_store','profile_validate'):
        matches=[item for item in link if Path(item).name==name+'.o' or Path(item).name.endswith('-'+name+'.o')]
        assert len(matches)==1,(name,matches)
        objects.append(matches[0])
    compact=[item for item in link if Path(item).name=='compact_memory.o' or Path(item).name.endswith('-compact_memory.o')]
    assert len(compact)<=1,compact
    objects+=compact
    roots=['core_test_init_units','core_test_step','core_test_clock','core_test_diagnostics','sp_cpp_healthy','sp_cpp_receive_bank','sp_cpp_capture_bank','sp_cpp_idle','test_slot','test_slot_crc']
    elf=fixture/'NONFLASHABLE-cpp-core.elf'
    subprocess.run(['arm-none-eabi-gcc',*flags,*objects,'-nostartfiles','-specs=nano.specs','-Wl,--gc-sections','-Wl,-T,'+str(baseline/'core/NONFLASHABLE.ld'),*['-Wl,-u,'+r for r in roots],'-lm','-lnosys','-o',str(elf)],check=True)
    (fixture/'symbols.txt').write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    def r0(m):return m.uc.reg_read(UC_ARM_REG_R0)
    def healthy(m):m.call('sp_cpp_healthy');return bool(r0(m))
    def diagnostics(m):
        m.call('core_test_diagnostics',0x2003d800)
        return struct.unpack('<7i',m.uc.mem_read(0x2003d800,28))
    cases=[]
    for direction in ('positive','negative'):
        original=(data/(direction+'-body4844.bin')).read_bytes();body=(data/(direction+'-extended4892.bin')).read_bytes()
        initial=(data/(direction+'-initial48.bin')).read_bytes();changed=(data/(direction+'-changed60.bin')).read_bytes()
        assert body==original+initial and len(body)==4892
        crc=zlib.crc32(body);slot=slot_image(body)
        m=ArmImage(fixture,elf.name);m.uc.mem_write(0x08100000,slot)
        m.call('test_slot',0x08100000);assert r0(m)==1
        m.call('test_slot_crc');assert r0(m)==crc
        for offset in (2,16+4844,5048,5118):
            wrong=bytearray(slot);wrong[offset]^=1
            if offset==2:struct.pack_into('<I',wrong,5112,zlib.crc32(wrong[:5112]))
            m.uc.mem_write(0x08100000,bytes(wrong));m.call('test_slot',0x08100000);assert not r0(m)
            m.call('test_slot_crc');assert not r0(m)
        m.uc.mem_write(0x08100000,slot)
        position=2048. if direction=='positive' else -2048.
        m.uc.mem_write(0x2003d000,struct.pack('<ffH2x',position,position,0))
        units=struct.unpack('<I',struct.pack('<f',4096./345))[0]
        m.call('core_test_init_units',0x08100010,0x2003d000,units);assert healthy(m)
        m.call('core_test_step',600,0x2003d000);assert healthy(m)
        # A CRC-valid persisted payload still cannot contain invalid setup math.
        rejected_initial=[]
        m.uc.mem_write(0x2003d200,bytes(32));m.uc.mem_write(0x2003d240,bytes(16))
        for label,offset,value in (
            ('nan_l',0,0x7fc00000),('nan_observer',28,0x7fc00000),
            ('cycle_below_min',40,199),('cycle_above_max',40,16001),
            ('complementary_negative',44,0xffffffff),('complementary_above_max',44,512),
            ('backlash_mismatch',24,0x3f800000)):
            bad=bytearray(body);struct.pack_into('<I',bad,4844+offset,value)
            m.uc.mem_write(0x08100000,slot_image(bad))
            m.call('test_slot',0x08100000);assert r0(m)==1
            m.call('core_test_init_units',0x08100010,0x2003d000,units);assert not healthy(m),label
            m.call('sp_cpp_receive_bank',0,0x2003d200,0x2003d240,1,0)
            m.call('core_test_step',600,0x2003d000);assert not healthy(m),label
            requested,limited,_,_,faults,loops,_=diagnostics(m)
            assert requested==limited==loops==0 and faults,(label,diagnostics(m))
            rejected_initial.append(label)
        m.uc.mem_write(0x08100000,slot)
        # The ordinary source gain tuple may enable only when it matches the
        # persisted initial setup. Unmatched settings remain pending until LOAD.
        ints=[0]*16;chars=[0]*16
        chars[3:9]=[20,20,20,0,1,0]
        cm=sum(1<<i for i in (3,4,5,6,7,8,10))
        rejected_gains=[]
        source_trace=[]
        for changed_index in (None,3,4,5,6,7,8,10):
            m.call('core_test_init_units',0x08100010,0x2003d000,units);assert healthy(m)
            candidate=chars.copy()
            if changed_index is not None:candidate[changed_index]+=1
            m.uc.mem_write(0x2003d200,struct.pack('<16H',*ints));m.uc.mem_write(0x2003d240,bytes(candidate))
            m.call('sp_cpp_receive_bank',0,0x2003d200,0x2003d240,0,cm);assert healthy(m)
            m.call('sp_cpp_receive_bank',0,0x2003d200,0x2003d240,1,0)
            m.call('core_test_step',600,0x2003d000)
            if changed_index is None:
                assert healthy(m) and diagnostics(m)[4]==0
                for cycle in range(1,7):
                    if cycle>1:m.call('core_test_step',cycle*600,0x2003d000)
                    assert healthy(m)
                    m.call('sp_cpp_capture_bank',0,0x2003d400,0x2003d420,1)
                    banks=bytes(m.uc.mem_read(0x2003d400,48))
                    source_trace.append((banks+struct.pack('<7i',*diagnostics(m))).hex())
            else:
                assert not healthy(m)
                requested,limited,_,_,faults,loops,_=diagnostics(m)
                # The core fixture records the fault; physical release belongs
                # to board core_fault, rather than a synthetic PWM brake here.
                assert requested==limited==loops==0 and faults,(changed_index,diagnostics(m))
                rejected_gains.append(changed_index)
            assert bytes(m.uc.mem_read(0x08100000,5120))==slot

        full=ArmImage(out,elf_name);full.uc.mem_map(0x48000000,0x1000)
        full.uc.mem_write(0x08100000,slot)
        uid=bytes(range(12));full.uc.mem_write(full.symbols['uid'],uid)
        full.uc.mem_write(full.symbols['profiles'],struct.pack('<I12sB3xI',0x08100000,uid,1,crc))
        full.uc.mem_write(full.symbols['profile_bound'],b'\1')
        status_instructions=[]
        for valid in (True,False):
            full.uc.mem_write(full.symbols['profiles']+16,bytes([valid]))
            count=[0]
            def instruction(*unused):count[0]+=1
            hook=full.uc.hook_add(UC_HOOK_CODE,instruction)
            try:full.call('extension_read',0xa1,0x2003d000,32)
            finally:full.uc.hook_del(hook)
            assert r0(full)==32 and count[0]<=2000,count
            assert struct.unpack('<I',full.uc.mem_read(0x2003d000+20,4))[0]==(crc if valid else 0)
            status_instructions.append(count[0])
        full.uc.mem_write(full.symbols['profiles']+16,b'\1')
        full.call('extension_read',0xa0,0x2003d000,44);assert r0(full)==44
        build_id=bytes(full.uc.mem_read(0x2003d000+16,16))
        if release_manifest:
            assert build_id.hex()==release_manifest['build_id']
            assert bytes(full.uc.mem_read(0x2003d000+32,12)).split(b'\0')[0].decode()==release_manifest['version']
        packet=b'SV01'+uid+struct.pack('<II',19,crc)+build_id+changed;assert len(packet)==100
        for energized in (False,True):
            full.uc.mem_write(0x48000014,struct.pack('<I',64 if energized else 0))
            for raw in (packet,packet[:-1],b''):
                if raw:full.uc.mem_write(0x2003d000,raw)
                state=bytes(full.uc.mem_read(0x20000000,proof['static_ram']))
                gpio=bytes(full.uc.mem_read(0x48000000,0x1000))
                full.call('extension_write',0xa5,0x2003d000,len(raw));assert not r0(full)
                assert bytes(full.uc.mem_read(0x20000000,len(state)))==state
                assert bytes(full.uc.mem_read(0x48000000,len(gpio)))==gpio
                assert bytes(full.uc.mem_read(0x08100000,5120))==slot
        full.uc.mem_write(0x48000014,bytes(4))
        # Released native config edits must discard the old frame/controller,
        # as the removed storage-enter callback did before the RAM apply.
        full.uc.mem_map(0x40012000,4096)
        full.uc.mem_write(full.symbols['source_bank']+224,b'\1\0\0\1')
        full.uc.mem_write(full.symbols['bound'],b'\1')
        full.uc.mem_write(0x2003d100,slot[5048:5097])
        unbinds=[0]
        def unbind(*unused):unbinds[0]+=1
        address=full.symbols['board_unbind']
        hook=full.uc.hook_add(UC_HOOK_CODE,unbind,begin=address,end=address)
        try:full.call('persist',0,0x2003d100)
        finally:full.uc.hook_del(hook)
        assert r0(full)==1 and unbinds[0]==1
        for address in (full.symbols['source_bank']+224,full.symbols['bound'],full.symbols['profile_bound']):
            assert bytes(full.uc.mem_read(address,1))==b'\0'
        assert bytes(full.uc.mem_read(0x08100000,5120))==slot
        cases.append(dict(direction=direction,body_sha256=hashlib.sha256(body).hexdigest(),body_crc=crc,status_instructions_valid_invalid=status_instructions,
                          source_bank_and_diagnostics_trace=source_trace,
                          malformed_initial_setup_rejected=rejected_initial,unmatched_gain_byte_indices_rejected=rejected_gains,a5_rejections=6,
                          verified=['SP4-only','CRC covers initial48 and native49','commit marker required','native initial core construction','CRC-valid invalid initial setup rejected','persisted source gain tuple enables','unmatched gain LOAD trips before output or loop','actual full-ELF A5 rejects without RAM GPIO or Flash mutation','RAM config persist unbinds controller/session without changing Flash']))
    manifest=json.loads((data/'manifest.json').read_text())
    result=dict(passed=True,cases=cases,full_elf_sha256=proof['elf_sha256'],fixture_elf_sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),
        payload_directory=str(data),payload_manifest_sha256=hashlib.sha256((data/'manifest.json').read_bytes()).hexdigest(),
        calculator_elf_sha256=manifest['calculator_elf_sha256'],
        scope='Same compiled core/store objects with deterministic core I/O; actual linked extension function with explicit released register fixture. Not a hardware boot, serial timing or electrical test.')
    (out/'path-check.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))

if __name__=='__main__':main()
