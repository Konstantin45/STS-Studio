"""NONFLASHABLE full-app setup-loading prototype; no production files edited."""
from pathlib import Path
import argparse,hashlib,importlib.util,json,shutil,subprocess
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
spec=importlib.util.spec_from_file_location('setup_experiment',HERE/'build.py')
setup=importlib.util.module_from_spec(spec);spec.loader.exec_module(setup)

def run(args):subprocess.run(list(map(str,args)),check=True)
def replace(path,old,new):
    text=path.read_text();assert text.count(old)==1,(path,old);path.write_text(text.replace(old,new))

def build(base,out):
    base=base.resolve();out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    original=json.loads((base/'NONFLASHABLE-current.json').read_text())
    proof=json.loads((base/'core-float6/core-proof.json').read_text())
    for dirname,source in [('runtime',ROOT/'research/servoproject_runtime'),('reference',ROOT/'firmware/reference')]:
        dest=out/dirname;dest.mkdir(exist_ok=True)
        for p in source.iterdir():
            if p.suffix in ('.c','.h'):shutil.copyfile(p,dest/p.name)
    shutil.copytree(base/'core-float6/source',out/'core-source',dirs_exist_ok=True)
    shutil.copytree(base/'source',out/'source',dirs_exist_ok=True)
    runtime=out/'runtime';reference=out/'reference';core=out/'core-source'
    router_header=reference/'source_banks_sts.h'
    router_header.write_text(router_header.read_text().replace('../../research/servoproject_runtime/',''))
    values='''#pragma once
#include <stdint.h>
struct SetupValues { float l[7],a_inverse_k[3]; uint32_t cycle_us; int32_t complementary_a; };
#ifdef __cplusplus
static_assert(sizeof(SetupValues)==48,"exact setup values");
#else
_Static_assert(sizeof(struct SetupValues)==48,"exact setup values");
#endif
'''
    for directory in (runtime,core):
        (directory/'setup_values.h').write_text(values)
    header=runtime/'profile_store.h'
    replace(header,'#include "runtime.h"','#include "runtime.h"\n#include "setup_values.h"')
    replace(header,'SP_BODY_BYTES=4844','SP_BODY_BYTES=4892')
    replace(header,'    uint8_t flags,reserved[3];','    uint8_t flags,reserved[3];\n    struct SetupValues initial_setup;')
    (core/'profile_store.h').write_text(header.read_text().replace('_Static_assert','static_assert'))
    replace(runtime/'profile_store.c','FORMAT=2','FORMAT=3')
    wire=reference/'profile_wire.c';wire.write_text(wire.read_text().replace('SP2','SP3'))
    declaration='bool sp_setup_prepare(const struct sp_profile *,const struct sp_gains *,const struct SetupValues *,uint32_t);'
    for directory in (runtime,core):
        h=directory/'cpp_core.h';replace(h,'struct sp_profile;','struct sp_profile;\nstruct sp_gains;\nstruct SetupValues;')
        replace(h,'bool sp_cpp_healthy(void);','bool sp_cpp_healthy(void);\n'+declaration)
    text=(core/'cpp_core.cpp').read_text();anchor='static uint32_t reference_version;'
    assert text.count(anchor)==1;text=text.replace(anchor,anchor+'\n#include "loader.inc"')
    text=setup.body(text,'static bool qualify(','''{
    sp_gains g{inertia,static_cast<uint16_t>(velocity),static_cast<uint16_t>(filter),
        static_cast<uint8_t>(position),static_cast<uint8_t>(outer),
        static_cast<uint8_t>(outer_velocity),static_cast<uint8_t>(backlash)};
    if(!setup_matches(g))return false;
    servo->setControlSpeed(position,velocity,filter,inertia);
    servo->setBacklashControlSpeed(outer,outer_velocity,backlash);
    return sp_setup_apply(servo);
}''')
    start=text.index('    // Positive roundf bins');end=text.index('\n    servo=placed<DCServo>',start)
    text=text[:start]+'''    if(!sp_setup_prepare(p,&p->initial_gains,&p->initial_setup,sp_store_crc(p,sizeof(*p))) ||
       !setup_bind(p)){trip();return;}'''+text[end:]
    (core/'cpp_core.cpp').write_text(text)
    (core/'loader.inc').write_text((HERE/'loader.inc').read_text().replace(
        'Generated experiment only: no profile or wire-format change.',
        'Generated FORMAT3 prototype: exact setup values, unchanged runtime.'))
    servo=core/'Control/DCServo.cpp';text=servo.read_text()
    text='extern bool sp_setup_apply(class DCServo*);\nextern unsigned int sp_setup_cycle();\n'+text
    text=setup.body(text,'void DCServo::calculateAndUpdateLVector()','{ sp_setup_apply(this); }')
    text=setup.body(text,'float ControlConfigurationInterface::getCycleTime()','{ __builtin_trap(); }')
    text=setup.body(text,'uint32_t ControlConfigurationInterface::getCycleTimeUs()','{ return sp_setup_cycle(); }')
    servo.write_text(text)
    replace(core/'Control/KalmanFilter.cpp','    setFilterSpeed(20 * 4 * 4);','    // Exact initial AInvXK loads before the first observer update.')
    app=reference/'app.c'
    staging='''static bool stage_setup(const uint8_t *p,unsigned n)
{
    if(n!=100 || memcmp(p,"SV01",4) || memcmp(p+4,uid,12) || memcmp(p+24,build_id,16) ||
       storage_owned || parser.has_staged || !profile_bound || !board_released() ||
       !profiles.valid || get32(p+16)!=sp_store_generation(&profiles))return false;
    struct sp_gains gains;struct SetupValues values;
    memcpy(&gains,p+40,sizeof gains);memcpy(&values,p+52,sizeof values);
    return sp_setup_prepare(sp_store_active(&profiles),&gains,&values,get32(p+20));
}

'''
    replace(app,'static bool extension_write(',staging+'static bool extension_write(')
    replace(app,'    if(address==PW_COMMAND)return profile_wire_write(&profile_endpoint,p,n);',
        '    if(address==0xa5)return stage_setup(p,n);\n    if(address==PW_COMMAND)return profile_wire_write(&profile_endpoint,p,n);')
    # Retain actual route ownership and every runtime guard; no artificial roots.
    flags=proof['command'][1:proof['command'].index(proof['objects'][0])]
    includes=json.loads((base/'storage/include-paths.json').read_text());includes[0]='-I'+str(core)
    objects=[]
    for source in [core/'cpp_core.cpp',*sorted((core/'Control').glob('*.cpp')),core/'Communication/CommunicationHandlers.cpp']:
        obj=out/(source.stem+'.o');run(['arm-none-eabi-g++',*flags,*includes,'-c',source,'-o',obj]);objects.append(obj)
    cflags=setup.c_flags(flags)+['-DGD32F130_150']
    includes=['-I'+str(reference),'-I'+str(runtime),'-I'+str(out/'source'),'-I'+str(ROOT/'firmware/lib/CMSIS'),'-I'+str(ROOT/'firmware/lib/SPL/Include')]
    cfiles=[out/'source'/(x+'.c') for x in ('sensor_bus','sensor_i2c','sensor_output','hardware_init','as5600','adc')]
    cfiles += [runtime/(x+'.c') for x in ('profile_store','settings_store','lean_sts','lean_registers','board_control','profile_validate')]
    cfiles += sorted(reference.glob('*.c'))
    for i,source in enumerate(cfiles):
        obj=out/(str(i)+'-'+source.stem+'.o');run(['arm-none-eabi-gcc',*cflags,*includes,'-Wall','-Wextra','-c',source,'-o',obj]);objects.append(obj)
    objects.append(base/'startup.o')
    linker=out/'NONFLASHABLE.ld';linker.write_text((ROOT/'firmware/reference/application.ld').read_text().replace('LENGTH = 0x6000','LENGTH = 0x10000').replace('ASSERT(__application_end <= __profile_start, "Application overlaps calibration")',''))
    elf=out/'NONFLASHABLE-full-setup.elf'
    link=['arm-none-eabi-gcc',*cflags,*objects,'-nostartfiles','-specs=nano.specs','-Wl,--gc-sections','-Wl,-T,'+str(linker),'-Wl,-Map,'+str(out/'NONFLASHABLE-full-setup.map'),'-lm','-lnosys','-o',elf]
    run(link)
    nm=subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True);(out/'symbols.txt').write_text(nm)
    sym={r.split()[-1]:int(r.split()[0],16) for r in nm.splitlines() if len(r.split())>=3}
    assert not any(x in nm for x in ('__ieee754_expf','__ieee754_logf','calculateNewKVector','setFilterSpeed'))
    assert '__ieee754_sqrtf' in nm
    result=dict(nonflashable=True,full_application_route_linked=True,experimental_schema=3,profile_body=4892,initial_setup_bytes=48,
        profile_header=16,profile_slot=5120,profile_tail=212,temporary_stage_bytes=100,
        flash=sym['__application_end']-0x08000000,static_ram=sym['_ebss']-0x20000000,
        baseline_flash=32764,elf_sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),link=list(map(str,link)),
        limits='Generated MCU-path size prototype only: schema/host codec/wire integration not approved or installed; no electrical, timing, power-loss or complete-path numerical qualification.')
    result['saved']=result['baseline_flash']-result['flash'];result['overflow']=result['flash']-24576
    (out/'proof.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='link'},indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('baseline',type=Path);p.add_argument('out',type=Path);a=p.parse_args();build(a.baseline,a.out)
