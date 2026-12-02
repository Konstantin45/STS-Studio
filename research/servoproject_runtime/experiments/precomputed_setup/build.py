"""Isolated NONFLASHABLE exact-ARM setup loading experiment; no device I/O."""
from pathlib import Path
import argparse, hashlib, json, shutil, subprocess, sys

HERE=Path(__file__).resolve().parent
RUNTIME=HERE.parents[1]
sys.path.insert(0,str(RUNTIME))
from optimization_flags import c_flags


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def body(text,signature,replacement=None):
    start=text.index('{',text.index(signature));end=start+1;depth=1
    while depth:
        depth+=(text[end]=='{')-(text[end]=='}');end+=1
    if replacement is None:return text[start:end]
    return text[:start]+replacement+text[end:]


def prepare_loaded(source, *, persisted=False):
    """One generated MCU adaptation shared by component and complete links."""
    core=source/'cpp_core.cpp';text=core.read_text()
    anchor='static uint32_t reference_version;';assert text.count(anchor)==1
    text=text.replace(anchor,anchor+'\n#include "loader.inc"')
    text=body(text,'static bool qualify(','''{
    sp_gains g{inertia,static_cast<uint16_t>(velocity),static_cast<uint16_t>(filter),
        static_cast<uint8_t>(position),static_cast<uint8_t>(outer),
        static_cast<uint8_t>(outer_velocity),static_cast<uint8_t>(backlash)};
    if(!setup_matches(g))return false;
    servo->setControlSpeed(position,velocity,filter,inertia);
    servo->setBacklashControlSpeed(outer,outer_velocity,backlash);
    return sp_setup_apply(servo);
}''')
    start=text.index('    // Positive roundf bins')
    end=text.index('\n    servo=placed<DCServo>',start)
    text=text[:start]+'    if(!setup_bind(p)){trip();return;}'+text[end:]
    replacements={
        'Eigen::Matrix3f a,ai;Eigen::Vector3f b;Eigen::Matrix<float,3,7> poly;':'Eigen::Matrix3f a;Eigen::Vector3f b;',
        'for(int j=0;j<3;j++){a(i,j)=p->plant.a[i*3+j];ai(i,j)=p->plant.a_inverse[i*3+j];}\n        for(int j=0;j<7;j++)poly(i,j)=p->plant.poly_k[i*7+j];':'for(int j=0;j<3;j++)a(i,j)=p->plant.a[i*3+j];',
        'placed<CheckedObserver>(a,b,ai,poly)':'placed<CheckedObserver>(a,b)',
    }
    for old,new in replacements.items():
        assert text.count(old)==1,old;text=text.replace(old,new)
    core.write_text(text)
    (source/'loader.inc').write_text((HERE/('persisted_loader.inc' if persisted else 'loader.inc')).read_text())
    servo=source/'Control/DCServo.cpp';text=servo.read_text()
    text='extern bool sp_setup_apply(class DCServo*);\nextern unsigned int sp_setup_cycle();\n'+text
    text=body(text,'void DCServo::calculateAndUpdateLVector()', '{ sp_setup_apply(this); }')
    text=body(text,'float ControlConfigurationInterface::getCycleTime()', '{ __builtin_trap(); }')
    text=body(text,'uint32_t ControlConfigurationInterface::getCycleTimeUs()', '{ return sp_setup_cycle(); }')
    servo.write_text(text)
    # These model matrices only feed setup; A/B and all runtime equations stay.
    header=source/'Control/KalmanFilter.h';text=header.read_text()
    for old in ('    const Eigen::Matrix3f AInv;\n','    const Eigen::Matrix<float, 3, 7> polyK;\n',
                '    auto AInv = T::getAInvMatrix();\n','    auto polyK = translateKVecToPolyK(T::getKVector());\n'):
        assert text.count(old)==1,old;text=text.replace(old,'')
    parameters='const Eigen::Vector3f& B,\n            const Eigen::Matrix3f& AInv,\n            const Eigen::Matrix<float, 3, 7>& polyK'
    assert text.count(parameters)==2
    text=text.replace(parameters,'const Eigen::Vector3f& B').replace('(A, B, AInv, polyK)','(A, B)')
    header.write_text(text)
    observer=source/'Control/KalmanFilter.cpp';text=observer.read_text()
    assert text.count(parameters)==1
    text=text.replace(parameters,'const Eigen::Vector3f& B').replace('A(A), B(B), AInv(AInv), polyK(polyK)','A(A), B(B)')
    text=body(text,'KalmanFilter::KalmanFilter(', '{\n    // Exact AInvXK loads before the first observer update.\n}')
    for signature in ('void KalmanFilter::setFilterSpeed(', 'Eigen::Vector3f KalmanFilter::calculateNewKVector(',
                      'void KalmanFilter::setNewKVector('):
        text=body(text,signature,'{ __builtin_trap(); }')
    observer.write_text(text)


def prepare_persisted(runtime, core):
    """Use the same 4892-byte profile layout in every MCU translation unit."""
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
    text=header.read_text()
    for old,new in (
        ('#include "runtime.h"','#include "runtime.h"\n#include "setup_values.h"'),
        ('SP_BODY_BYTES=4844','SP_BODY_BYTES=4892'),
        ('    uint8_t flags,reserved[3];','    uint8_t flags,reserved[3];\n    struct SetupValues initial_setup;')):
        assert text.count(old)==1,(header,old)
        text=text.replace(old,new)
    header.write_text(text)
    (core/'profile_store.h').write_text(text.replace('_Static_assert','static_assert'))
    prepare_loaded(core,persisted=True)


def build(base,include_file,out):
    base=base.resolve();out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    original=json.loads((base/'core-proof.json').read_text())
    assert original['fixture'] and original['experimental_math_override']['calls']==6
    flags=original['command'][1:original['command'].index(original['objects'][0])]
    assert not any('EIGEN_UNROLLING' in s or 'fast-math' in s for s in flags)
    includes=json.loads(include_file.read_text())
    records={}
    for mode in ('reference','loaded'):
        target=out/mode;source=target/'source'
        shutil.copytree(base,target,dirs_exist_ok=True)
        for name in ('setup_values.h','loader.inc','probe.inc'):shutil.copyfile(HERE/name,source/name)
        if mode=='loaded':prepare_loaded(source)
        core=source/'cpp_core.cpp';core.write_text(core.read_text()+'\n#include "probe.inc"\n')
        include_flags=['-I'+str(source),*includes[1:]]
        objects=[]
        cpp=[core,*sorted((source/'Control').glob('*.cpp')),source/'Communication/CommunicationHandlers.cpp']
        for path in cpp:
            obj=target/(path.stem+'.o');objects.append(obj)
            subprocess.run(['arm-none-eabi-g++',*flags,*include_flags,'-c',str(path),'-o',str(obj)],check=True)
        for name in ('profile_validate','cpp_core_fixture','profile_store'):
            obj=target/(name+'.o');objects.append(obj)
            subprocess.run(['arm-none-eabi-gcc',*c_flags(flags),'-I'+str(RUNTIME),'-c',str(RUNTIME/(name+'.c')),'-o',str(obj)],check=True)
        roots=original['roots']+(['sp_setup_prepare'] if mode=='loaded' else [])
        measurements={}
        for kind in ('trace','measure','measure-native-sqrt'):
            dest=target/kind;dest.mkdir(exist_ok=True)
            extra=['sp_setup_export','sp_setup_derive','sp_setup_snapshot','sp_setup_replay','sp_setup_seed'] if kind=='trace' else (['sqrtf'] if kind=='measure-native-sqrt' else [])
            elf=dest/'NONFLASHABLE-cpp-core.elf'
            command=['arm-none-eabi-gcc',*flags,*map(str,objects),'-nostartfiles','-specs=nano.specs',
                '-Wl,--gc-sections','-Wl,-T,'+str(target/'NONFLASHABLE.ld'),
                *['-Wl,-u,'+r for r in roots+extra],'-lm','-lnosys','-o',str(elf)]
            subprocess.run(command,check=True)
            symbols=subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True)
            (dest/'symbols.txt').write_text(symbols)
            size=subprocess.check_output(['arm-none-eabi-size',str(elf)],text=True)
            t,d,b=map(int,size.splitlines()[-1].split()[:3])
            measurements[kind]=dict(text=t,data=d,bss=b,elf_sha256=sha(elf),roots=roots+extra)
            if mode=='loaded':
                forbidden=['__ieee754_expf','__ieee754_logf','calculateNewKVector','setFilterSpeed']
                if kind!='measure-native-sqrt':forbidden.append('__ieee754_sqrtf')
                assert not any(name in symbols for name in forbidden)
        records[mode]=measurements
    unchanged={}
    for name in ('CurrentControlLoop.cpp','ComplementaryFilter.cpp','ReferenceInterpolator.cpp'):
        a=out/'reference/source/Control'/name;b=out/'loaded/source/Control'/name
        assert a.read_bytes()==b.read_bytes();unchanged[name]=sha(a)
    for name,signatures in {'DCServo.cpp':['void DCServo::controlLoop()'],
                            'KalmanFilter.cpp':['auto KalmanFilter::update(float y)','void KalmanFilter::postUpdate(int32_t u)']}.items():
        a=(out/'reference/source/Control'/name).read_text();b=(out/'loaded/source/Control'/name).read_text()
        for signature in signatures:
            x=body(a,signature);assert x==body(b,signature)
            unchanged[signature]=hashlib.sha256(x.encode()).hexdigest()
    records.update(nonflashable=True,base_elf_sha256=sha(base/'NONFLASHABLE-cpp-core.elf'),
        unchanged_runtime=unchanged,eigen_unrolling='original defaults',compiler=subprocess.check_output(['arm-none-eabi-gcc','-dumpfullversion'],text=True).strip())
    assert records['reference']['measure']['elf_sha256']==records['base_elf_sha256'], 'Reference changed beyond read-only probes'
    records['saved_flash']=sum(records['reference']['measure'][k]-records['loaded']['measure'][k] for k in ('text','data'))
    records['saved_flash_with_native_sqrt']=sum(records['reference']['measure-native-sqrt'][k]-records['loaded']['measure-native-sqrt'][k] for k in ('text','data'))
    (out/'build-proof.json').write_text(json.dumps(records,indent=2)+'\n')
    print(json.dumps(records,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('base',type=Path);p.add_argument('includes',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();build(a.base,a.includes,a.out)
