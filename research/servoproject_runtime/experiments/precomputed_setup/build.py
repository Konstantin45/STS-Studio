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
        core=source/'cpp_core.cpp';text=core.read_text()
        if mode=='loaded':
            anchor='static uint32_t reference_version;'
            assert text.count(anchor)==1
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
            servo=source/'Control/DCServo.cpp';s=servo.read_text()
            s='extern bool sp_setup_apply(class DCServo*);\nextern unsigned int sp_setup_cycle();\n'+s
            s=body(s,'void DCServo::calculateAndUpdateLVector()', '{ sp_setup_apply(this); }')
            s=body(s,'float ControlConfigurationInterface::getCycleTime()', '{ __builtin_trap(); }')
            s=body(s,'uint32_t ControlConfigurationInterface::getCycleTimeUs()', '{ return sp_setup_cycle(); }')
            servo.write_text(s)
            observer=source/'Control/KalmanFilter.cpp';s=observer.read_text()
            needle='    setFilterSpeed(20 * 4 * 4);';assert s.count(needle)==1
            observer.write_text(s.replace(needle,'    // Loaded before the first observer update.'))
        core.write_text(text+'\n#include "probe.inc"\n')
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
