"""NONFLASHABLE original-C++ storage experiment; never emits BIN/ENC.

Consumes the independent oracle's generated source overlay. Controller .cpp
bodies remain unchanged. Changes only storage/scheduler HAL declarations and
the test construction/inspection seam; no allocator or table RAM copies.
"""
from pathlib import Path
import argparse,hashlib,json,shutil,subprocess
from optimization_flags import VARIANTS,apply

def build(oracle,out,normal_optimization=False,variant=None):
    oracle=oracle.resolve();out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    source=out/'source';shutil.copytree(oracle/'source',source,dirs_exist_ok=True)
    provenance=json.loads((oracle/'provenance.json').read_text())
    before={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (source/'Control').glob('*.cpp')}
    (source/'StorageViews.h').write_text('''#pragma once
#include <array>
#include <cstdint>
// Constant profile knots remain in Flash. fill() preserves the original
// constructor's uniform fallback without mutating/copying 512 coefficients.
template<size_t N> struct FlashArrayView {
    const int16_t* data;
    int16_t constant{}; bool uniform{false};
    explicit FlashArrayView(const std::array<int16_t,N>& a):data(a.data()){}
    const int16_t& operator[](size_t i)const{return uniform?constant:data[i];}
    void fill(int16_t v){constant=v;uniform=true;}
};
// One controller owns exactly one control thread. Scheduling is an I/O seam;
// no dynamic vector or heap is required for its lifetime.
struct SingleThreadSlot { Thread* value{}; void push_back(Thread* p){value=p;} };
''')
    h=source/'Control/DCServo.h';text=h.read_text()
    assert text.count('std::array<int16_t, vecSize> posDep')==2
    text=text.replace('std::array<int16_t, vecSize> posDep','FlashArrayView<vecSize> posDep')
    assert 'std::vector<Thread*> threads;' in text
    text=text.replace('std::vector<Thread*> threads;','SingleThreadSlot threads;')
    text=text.replace('#include "ReferenceInterpolator.h"','#include "ReferenceInterpolator.h"\n#include "../StorageViews.h"')
    h.write_text(text)
    wrapper=source/'runtime.cpp';text=wrapper.read_text()
    helper='''
// Allocation is forbidden. All ownership has firmware lifetime; any
// accidentally reachable allocation/destruction is a failing test trap.
template<class T,int Tag=0,class... A> static T* placed(A&&... a){
    alignas(T) static unsigned char storage[sizeof(T)];
    return new(storage) T(std::forward<A>(a)...);
}
'''
    text=text.replace('extern "C" void oracle_init()',helper+'\nextern "C" void oracle_init()')
    text=text.replace('motor=new EncoderHandlerInterface;output=new EncoderHandlerInterface;bridge=new PwmHandler;',
                      'motor=placed<EncoderHandlerInterface,0>();output=placed<EncoderHandlerInterface,1>();bridge=placed<PwmHandler>();')
    text=text.replace('actuator=new CurrentControlModel(', 'actuator=placed<CurrentControlModel>(')
    text=text.replace('std::array<int16_t,512> force{},friction{};',
                      'const auto& force=*reinterpret_cast<const std::array<int16_t,512>*>(0x08010000u);\n    const auto& friction=*reinterpret_cast<const std::array<int16_t,512>*>(0x08010400u);')
    text=text.replace('new DefaultControlConfiguration(', 'placed<DefaultControlConfiguration>(')
    text=text.replace('new KalmanFilter(', 'placed<KalmanFilter>(')
    # Fixture setters target the emulated Flash, never physical hardware.
    text=text.replace('c->posDepForceCompVec[index]=force;',
                      'c->posDepForceCompVec.uniform=false;const_cast<int16_t*>(c->posDepForceCompVec.data)[index]=force;')
    text=text.replace('c->posDepFrictionCompVec[index]=friction;',
                      'c->posDepFrictionCompVec.uniform=false;const_cast<int16_t*>(c->posDepFrictionCompVec.data)[index]=friction;')
    text=text.replace('return malloc(n);','__builtin_trap();').replace('free(p);','__builtin_trap();')
    wrapper.write_text(text)
    # Original .cpp hashes must survive storage/HAL modifications unchanged.
    after={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (source/'Control').glob('*.cpp')}
    assert before==after
    old=provenance['command'];includes=[x for x in old if x.startswith('-I')]
    includes=[('-I'+str(source)) if x=='-I'+str(oracle/'source') else x for x in includes]
    (out/'include-paths.json').write_text(json.dumps(includes,indent=2)+'\n')
    flags=['-std=c++11','-Oz','-mcpu=cortex-m3','-mthumb','-mfloat-abi=soft','-flto',
        '-fno-exceptions','-fno-rtti','-fno-threadsafe-statics','-fno-strict-aliasing',
        '-ffunction-sections','-fdata-sections','-fno-ipa-sra','-fno-ipa-cp',
        '-fno-inline-functions-called-once','-fno-schedule-insns2','-fno-tree-sra',
        '-DEIGEN_DONT_VECTORIZE','-DEIGEN_DONT_ALIGN','-DEIGEN_NO_DEBUG']
    if normal_optimization:
        inherited={'-fno-ipa-sra','-fno-ipa-cp','-fno-inline-functions-called-once','-fno-schedule-insns2','-fno-tree-sra'}
        flags=[f for f in flags if f not in inherited]
    flags=apply(flags,variant)
    objects=[]
    for p in [wrapper,*sorted((source/'Control').glob('*.cpp'))]:
        obj=out/(p.stem+'.o');objects.append(obj)
        subprocess.run(['arm-none-eabi-g++',*flags,*includes,'-c',str(p),'-o',str(obj)],check=True)
    linker=out/'NONFLASHABLE.ld';linker.write_text((oracle/'oracle.ld').read_text())
    elf=out/'NONFLASHABLE-upstream-oracle.elf'
    # Header-only C++ facilities and our static-lifetime seam need no libstdc++.
    # GCC links the same ARM objects without implicitly requesting that library.
    command=['arm-none-eabi-gcc',*flags,*map(str,objects),'-nostartfiles','-specs=nano.specs',
        '-Wl,--gc-sections','-Wl,-T,'+str(linker),'-Wl,-Map,'+str(out/'NONFLASHABLE.map'),
        '-Wl,-u,oracle_init','-Wl,-u,oracle_step','-Wl,-u,oracle_state','-Wl,-u,oracle_force','-Wl,-u,oracle_seed',
        '-lm','-lnosys','-o',str(elf)]
    subprocess.run(command,check=True)
    symbols=subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True)
    (out/'symbols.txt').write_text(symbols)
    result={'nonflashable':True,'normal_optimization':normal_optimization,'variant':variant,'strict_fp':True,'source_cpp_sha256':after,'original_source_cpp_unchanged':before==after,
        'objects':list(map(str,objects)),'link':command,'elf_sha256':hashlib.sha256(elf.read_bytes()).hexdigest(),
        'raw_tables_not_in_application_text':True,'not_full_application':True}
    (out/'storage-proof.json').write_text(json.dumps(result,indent=2)+'\n')
    print(subprocess.check_output(['arm-none-eabi-size',str(elf)],text=True))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('oracle',type=Path);p.add_argument('out',type=Path);p.add_argument('--normal-optimization',action='store_true');p.add_argument('--variant',choices=VARIANTS);a=p.parse_args();build(a.oracle,a.out,a.normal_optimization,a.variant)
