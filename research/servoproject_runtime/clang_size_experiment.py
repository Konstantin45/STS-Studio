"""Offline full-image compiler comparison; never emits an installable binary."""
from pathlib import Path
import argparse, hashlib, json, os, shutil, subprocess

ROOT=Path(__file__).resolve().parents[2]

def run(command, **kwargs):
    print(' '.join(map(str,command)),flush=True)
    return subprocess.run(list(map(str,command)),check=True,**kwargs)

def setup(out):
    packages=out/'packages';packages.mkdir(parents=True,exist_ok=True)
    llvm=out/'llvm';llvm.mkdir(exist_ok=True)
    names=['clang-18','lld-18','libclang-cpp18','libllvm18','libclang-common-18-dev']
    run(['apt-get','download',*[name+'=1:18.1.3-1ubuntu1' for name in names]],cwd=packages)
    for p in packages.glob('*.deb'):run(['dpkg-deb','-x',p,llvm])
    (out/'packages.json').write_text(json.dumps({p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in packages.glob('*.deb')},indent=2)+'\n')
    return llvm

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('baseline',type=Path);p.add_argument('--out',type=Path,default=ROOT/'build/clang-full');p.add_argument('--setup',action='store_true');a=p.parse_args()
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=True)
    llvm=setup(out) if a.setup else out/'llvm'
    os.environ['LD_LIBRARY_PATH']=str(llvm/'usr/lib/x86_64-linux-gnu')+':'+str(llvm/'usr/lib/llvm-18/lib')
    cc=llvm/'usr/lib/llvm-18/bin/clang';cxx=llvm/'usr/lib/llvm-18/bin/clang++';lld=llvm/'usr/lib/llvm-18/bin/ld.lld'
    run([cc,'--version'])
    baseline=a.baseline.resolve();receipt=json.loads((baseline/'NONFLASHABLE-current.json').read_text())
    inputs=json.loads((baseline/'build-inputs.json').read_text());core=json.loads((baseline/'core-float6/core-proof.json').read_text())
    original_root=baseline.parents[1]
    for name,h in receipt['provenance']['sources'].items():
        path=ROOT/name
        if path.exists() and name!='research/servoproject_runtime/test_settings_store.c':
            assert hashlib.sha256(path.read_bytes().replace(b'\r\n',b'\n')).hexdigest()==h,name
    flags=['--target=arm-none-eabi','-mcpu=cortex-m3','-mthumb','-mfloat-abi=soft','-Oz','-flto',
           '-fno-exceptions','-fno-strict-aliasing','-ffunction-sections','-fdata-sections',
           '-DEIGEN_DONT_VECTORIZE','-DEIGEN_DONT_ALIGN','-DEIGEN_NO_DEBUG','-DNDEBUG',
           '-fno-unwind-tables','-fno-asynchronous-unwind-tables','-ffp-contract=off',
           '-fno-fast-math','-fno-associative-math','-isystem','/usr/include/newlib']
    includes=json.loads((baseline/'storage/include-paths.json').read_text())
    includes=[s.replace(str(baseline/'storage/source'),str(out/'core-source')) for s in includes]
    shutil.copytree(baseline/'core-float6/source',out/'core-source',dirs_exist_ok=True)
    shutil.copytree(baseline/'source',out/'source',dirs_exist_ok=True)
    # C++11 Clang rejects a reference expression for a static template constant.
    shim=out/'core-source/cpp_core.cpp';body=shim.read_text()
    assert body.count('wrapAroundDist<f.wrapAroundSize*f.fixedPoint>')==1
    shim.write_text(body.replace('wrapAroundDist<f.wrapAroundSize*f.fixedPoint>',
        'wrapAroundDist<ComplementaryFilter::wrapAroundSize*ComplementaryFilter::fixedPoint>'))
    objects=[];commands=[]
    for old in core['objects']:
        old=Path(old);name=old.stem
        if name=='profile_validate':source=ROOT/'research/servoproject_runtime/profile_validate.c';compiler=cc;extra=[]
        else:source=next((out/'core-source').rglob(name+'.cpp'));compiler=cxx;extra=['-std=c++11','-fno-rtti','-fno-threadsafe-statics','-fno-use-cxa-atexit']
        obj=out/(name+'.o');command=[compiler,*flags,*extra,*includes,'-c',source,'-o',obj]
        run(command);commands.append(list(map(str,command)));objects.append(obj)
    inc=['-I'+str(ROOT/'firmware/reference'),'-I'+str(ROOT/'research/servoproject_runtime'),'-I'+str(out/'source'),'-I'+str(ROOT/'firmware/lib/CMSIS'),'-I'+str(ROOT/'firmware/lib/SPL/Include')]
    for i,old in enumerate(inputs['compile_sources']):
        source=Path(old)
        source=out/'source'/source.name if source.parent==baseline/'source' else ROOT/source.relative_to(original_root)
        obj=out/(str(i)+'-'+source.stem+'.o');command=[cc,*flags,*inc,'-DGD32F130_150','-c',source,'-o',obj]
        run(command);commands.append(list(map(str,command)));objects.append(obj)
    # Same assembler object; only C/C++ compiler changes in this experiment.
    shutil.copy2(baseline/'startup.o',out/'startup.o');objects.append(out/'startup.o')
    libraries=[]
    for name in ['libm.a','libc_nano.a','libgcc.a','libnosys.a']:
        libraries.append(subprocess.check_output(['arm-none-eabi-gcc','-mcpu=cortex-m3','-mthumb','-mfloat-abi=soft','-print-file-name='+name],text=True).strip())
    ld=(ROOT/'firmware/reference/application.ld').read_text().replace('LENGTH = 0x6000','LENGTH = 0x10000').replace('ASSERT(__application_end <= __profile_start, "Application overlaps calibration")','')
    linker=out/'NONFLASHABLE.ld';linker.write_text(ld);elf=out/'NONFLASHABLE-clang.elf'
    link=[lld,'--gc-sections','-T',linker,'-Map='+str(out/'NONFLASHABLE-clang.map'),*objects,'--start-group',*libraries,'--end-group','-o',elf]
    run(link);commands.append(list(map(str,link)))
    nm=subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True);(out/'symbols.txt').write_text(nm)
    sym={line.split()[-1]:int(line.split()[0],16) for line in nm.splitlines() if len(line.split())>=3}
    assert sym['Reset_Handler'] & ~1==0x080000cc
    result=dict(nonflashable=True,source_commit=receipt['source_commit'],compiler=subprocess.check_output([cc,'--version'],text=True),
        flash_span=sym['__application_end']-0x8000000,baseline_flash=receipt['flash_span'],static_ram=sym['_ebss']-0x20000000,
        stack_space=0x20001000-sym['_ebss'],ramfunc_bytes=sym['__ramfunc_end']-sym['__ramfunc_start'],
        elf_sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),libraries=libraries,commands=commands)
    result['saving']=result['baseline_flash']-result['flash_span'];result['overflow']=result['flash_span']-24576
    (out/'comparison.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k not in ('commands','libraries')},indent=2))

if __name__=='__main__':main()
