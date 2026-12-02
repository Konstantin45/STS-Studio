"""Existing ARM corpus and actual core-guard checks for the Clang size trial."""
from pathlib import Path
import argparse,json,os,shutil,subprocess,sys
from clang_size_experiment import ROOT,run
from compare_float_math import compare

def main():
    p=argparse.ArgumentParser();p.add_argument('full',type=Path);p.add_argument('oracle',type=Path);p.add_argument('history_source',type=Path);a=p.parse_args()
    full=a.full.resolve();base=a.oracle.resolve();proof=json.loads((full/'comparison.json').read_text())
    os.environ['LD_LIBRARY_PATH']=str(full/'llvm/usr/lib/x86_64-linux-gnu')+':'+str(full/'llvm/usr/lib/llvm-18/lib')
    cc=str(full/'llvm/usr/lib/llvm-18/bin/clang');cxx=cc+'++';lld=str(full/'llvm/usr/lib/llvm-18/bin/ld.lld')
    command=proof['commands'][0];flags=command[1:next(i for i,v in enumerate(command) if v.startswith('-I'))]
    target=full/'oracle';shutil.copytree(base/'source',target/'source',dirs_exist_ok=True)
    includes=json.loads((base/'include-paths.json').read_text());includes[0]='-I'+str(target/'source')
    objects=[]
    for source in [target/'source/runtime.cpp',*sorted((target/'source/Control').glob('*.cpp'))]:
        obj=target/(source.stem+'.o');run([cxx,*flags,*includes,'-c',source,'-o',obj]);objects.append(obj)
    roots=['oracle_init','oracle_step','oracle_state','oracle_force','oracle_seed']
    elf=target/'NONFLASHABLE-upstream-oracle.elf'
    run([lld,'--gc-sections','-T',base/'NONFLASHABLE.ld',*objects,*['--undefined='+r for r in roots],
         '--start-group',*proof['libraries'],'--end-group','-o',elf])
    (target/'symbols.txt').write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    compare(base,target,full/'numeric.json',a.history_source.resolve())

    # The actual current protected core uses the already compiled full-app objects.
    guard=full/'guards';guard.mkdir(exist_ok=True)
    cflags=[v for v in flags if v not in ('-std=c++11','-fno-rtti','-fno-threadsafe-statics','-fno-use-cxa-atexit')]
    obj=guard/'cpp_core_fixture.o'
    run([cc,*cflags,'-I'+str(ROOT/'research/servoproject_runtime'),'-c',ROOT/'research/servoproject_runtime/cpp_core_fixture.c','-o',obj])
    objects=[full/(name+'.o') for name in ('cpp_core','ComplementaryFilter','CurrentControlLoop','DCServo','KalmanFilter','ReferenceInterpolator','CommunicationHandlers','profile_validate')]+[obj]
    roots=['sp_cpp_init','sp_cpp_step','sp_cpp_capture_bank','sp_cpp_receive_bank','sp_cpp_idle','sp_cpp_cycle_us','sp_cpp_loop_count','sp_cpp_healthy','sp_cpp_unbind','sp_cpp_reference_version','sp_cpp_native_reference','sp_cpp_native_state','core_test_init','core_test_init_units','core_test_step','core_test_clock','core_test_diagnostics']
    linker=guard/'NONFLASHABLE.ld';linker.write_text((base/'NONFLASHABLE.ld').read_text().replace('ENTRY(oracle_init)','ENTRY(sp_cpp_init)'))
    elf=guard/'NONFLASHABLE-cpp-core.elf'
    run([lld,'--gc-sections','-T',linker,*objects,*['--undefined='+r for r in roots],
         '--start-group',*proof['libraries'],'--end-group','-o',elf])
    (guard/'symbols.txt').write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    run([sys.executable,ROOT/'research/servoproject_runtime/test_cpp_guards.py',guard])

if __name__=='__main__':main()
