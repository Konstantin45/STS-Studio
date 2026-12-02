"""Build original runtime plus original communication bodies, no board image.

The generated overlay is inspectable. Original method bodies are copied
verbatim; only storage, scheduler, bank transport and board I/O are adapted.
No BIN/ENC or installer output is produced.
"""
from pathlib import Path
import argparse, hashlib, json, shutil, subprocess
from optimization_flags import VARIANTS,apply,c_flags

HERE=Path(__file__).resolve().parent


def build(storage, upstream, out, fixture=False,variant='oz-release-one'):
    storage=storage.resolve();upstream=upstream.resolve();out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    if (upstream/'manifest.json').exists():
        from vendor_source import verify
        verify(upstream)
    source=out/'source';shutil.copytree(storage/'source',source,dirs_exist_ok=True)
    for name in ['cpp_core.cpp','cpp_core.h','runtime.h','profile_store.h','profile_validate.c','profile_validate.h']:
        shutil.copyfile(HERE/name,source/name)
    path=source/'profile_store.h';path.write_text(path.read_text().replace('_Static_assert','static_assert'))
    comm=source/'Communication';comm.mkdir(exist_ok=True)
    original=upstream/'ArduinoSketch/src/Communication'
    bodies=(original/'CommunicationHandlers.cpp').read_text().split('DCServoCommunicationHandlerWithPwmInterface::')[0]
    (comm/'CommunicationHandlers.cpp').write_text(bodies)
    header=(original/'CommunicationHandlers.h').read_text().split('class DCServoCommunicationHandlerWithPwmInterface')[0]
    (comm/'CommunicationHandlers.h').write_text(header.replace('#include <Servo.h>','')+'\n#endif\n')
    node=(original/'Communication.h').read_text()
    node=node[node.index('class CommunicationNode'):node.index('\nclass Communication\n')]
    (comm/'Communication.h').write_text('#pragma once\n#include <Arduino.h>\n'+node+'\n')
    (comm/'StatusLightHandler.h').write_text('''#pragma once
// Board LED projection; no role in controller math or safety ownership.
struct StatusLightHandler { void showDisabled(){} void showEnabled(){}
void showOpenLoop(){} void showCommunicationActive(){} void showCommunicationInactive(){} };
''')
    (source/'Arduino.h').write_text('''#pragma once
#include <cstdint>
#include <cmath>
#include <tuple>
#include <array>
#include <vector>
#include <algorithm>
#include "cpp_core.h"
extern sp_cpp_io sp_cpp_board;
inline uint32_t micros(){return sp_cpp_board.micros(sp_cpp_board.context);}
inline uint32_t millis(){return micros()/1000;}
''')
    (source/'Hardware/ThreadHandler.h').write_text('''#pragma once
#include <Arduino.h>
struct Thread { void (*callback)(void*);void* context;void run(){callback(context);} };
struct ThreadInterruptBlocker {
    // Original guard excludes the source timer thread, not UART. Here all
    // source core/bank work has one foreground owner; board IRQ data locks itself.
    ThreadInterruptBlocker(){asm volatile("":::"memory");}
    ~ThreadInterruptBlocker(){asm volatile("":::"memory");}
};
struct InterruptTimer { static InterruptTimer* getInstance(){static InterruptTimer t;return &t;}void enableTimerSyncEvents(bool){} };
// Each run supplies wall-clock elapsed values to the original deadline test.
// Board scheduler accounts delay/load separately; no fictitious CPU percent.
struct ThreadHandler { static ThreadHandler*getInstance(){static ThreadHandler t;return &t;}
uint32_t getTimingError(){extern uint32_t sp_cpp_step_started;return micros()-sp_cpp_step_started;}uint32_t getCpuLoad(){return 0;} };
template<class F> Thread* createThread(int,uint32_t,int,F f){
    static F callable=f;static Thread t{[](void*p){(*static_cast<F*>(p))();},&callable};return &t;
}
''')
    (source/'Hardware/FailSafeHandler.h').write_text('''#pragma once
#include <Arduino.h>
struct FailSafeHandler{static FailSafeHandler*getInstance(){static FailSafeHandler t;return &t;}
void goToFailSafe(){sp_cpp_board.fault(sp_cpp_board.context);}};
''')
    (source/'Hardware/PwmHandler.h').write_text('''#pragma once
#include <Arduino.h>
struct PwmHandler {
    bool damping=false;
    virtual ~PwmHandler(){};
    virtual int setOutput(int u){return sp_cpp_board.output(sp_cpp_board.context,u,damping,false);}
    virtual void activateBrake(){sp_cpp_board.output(sp_cpp_board.context,0,true,true);}
    virtual void addDamping(bool b=true){damping=b;}
};
using HBridgeHighResPin11And12Pwm=PwmHandler;
''')
    h=source/'Hardware/EncoderHandler.h';text=h.read_text().replace('struct DiagnosticData {};','struct DiagnosticData { uint16_t a=0,b=0,c=0,d=0; };')
    text=text.replace('const float unitsPerRev=4096.0f;',
        'const float unitsPerRev; EncoderHandlerInterface(float units=4096.0f):unitsPerRev(units){}')
    h.write_text(text.replace('DiagnosticData getDiagnosticData(){return {};}','DiagnosticData getDiagnosticData(){DiagnosticData d;d.c=raw/2;return d;}'))
    proof=json.loads((storage/'storage-proof.json').read_text())
    old=proof['link'];flags=old[1:old.index(proof['objects'][0])]
    flags=apply(flags,variant)
    # Reuse exact compiler include paths from the source oracle provenance.
    # The original source overlay records the Eigen paths in storage's objects;
    # dependency roots are passed through the original sibling proof.
    storage_provenance=storage/'include-paths.json'
    if storage_provenance.exists(): includes=json.loads(storage_provenance.read_text())
    else:
        # Locate generated compiler dependency files without assuming a global
        # Eigen install. cpp_storage writes this on all new builds.
        raise RuntimeError('Re-run cpp_storage.py to record include-paths.json')
    includes=['-I'+str(source) if x=='-I'+str(storage/'source') else x for x in includes]
    objects=[]
    cpp=[source/'cpp_core.cpp',*sorted((source/'Control').glob('*.cpp')),comm/'CommunicationHandlers.cpp']
    for p in cpp:
        obj=out/(p.stem+'.o');objects.append(obj)
        subprocess.run(['arm-none-eabi-g++',*flags,*includes,'-c',str(p),'-o',str(obj)],check=True)
    obj=out/'profile_validate.o';objects.append(obj)
    subprocess.run(['arm-none-eabi-gcc',*c_flags(flags),*includes,'-c',str(HERE/'profile_validate.c'),'-o',str(obj)],check=True)
    if fixture:
        obj=out/'cpp_core_fixture.o';objects.append(obj)
        subprocess.run(['arm-none-eabi-gcc',*c_flags(flags),*includes,'-c',str(HERE/'cpp_core_fixture.c'),'-o',str(obj)],check=True)
    linker=out/'NONFLASHABLE.ld';linker.write_text((storage/'NONFLASHABLE.ld').read_text().replace('ENTRY(oracle_init)','ENTRY(sp_cpp_init)'))
    elf=out/'NONFLASHABLE-cpp-core.elf'
    roots=['sp_cpp_init','sp_cpp_step','sp_cpp_capture_bank','sp_cpp_receive_bank','sp_cpp_idle','sp_cpp_cycle_us','sp_cpp_loop_count',
           'sp_cpp_healthy','sp_cpp_unbind','sp_cpp_reference_version','sp_cpp_native_reference','sp_cpp_native_state']
    if fixture:roots+=['core_test_init','core_test_init_units','core_test_step','core_test_clock','core_test_diagnostics']
    command=['arm-none-eabi-gcc',*flags,*map(str,objects),'-nostartfiles','-specs=nano.specs','-Wl,--gc-sections','-Wl,-T,'+str(linker),'-Wl,-Map,'+str(out/'NONFLASHABLE.map'),*['-Wl,-u,'+r for r in roots],'-lm','-lnosys','-o',str(elf)]
    subprocess.run(command,check=True)
    (out/'symbols.txt').write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    symbols=(out/'symbols.txt').read_text()
    assert 'sp_native_' not in symbols and 'Communication3run' not in symbols
    result={'nonflashable':True,'not_full_application':True,'wire_protocol':'STS-only','variant':variant,'fixture':fixture,'original_communication_methods_sha256':hashlib.sha256(bodies.encode()).hexdigest(),'objects':list(map(str,objects)),'roots':roots,'command':command,'elf_sha256':hashlib.sha256(elf.read_bytes()).hexdigest()}
    (out/'core-proof.json').write_text(json.dumps(result,indent=2)+'\n')
    print(subprocess.check_output(['arm-none-eabi-size',str(elf)],text=True))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('storage',type=Path);p.add_argument('upstream',type=Path);p.add_argument('out',type=Path);p.add_argument('--fixture',action='store_true');p.add_argument('--variant',choices=VARIANTS,default='oz-release-one');a=p.parse_args();build(a.storage,a.upstream,a.out,a.fixture,a.variant)
