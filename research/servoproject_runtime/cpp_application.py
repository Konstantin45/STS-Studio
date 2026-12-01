"""Build original runtime plus original communication bodies, no board image.

The generated overlay is inspectable. Original method bodies are copied
verbatim; only storage, scheduler, bank transport and board I/O are adapted.
No BIN/ENC or installer output is produced.
"""
from pathlib import Path
import argparse, hashlib, json, shutil, subprocess
from optimization_flags import VARIANTS,apply,c_flags

HERE=Path(__file__).resolve().parent


def build(storage, upstream, out, fixture=False,native_protocol=False,variant=None):
    storage=storage.resolve();upstream=upstream.resolve();out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    if (upstream/'manifest.json').exists():
        from vendor_source import verify
        verify(upstream)
    source=out/'source';shutil.copytree(storage/'source',source,dirs_exist_ok=True)
    for name in ['cpp_core.cpp','cpp_core.h','cpp_native.inc','runtime.h','profile_store.h']:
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
    if native_protocol:
        text=(original/'Communication.h').read_text()
        fixed='''template<class T> struct SingleNodeSlot {
    std::unique_ptr<T> node;
    size_t size()const{return node?1:0;}
    void push_back(std::unique_ptr<T> p){if(node)__builtin_trap();node=std::move(p);}
    std::unique_ptr<T>& operator[](size_t){return node;}
};
'''
        text=text.replace('class Communication\n',fixed+'\nclass Communication\n')
        text=text.replace('std::vector<std::unique_ptr<CommunicationNode> > nodes;','SingleNodeSlot<CommunicationNode> nodes;')
        (comm/'Communication.h').write_text(text)
        shutil.copyfile(original/'Communication.cpp',comm/'Communication.cpp')
        (comm/'SerialComOptimizer.h').write_text('''#pragma once
#include <Arduino.h>
extern const uint8_t*sp_native_rx;extern uint8_t*sp_native_tx;
extern unsigned sp_native_rx_count,sp_native_rx_at,sp_native_tx_count,sp_native_tx_limit;
extern bool sp_native_io_error;
struct SerialComOptimizer {
size_t available(){return sp_native_rx_count-sp_native_rx_at;}
uint8_t read(){if(!available()){sp_native_io_error=true;return 0;}return sp_native_rx[sp_native_rx_at++];}
bool write(uint8_t b){if(sp_native_tx_count>=sp_native_tx_limit){sp_native_io_error=true;return false;}sp_native_tx[sp_native_tx_count++]=b;return true;}
void collectReadData(){}void sendWrittenData(){}
};
''')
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
    uint32_t mask;
    ThreadInterruptBlocker(){asm volatile("mrs %0,primask\\n\\tcpsid i":"=r"(mask)::"memory");}
    ~ThreadInterruptBlocker(){asm volatile("msr primask,%0"::"r"(mask):"memory");}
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
    h.write_text(text.replace('DiagnosticData getDiagnosticData(){return {};}','DiagnosticData getDiagnosticData(){DiagnosticData d;d.c=raw/2;return d;}'))
    proof=json.loads((storage/'storage-proof.json').read_text())
    old=proof['link'];flags=old[1:old.index(proof['objects'][0])]
    flags=apply(flags,variant)
    if native_protocol:flags+=['-DSP_NATIVE_PROTOCOL']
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
    if native_protocol:cpp.append(comm/'Communication.cpp')
    for p in cpp:
        obj=out/(p.stem+'.o');objects.append(obj)
        subprocess.run(['arm-none-eabi-g++',*flags,*includes,'-c',str(p),'-o',str(obj)],check=True)
    if fixture:
        obj=out/'cpp_core_fixture.o';objects.append(obj)
        subprocess.run(['arm-none-eabi-gcc',*c_flags(flags),*includes,'-c',str(HERE/'cpp_core_fixture.c'),'-o',str(obj)],check=True)
    linker=out/'NONFLASHABLE.ld';linker.write_text((storage/'NONFLASHABLE.ld').read_text().replace('ENTRY(oracle_init)','ENTRY(sp_cpp_init)'))
    elf=out/'NONFLASHABLE-cpp-core.elf'
    roots=['sp_cpp_init','sp_cpp_step','sp_cpp_capture_bank','sp_cpp_receive_bank','sp_cpp_idle','sp_cpp_cycle_us','sp_cpp_loop_count']
    if native_protocol:
        roots=[r for r in roots if r not in ['sp_cpp_capture_bank','sp_cpp_receive_bank']]
        roots+=['sp_native_reset','sp_native_exchange','sp_native_poll_idle']
    if fixture:roots+=['core_test_init','core_test_step','core_test_clock','core_test_diagnostics']
    command=['arm-none-eabi-gcc',*flags,*map(str,objects),'-nostartfiles','-specs=nano.specs','-Wl,--gc-sections','-Wl,-T,'+str(linker),'-Wl,-Map,'+str(out/'NONFLASHABLE.map'),*['-Wl,-u,'+r for r in roots],'-lm','-lnosys','-o',str(elf)]
    subprocess.run(command,check=True)
    (out/'symbols.txt').write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    result={'nonflashable':True,'not_full_application':True,'variant':variant,'fixture':fixture,'native_protocol':native_protocol,'original_communication_methods_sha256':hashlib.sha256(bodies.encode()).hexdigest(),'original_parser_sha256':hashlib.sha256((comm/'Communication.cpp').read_bytes()).hexdigest() if native_protocol else None,'objects':list(map(str,objects)),'roots':roots,'command':command,'elf_sha256':hashlib.sha256(elf.read_bytes()).hexdigest()}
    (out/'core-proof.json').write_text(json.dumps(result,indent=2)+'\n')
    print(subprocess.check_output(['arm-none-eabi-size',str(elf)],text=True))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('storage',type=Path);p.add_argument('upstream',type=Path);p.add_argument('out',type=Path);p.add_argument('--fixture',action='store_true');p.add_argument('--native-protocol',action='store_true');p.add_argument('--variant',choices=VARIANTS);a=p.parse_args();build(a.storage,a.upstream,a.out,a.fixture,a.native_protocol,a.variant)
