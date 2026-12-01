"""Build a NONFLASHABLE ARM oracle from original ServoProject C++ bodies.

Run under Linux/WSL with arm-none-eabi-g++ and Eigen 3.4 headers. Hardware and
thread scheduling are deterministic test seams, not a device implementation.
"""
from pathlib import Path
import argparse
import hashlib
import json
import shutil
import struct
import subprocess


def declaration(text, name):
    start=text.index('class '+name+'\n')
    brace=text.index('{',start); depth=1; end=brace+1
    while depth:
        depth+=(text[end]=='{')-(text[end]=='}'); end+=1
    return text[start:end+1]


def build(output,eigen,coefficients):
    here=Path(__file__).resolve().parent; source=here/'upstream'
    manifest=json.loads((source/'manifest.json').read_text())
    output=output.resolve(); overlay=output/'source'; overlay.mkdir(parents=True,exist_ok=True)
    for name,meta in manifest['files'].items():
        text=(source/name).read_text()
        if hashlib.sha256(text.encode()).hexdigest()!=meta['sha256_lf']:
            raise ValueError('Changed upstream source: '+name)
        if name.startswith('cpp/'):
            dest=overlay/name[4:];dest.parent.mkdir(parents=True,exist_ok=True);dest.write_text(text)
    def put(name,text):
        p=overlay/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(text)
    put('Arduino.h','#pragma once\n#include <cstdint>\n#include <cmath>\n#include <tuple>\n#include <array>\n#include <vector>\n#include <algorithm>\nextern uint32_t oracle_time;\ninline uint32_t micros(){return oracle_time;}\n')
    put('ArduinoEigenDense.h','#pragma once\n#include <Eigen/Dense>\n')
    put('Hardware/ThreadHandler.h','''#pragma once
#include <cstdint>
struct Thread {};
struct ThreadInterruptBlocker {};
struct InterruptTimer { static InterruptTimer* getInstance(){static InterruptTimer t;return &t;} void enableTimerSyncEvents(bool){} };
struct ThreadHandler { static ThreadHandler* getInstance(){static ThreadHandler t;return &t;} uint32_t getTimingError(){return 0;} };
template<class F> Thread* createThread(int,uint32_t,int,F){return nullptr;}
''')
    put('Hardware/FailSafeHandler.h','#pragma once\nstruct FailSafeHandler{static FailSafeHandler*getInstance(){static FailSafeHandler t;return &t;} void goToFailSafe(){__builtin_trap();}};\n')
    put('Hardware/EncoderHandler.h','''#pragma once
#include <cstdint>
struct EncoderHandlerInterface {
    struct DiagnosticData {};
    const float unitsPerRev=4096.0f; float value=0; uint16_t raw=0;
    void init(){} void triggerSample(){} float getValue(){return value;}
    uint16_t getUnscaledRawValue(){return raw;} DiagnosticData getDiagnosticData(){return {};}
};
''')
    put('Hardware/OpticalEncoderHandler.h','#pragma once\n')
    # Actuator boundary returns the same nominal limited duty contract as the
    # original HBridge (+/-1023). It does not simulate pins/linearization/PWM.
    put('Hardware/PwmHandler.h','''#pragma once
#include <cstdint>
#include <algorithm>
struct PwmHandler {
    bool damping=false,braking=false; int requested=0,limited=0,cap=1023;
    virtual ~PwmHandler(){};
    virtual int setOutput(int u){braking=false;requested=u;limited=std::max(-cap,std::min(cap,u));return limited;}
    virtual void activateBrake(){braking=true;requested=limited=0;}
    virtual void addDamping(bool b=true){damping=b;}
};
using HBridgeHighResPin11And12Pwm=PwmHandler;
''')
    h=(source/'cpp/Control/CurrentControlLoop.h').read_text()
    put('Control/CurrentControlLoop.h','#pragma once\n#include "../ArduinoC++BugFixes.h"\n#include "../Hardware/PwmHandler.h"\n'+declaration(h,'CurrentController')+'\n'+declaration(h,'CurrentControlModel : public CurrentController')+'\n')
    c=(source/'cpp/Control/CurrentControlLoop.cpp').read_text()
    current_start=c.index('CurrentControlModel::CurrentControlModel(')
    put('Control/CurrentControlLoop.cpp','#include "CurrentControlLoop.h"\n'+c[current_start:])
    data=json.loads(coefficients.read_text())
    shutil.copyfile(coefficients,output/'coefficients.json')
    def vals(a):
        if isinstance(a,list):return ','.join(vals(x)for x in a)
        single=struct.unpack('<f',struct.pack('<f',float(a)))[0]
        literal=format(single,'.9g')
        return literal+('f' if '.' in literal or 'e' in literal else '.0f')
    put('coefficients.h','\n'.join('const float '+key+'[]={'+vals(data[field])+'};' for key,field in [('coeff_a','A'),('coeff_b','B'),('coeff_ai','A_inverse'),('coeff_k','observer_gain_polynomial'),('coeff_current','current_model')])+'\n')
    shutil.copyfile(here/'runtime.cpp',overlay/'runtime.cpp')
    linker=output/'oracle.ld';linker.write_text('''ENTRY(oracle_init)
MEMORY { FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 2M
RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 256K }
SECTIONS { .text : { *(.text*) *(.rodata*) } > FLASH
.ARM.exidx : { *(.ARM.exidx*) } > FLASH
.data : { *(.data*) } > RAM
.bss (NOLOAD) : { *(.bss*) *(COMMON) } > RAM
. = ALIGN(8); end = .; _end = .; }
''')
    sources=[overlay/'runtime.cpp',*[overlay/'Control'/x for x in ['DCServo.cpp','KalmanFilter.cpp','ReferenceInterpolator.cpp','ComplementaryFilter.cpp','CurrentControlLoop.cpp']]]
    elf=output/'NONFLASHABLE-upstream-oracle.elf'
    cpp=eigen.resolve().parent/'newlib/c++/13.2.1'
    includes=['-I'+str(cpp),'-I'+str(cpp/'arm-none-eabi')] if cpp.exists() else []
    command=['arm-none-eabi-g++','-std=c++11','-Os','-mcpu=cortex-m3','-mthumb','-mfloat-abi=soft','-fno-exceptions','-fno-rtti','-fno-threadsafe-statics','-ffunction-sections','-fdata-sections','-DEIGEN_DONT_VECTORIZE','-DEIGEN_DONT_ALIGN','-DEIGEN_NO_DEBUG','-I'+str(overlay),'-I'+str(eigen.resolve()),*includes,*map(str,sources),'-nostartfiles','-nodefaultlibs','-Wl,--gc-sections','-Wl,-T,'+str(linker),'-Wl,-u,oracle_step','-Wl,-u,oracle_state','-Wl,-u,oracle_force','-Wl,-u,oracle_seed','-Wl,--start-group','-lc','-lm','-lgcc','-lnosys','-Wl,--end-group','-o',str(elf)]
    subprocess.run(command,check=True)
    symbols=subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True);(output/'symbols.txt').write_text(symbols)
    (output/'provenance.json').write_text(json.dumps(dict(revision=manifest['revision'],source=manifest['files'],coefficients_sha256=hashlib.sha256(coefficients.read_bytes()).hexdigest(),command=command,elf_sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),nonflashable=True,actuator='nominal symmetric duty clamp; no board pins/linearization',initial_storage='zero-initialized placement storage, including upstream uninitialized lastHighFrqInFixed'),indent=2)+'\n')
    print(elf)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--eigen',type=Path,required=True);p.add_argument('--coefficients',type=Path,required=True);a=p.parse_args();build(a.output,a.eigen,a.coefficients)
