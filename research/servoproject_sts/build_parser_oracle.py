"""Build the ENTIRE unchanged original Communication.cpp as an ARM oracle."""
from pathlib import Path
import argparse
import hashlib
import json
import shutil
import subprocess

REVISION='7a80c914be54e71f6d608ed3854188e269883d7c'


def build(upstream,headers,out):
    if subprocess.check_output(['git','-C',str(upstream),'rev-parse','HEAD'],text=True).strip()!=REVISION:
        raise ValueError('Expected pinned ServoProject source checkout.')
    root=upstream/'ArduinoSketch/src'
    source=out/'source';source.mkdir(parents=True,exist_ok=True)
    def put(name,text):
        p=source/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(text)
    hashes={}
    def original(name):
        text=(root/name).read_text()
        blob=subprocess.check_output(['git','-C',str(upstream),'show',REVISION+':ArduinoSketch/src/'+name],text=True)
        if text!=blob:
            raise ValueError('Modified pinned source: '+name)
        hashes[name]=hashlib.sha256(text.encode()).hexdigest()
        return text
    for name in ('Communication/Communication.cpp','Communication/Communication.h','ArduinoC++BugFixes.h'):
        put(name,original(name))
    # Include exactly the original DCServo handler, omitting only unrelated
    # board-specific PWM interface/RC-servo classes and their peripheral code.
    for suffix in ('h','cpp'):
        name='Communication/CommunicationHandlers.'+suffix
        text=original(name)
        boundary='class DCServoCommunicationHandlerWithPwmInterface' if suffix=='h' else 'DCServoCommunicationHandlerWithPwmInterface::'
        put(name,text[:text.index(boundary)]+('\n#endif\n' if suffix=='h' else ''))
    put('Arduino.h','''#pragma once
#include <cstdint>
#include <cstddef>
#include <memory>
#include <array>
#include <vector>
#include <algorithm>
extern uint32_t fixture_clock;
inline uint32_t millis(){return fixture_clock;}
namespace adam_std { template<class T,class V>T clamp_cast(V x){return (T)x;} }
''')
    put('Servo.h','#pragma once\n')
    put('Hardware/ThreadHandler.h','''#pragma once
struct ThreadInterruptBlocker{};
struct ThreadHandler{static ThreadHandler*getInstance(){static ThreadHandler t;return &t;} int getCpuLoad(){return 0;}};
''')
    put('Communication/StatusLightHandler.h','''#pragma once
struct StatusLightHandler{void showEnabled(){}void showOpenLoop(){}void showDisabled(){}void showCommunicationActive(){}void showCommunicationInactive(){}};
''')
    put('Communication/SerialComOptimizer.h','''#pragma once
#include <Arduino.h>
extern uint8_t fixture_rx[],fixture_tx[];extern unsigned fixture_rx_count,fixture_rx_at,fixture_tx_count;
struct SerialComOptimizer{
unsigned available(){return fixture_rx_count-fixture_rx_at;}
uint8_t read(){return fixture_rx[fixture_rx_at++];}
bool write(uint8_t b){fixture_tx[fixture_tx_count++]=b;return true;}
void collectReadData(){}void sendWrittenData(){}
};
''')
    put('Control/DCServo.h','''#pragma once
#include <Arduino.h>
struct DCServo{
bool enabled=false,open=false;int loads=0,ff=0,p=0,v=0,filter=0,timing_events=0;
void onlyUseMainEncoder(bool){}void setControlSpeed(int a,int b,int c,float){p=a;v=b;filter=c;}
void setBacklashControlSpeed(int,int,int){}
void loadNewReference(float,float,int value){++loads;ff=value;}
void openLoopMode(bool b,bool=false){open=b;}void enable(bool b){enabled=b;}
float getPosition(){return 0;}float getMainEncoderPosition(){return 0;}float getBacklashCompensation(){return 0;}
float getVelocity(){return 0;}int getControlSignal(){return 0;}int getCurrent(){return 0;}
int getPwmControlSignal(){return 0;}int getLoopTime(){return 0;}int getLoopNr(){return 0;}
float getControlError(){return 0;}void triggerReferenceTiming(){++timing_events;}
struct Diagnostic{int a=0,b=0,c=0,d=0;};Diagnostic getMainEncoderDiagnosticData(){return {};}
};
''')
    shutil.copyfile(Path(__file__).with_name('parser_oracle.cpp'),source/'parser_oracle.cpp')
    linker=out/'NONFLASHABLE.ld'
    linker.write_text('''ENTRY(parser_init)
MEMORY { FLASH(rx):ORIGIN=0x08000000,LENGTH=2M
RAM(rwx):ORIGIN=0x20000000,LENGTH=256K }
SECTIONS { .text : { *(.text*) *(.rodata*) } > FLASH
.ARM.exidx : { *(.ARM.exidx*) } > FLASH
.data : { *(.data*) } > RAM
.bss (NOLOAD) : { *(.bss*) *(COMMON) } > RAM
. = ALIGN(8); end=.; _end=.; }
'''.replace('FLASH(rx):','FLASH (rx) : ').replace('RAM(rwx):','RAM (rwx) : ').replace('ORIGIN=','ORIGIN = ').replace('LENGTH=','LENGTH = ').replace('end=.;','end = .;').replace('_end=.;','_end = .;'))
    elf=out/'NONFLASHABLE-parser.elf'
    command=['arm-none-eabi-g++','-std=c++11','-Os','-mcpu=cortex-m3','-mthumb','-mfloat-abi=soft',
        '-fno-exceptions','-fno-rtti','-fno-threadsafe-statics','-ffunction-sections','-fdata-sections',
        '-I'+str(source),'-I'+str(headers),'-I'+str(headers/'arm-none-eabi'),
        str(source/'parser_oracle.cpp'),str(source/'Communication/Communication.cpp'),
        str(source/'Communication/CommunicationHandlers.cpp'),'-nostartfiles','-nodefaultlibs',
        '-Wl,--gc-sections','-Wl,-T,'+str(linker),*['-Wl,-u,'+n for n in ('parser_feed','parser_snapshot','parser_reply','parser_init_node','parser_metadata')],
        '-Wl,--start-group','-lc','-lm','-lgcc','-lnosys','-Wl,--end-group','-o',str(elf)]
    subprocess.run(command,check=True)
    (out/'symbols.txt').write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    (out/'parser-proof.json').write_text(json.dumps(dict(nonflashable=True,revision=REVISION,
        sources=hashes,elf_sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),command=command,
        scope='Original complete parser plus original DCServo callbacks; deterministic serial boundary; actuator methods log only.'),indent=2)+'\n')
    print(elf)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('upstream',type=Path);p.add_argument('headers',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();build(a.upstream.resolve(),a.headers.resolve(),a.out.resolve())
