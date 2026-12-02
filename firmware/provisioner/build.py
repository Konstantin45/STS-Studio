"""Build an isolated transient helper, never install it or change the loader."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]


def build(out,uid,slot=None,preservation_probe=False):
    out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    uid=bytes.fromhex(uid)
    if len(uid)!=12:raise ValueError('Expected physical UID must contain 12 bytes')
    if preservation_probe and slot:raise ValueError('Preservation probe must be read-only')
    image=slot.read_bytes() if slot else b'\xff'*5120
    if len(image)!=5120:raise ValueError('SP4 artifact must contain exactly 5120 bytes')
    source=out/'source';source.mkdir(exist_ok=True)
    files=[HERE/n for n in ('app.c','provisioner.c','provisioner.h','startup.s','application.ld')]
    files += [ROOT/'firmware/reference/flash_store.c',ROOT/'research/servoproject_runtime/lean_sts.c',ROOT/'research/servoproject_runtime/lean_sts.h']
    hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_text().encode()).hexdigest() for p in files+[Path(__file__)]}
    identity=dict(sources=hashes,expected_uid=uid.hex(),slot_sha256=hashlib.sha256(image).hexdigest(),read_only=slot is None,
                  preservation_probe=preservation_probe)
    build_id=hashlib.sha256(json.dumps(identity,sort_keys=True).encode()).digest()[:16]
    for path in files:(source/path.name).write_text(path.read_text(),newline='\n')
    (source/'flash_store.h').write_text('''#pragma once
#include <stdbool.h>
#include <stdint.h>
enum { REF_PROFILE_BASE=0x08006400u,REF_PROFILE_BYTES=5120,
REF_SETTINGS_BASE=0x08007800u,REF_SETTINGS_BYTES=0 };
bool reference_flash_erase(uint32_t,unsigned);
bool reference_flash_program(uint32_t,const void *,unsigned);
''')
    def array(name,data):return 'static const uint8_t '+name+'[]={'+','.join(map(str,data))+'};\n'
    (source/'payload.h').write_text('#include <stdint.h>\n#define PV_READONLY '+str(int(slot is None))+'\n'+
                                  array('pv_expected_uid',uid)+array('pv_build_id',build_id)+array('pv_image',image))
    flags=['-mcpu=cortex-m3','-mthumb','-Oz','-flto','-fno-strict-aliasing','-fno-unwind-tables','-fno-asynchronous-unwind-tables','-ffunction-sections','-fdata-sections','-I'+str(source)]
    objects=[]
    for name in ('app.c','provisioner.c','flash_store.c','lean_sts.c','startup.s'):
        obj=out/(name+'.o');objects.append(str(obj))
        subprocess.run(['arm-none-eabi-gcc',*flags,'-c',str(source/name),'-o',str(obj)],check=True)
    elf=out/'provisioner.elf'
    subprocess.run(['arm-none-eabi-gcc',*flags,'-nostartfiles','--specs=nano.specs','-T'+str(source/'application.ld'),'-Wl,--gc-sections','-Wl,-Map='+str(out/'provisioner.map'),*objects,'-o',str(elf)],check=True)
    symbols={}
    for line in subprocess.check_output(['arm-none-eabi-nm',str(elf)],text=True).splitlines():
        f=line.split()
        if len(f)==3:symbols[f[2]]=int(f[0],16)
    raw=out/'provisioner.bin';subprocess.run(['arm-none-eabi-objcopy','-O','binary',str(elf),str(raw)],check=True)
    end=symbols['__application_end']-0x08000000
    data=raw.read_bytes()[:end];data+=b'\xff'*(-len(data)%64)
    if not 0<len(data)<=0x6400:raise ValueError('Helper reaches destination slot')
    if preservation_probe:data+=b'\xff'*(0x6400-len(data))
    raw.write_bytes(data)
    spec=importlib.util.spec_from_file_location('encoder',ROOT/'firmware/tools/encrypt.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    encoded=out/'provisioner.enc';encoded.write_bytes(module.encrypt_firmware(data))
    report=dict(identity,build_id=build_id.hex(),compiler=subprocess.check_output(['arm-none-eabi-gcc','-dumpfullversion'],text=True).strip(),
                flash=end,padded_bytes=len(data),static_ram=symbols['_ebss']-0x20000000,
                ramfunc_bytes=symbols['__ramfunc_end']-symbols['__ramfunc_start'],
                destination=[0x08006400,0x08007800],bootloader_preserved=[0x08007800,0x08008000],
                deployment_qualified=False,blocker='Exact loader preservation of 0x6400..0x77ff has not been established',
                artifacts={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (elf,raw,encoded)})
    (out/'manifest.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2));return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('out',type=Path);p.add_argument('--uid',required=True)
    p.add_argument('--slot',type=Path,help='Omit for a read-only helper; invalid embedded records never write')
    p.add_argument('--preservation-probe',action='store_true',help='Read-only image padded to exact0x6400 before encryption')
    a=p.parse_args();build(a.out,a.uid,a.slot,a.preservation_probe)
