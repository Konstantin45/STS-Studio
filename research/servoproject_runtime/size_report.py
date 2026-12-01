"""Small, reproducible linked-ELF footprint receipt (no hardware)."""
from pathlib import Path
import argparse,hashlib,json,subprocess


def report(directory):
    proof=json.loads((directory/'lean-proof.json').read_text())
    elf=directory/'NONFLASHABLE-lean-components.elf'
    symbols=subprocess.check_output(['arm-none-eabi-nm','-S','--size-sort','-C',str(elf)],text=True)
    unique={}
    for line in symbols.splitlines():
        fields=line.split(maxsplit=3)
        if len(fields)!=4:continue
        address,size,kind,name=fields
        if kind.lower() not in ['t','r']:continue
        item=dict(address=int(address,16),bytes=int(size,16),name=name)
        unique.setdefault(item['address'],item)
    result={k:proof[k] for k in ['nonflashable','complete_application','obsolete_controller_linked','text','data','bss_without_stack','flash','missing']}
    result['strict_fp']=True
    result['normal_optimization']=proof.get('normal_optimization',False)
    for key in ('wire_protocol','profile_slots','profile_format','application_budget'):
        if key in proof:result[key]=proof[key]
    result['raw_profile_body_bytes']=4844
    result['raw_profile_slot_bytes']=5120
    result['native_settings_and_bootloader_bytes']=4096
    result['over_two_profiles']=proof['flash']+2*5120+4096-32768
    result['over_one_profile']=proof['flash']+5120+4096-32768
    result['top20_text_symbols']=sorted(unique.values(),key=lambda x:x['bytes'],reverse=True)[:20]
    result['elf_sha256']=hashlib.sha256(elf.read_bytes()).hexdigest()
    result['compiler']=subprocess.check_output(['arm-none-eabi-gcc','--version'],text=True).splitlines()[0]
    (directory/'size-receipt.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('directory',type=Path);a=p.parse_args();report(a.directory)
