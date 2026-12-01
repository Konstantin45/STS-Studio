"""Six predetermined compiler variants, same literal dual source and roots."""
from pathlib import Path
import argparse
import json
import subprocess
import sys
from optimization_flags import VARIANTS

HERE=Path(__file__).resolve().parent

def run(storage,upstream,out):
    out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    rows=[]
    for name,flags in VARIANTS.items():
        directory=out/name;directory.mkdir(exist_ok=True)
        print('BUILD',name,flush=True)
        with (directory/'build.log').open('w') as log:
            for args in (
                ['cpp_application.py',str(storage),str(upstream),str(directory/'core'),'--native-protocol','--variant',name],
                ['lean_link.py',str(directory/'core'),str(directory/'dual'),'--normal-optimization','--native-protocol','--variant',name],
                ['size_report.py',str(directory/'dual')]):
                subprocess.run([sys.executable,str(HERE/args[0]),*args[1:]],stdout=log,stderr=subprocess.STDOUT,check=True)
        proof=json.loads((directory/'dual/size-receipt.json').read_text())
        rows.append(dict(name=name,flags=flags,flash=proof['flash'],bss=proof['bss_without_stack'],
                         elf_sha256=proof['elf_sha256'],over_one_profile=proof['over_one_profile']))
        result=dict(nonflashable=True,complete_application=False,strict_fp=True,variants=rows,
                    compiler=proof['compiler'],ordinary_settings_bytes=2048,bootloader_bytes=2048,profile_slot_bytes=5120)
        (out/'matrix.json').write_text(json.dumps(result,indent=2)+'\n')
        print('RESULT',name,proof['flash'],'Flash,',proof['bss_without_stack'],'BSS',flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('storage',type=Path);p.add_argument('upstream',type=Path);p.add_argument('out',type=Path);a=p.parse_args()
    run(a.storage.resolve(),a.upstream.resolve(),a.out)
