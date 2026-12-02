"""Rebuild only profile admission around the immutable original ARM calculator.

Run under the pinned ARM13.2.1 toolchain: THIS ORIGINAL_REFERENCE_DIRECTORY OUT.
The original object set must first reproduce the pinned ELF byte for byte.
"""
import hashlib
import json
from pathlib import Path
import subprocess
import sys

HERE=Path(__file__).resolve().parent
RUNTIME=HERE.parents[1]
sys.path.insert(0,str(RUNTIME))
from optimization_flags import c_flags

PINNED='1e2cbd3826a537343e7500a758f6e9cf63b0655b5b5d67b9626e05b3a867cc92'
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def build(base,out):
    base=base.resolve();out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    assert sha(base/'trace/NONFLASHABLE-cpp-core.elf')==PINNED
    proof=json.loads((base/'core-proof.json').read_text())
    flags=proof['command'][1:proof['command'].index(proof['objects'][0])]
    roots=proof['roots']+['sp_setup_export','sp_setup_derive','sp_setup_snapshot','sp_setup_replay','sp_setup_seed']
    objects=[base/'cpp_core.o',*[base/(p.stem+'.o')for p in sorted((base/'source/Control').glob('*.cpp'))],
        base/'CommunicationHandlers.o',base/'profile_validate.o',base/'cpp_core_fixture.o',base/'profile_store.o']
    def link(parts,destination):
        command=['arm-none-eabi-gcc',*flags,*map(str,parts),'-nostartfiles','-specs=nano.specs',
            '-Wl,--gc-sections','-Wl,-T,'+str(base/'NONFLASHABLE.ld'),*['-Wl,-u,'+r for r in roots],
            '-lm','-lnosys','-o',str(destination)]
        subprocess.run(command,check=True)
        return command
    baseline=out/'baseline-original.elf';link(objects,baseline)
    assert sha(baseline)==PINNED,'Original object set did not reproduce the pinned calculator.'
    obj=out/'profile_validate.o'
    command=['arm-none-eabi-gcc',*c_flags(flags),'-I'+str(base/'source'),
        '-c',str(RUNTIME/'profile_validate.c'),'-o',str(obj)]
    subprocess.run(command,check=True)
    changed=[obj if p.name=='profile_validate.o' else p for p in objects]
    elf=out/'NONFLASHABLE-cpp-core.elf';link_command=link(changed,elf)
    symbols=out/'symbols.txt'
    symbols.write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    result=dict(nonflashable=True,purpose='Original ARM setup calculator; uint16 monotone PWM admission.',
        original_elf_sha256=PINNED,baseline_reproduced=True,elf_sha256=sha(elf),symbols_sha256=sha(symbols),
        unchanged_objects={p.name:sha(p)for p in objects if p.name!='profile_validate.o'},
        validator_sha256=sha(RUNTIME/'profile_validate.c'),compile=command,link=link_command)
    (out/'calculator-proof.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))

if __name__=='__main__':build(*map(Path,sys.argv[1:3]))
