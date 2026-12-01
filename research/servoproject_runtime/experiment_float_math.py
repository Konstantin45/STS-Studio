"""Bounded NONFLASHABLE experiment. Never changes vendor/default sources.

Only five exp/log/sqrt call names in a generated DCServo.cpp copy change.
This intentionally changes numerical behavior; it is not source equivalence.
"""
from pathlib import Path
import argparse,hashlib,json,re,shutil,subprocess,sys
import cpp_application,cpp_storage,lean_link

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def float_copy(base,out,includes,proof_name,command_key,elf_name,round_cycle=False):
    base=base.resolve();out=out.resolve();shutil.copytree(base,out,dirs_exist_ok=True)
    source=out/'source/Control/DCServo.cpp';before=source.read_text()
    after,count=re.subn(r'\b(exp|log|sqrt)(\s*\()',lambda m:m[1]+'f'+m[2],before)
    assert count==5
    if round_cycle:
        needle='round(getCycleTime() / 0.0002f)'
        assert after.count(needle)==1
        after=after.replace(needle,'roundf(getCycleTime() / 0.0002f)')
        count+=1
    source.write_text(after)
    proof=json.loads((out/proof_name).read_text())
    old_command=proof[command_key];old_objects=proof['objects']
    flags=old_command[1:old_command.index(old_objects[0])]
    command=[arg.replace(str(base),str(out)) for arg in old_command]
    include_flags=[arg.replace(str(base/'source'),str(out/'source')) for arg in includes]
    subprocess.run(['arm-none-eabi-g++',*flags,*include_flags,'-c',str(source),'-o',str(out/'DCServo.o')],check=True)
    subprocess.run(command,check=True)
    elf=out/elf_name
    (out/'symbols.txt').write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    proof['objects']=[s.replace(str(base),str(out)) for s in old_objects]
    proof[command_key]=command;proof['elf_sha256']=sha(elf)
    proof['original_source_cpp_unchanged']=False
    proof['experimental_math_override']={'calls':count,'before_sha256':hashlib.sha256(before.encode()).hexdigest(),
        'after_sha256':hashlib.sha256(after.encode()).hexdigest(),
        'change':'exp/log/sqrt -> expf/logf/sqrtf'+('; cycle round -> roundf' if round_cycle else '')+'; all other expressions unchanged'}
    (out/proof_name).write_text(json.dumps(proof,indent=2)+'\n')
    return proof

def libraries(directory):
    elf=directory/'NONFLASHABLE-lean-components.elf'
    text=subprocess.check_output(['arm-none-eabi-nm','-S','-C',str(elf)],text=True)
    pattern=re.compile(r'(__aeabi_d|__aeabi_[fiu]2d|__aeabi_d2|__.*df[23]|__ieee754_(?:exp|log|sqrt)|\b(?:expf?|logf?|sqrtf?|roundf?)\b)')
    return [line for line in text.splitlines() if pattern.search(line)]

def main(storage,oracle,out,revision,reuse_links=False):
    storage=storage.resolve();oracle=oracle.resolve();out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    baseline=out/'baseline-core';candidate=out/'float-core'
    if not reuse_links:
        cpp_application.build(storage,HERE/'upstream',baseline,variant='oz-release-one')
        lean_link.build(baseline,out/'baseline-link',variant='oz-release-one')
        includes=json.loads((storage/'include-paths.json').read_text())
        includes=[x.replace(str(storage/'source'),str(baseline/'source')) for x in includes]
        float_copy(baseline,candidate,includes,'core-proof.json','command','NONFLASHABLE-cpp-core.elf')
        lean_link.build(candidate,out/'float-link',variant='oz-release-one')
    result={'declared_source_revision':revision,
            'nonflashable':True,'complete_application':False,'math_equivalent':False}
    for name in ('baseline','float'):
        directory=out/(name+'-link');proof=json.loads((directory/'lean-proof.json').read_text())
        result[name]={key:proof[key] for key in ('flash','text','data','bss_without_stack','elf_sha256','missing')}
        result[name]['double_and_transcendental_symbols']=libraries(directory)
    result['saved_flash']=result['baseline']['flash']-result['float']['flash']
    (out/'size-comparison.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2),flush=True)
    # Same source fixture and strict flags, independent original ARM reference.
    base_storage=out/'baseline-storage'
    cpp_storage.build(oracle,base_storage,normal_optimization=True,variant='oz-release-one')
    float_copy(base_storage,out/'float-storage',json.loads((base_storage/'include-paths.json').read_text()),
               'storage-proof.json','link','NONFLASHABLE-upstream-oracle.elf')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('storage',type=Path);p.add_argument('oracle',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--revision',required=True);p.add_argument('--reuse-links',action='store_true');a=p.parse_args()
    main(a.storage,a.oracle,a.out,a.revision,a.reuse_links)
