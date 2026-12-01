"""One extra NONFLASHABLE generated-source trial; no production math change."""
from pathlib import Path
import argparse
import json
from experiment_float_math import float_copy
import lean_link


def main(previous, storage_inputs, out):
    previous=previous.resolve();storage_inputs=storage_inputs.resolve();out=out.resolve()
    base=previous/'baseline-core';candidate=out/'float6-core'
    includes=json.loads((storage_inputs/'include-paths.json').read_text())
    includes=[x.replace(str(storage_inputs/'source'),str(base/'source')) for x in includes]
    float_copy(base,candidate,includes,'core-proof.json','command','NONFLASHABLE-cpp-core.elf',round_cycle=True)
    lean_link.build(candidate,out/'float6-link',variant='oz-release-one')
    base_storage=previous/'baseline-storage'
    float_copy(base_storage,out/'float6-storage',json.loads((base_storage/'include-paths.json').read_text()),
               'storage-proof.json','link','NONFLASHABLE-upstream-oracle.elf',round_cycle=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('previous',type=Path);parser.add_argument('storage_inputs',type=Path)
    parser.add_argument('out',type=Path);args=parser.parse_args()
    main(args.previous,args.storage_inputs,args.out)
