"""Exact source setup fixtures for the full-image experiment; no device I/O."""
from pathlib import Path
import argparse,hashlib,json,struct,sys

HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3];sys.path.insert(0,str(ROOT))
from host.servoproject_bootstrap import bootstrap_profile
from host import servoproject_profile as codec
from research.servoproject_runtime.experiments.precomputed_setup.compare import Core,gain_bytes


def generate(build,out):
    out.mkdir(parents=True,exist_ok=True)
    manifest=dict(nonflashable=True,accepted_for_hardware=False,
        original_body_bytes=4844,extended_body_bytes=4892,setup_offset=4844,setup_format='<10fIi',
        calculator_elf_sha256=hashlib.sha256((build/'reference/trace/NONFLASHABLE-cpp-core.elf').read_bytes()).hexdigest(),
        calculator_symbols_sha256=hashlib.sha256((build/'reference/trace/symbols.txt').read_bytes()).hexdigest(),cases=[])
    for direction in (1,-1):
        name='positive' if direction>0 else 'negative'
        body,provenance=bootstrap_profile(maximum_velocity=2000,chain_id='11'*16,output_direction=direction)
        initial=codec.decode(body)['initial_gains']
        changed=dict(inertia=1.5,velocity_speed=200,filter_speed=1600,
            position_speed=50,outer_speed=30,outer_velocity_gain=7,backlash_size=3)
        machine=Core(build/'reference/trace',body)
        assert machine.initialize(direction*2048,4096/345)
        first,second=machine.derive(initial),machine.derive(changed)
        assert first is not None and second is not None and len(first)==len(second)==48 and first!=second
        extended=body+first
        assert len(extended)==4892 and extended[:4844]==body
        loaded=Core(build/'loaded/trace',body)
        assert loaded.prepare(initial,first) and loaded.initialize(direction*2048,4096/345)
        assert loaded.prepare(changed,second)
        files={'body4844.bin':body,'initial48.bin':first,'extended4892.bin':extended,'changed60.bin':gain_bytes(changed)+second}
        metadata={}
        for suffix,data in files.items():
            path=out/(name+'-'+suffix);path.write_bytes(data)
            metadata[suffix]=dict(file=path.name,bytes=len(data),sha256=hashlib.sha256(data).hexdigest(),crc32=codec.crc32(data))
        manifest['cases'].append(dict(direction=direction,provenance=provenance,files=metadata,
            initial_gains=initial,changed_gains=changed,initial48_hex=first.hex(),changed48_hex=second.hex(),
            initial_values=struct.unpack('<10fIi',first),changed_values=struct.unpack('<10fIi',second)))
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(dict(output=str(out),calculator_elf_sha256=manifest['calculator_elf_sha256'],cases=len(manifest['cases'])),indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('build',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();generate(a.build.resolve(),a.out.resolve())
