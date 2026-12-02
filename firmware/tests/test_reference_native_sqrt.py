"""Compare the actual ARM newlib wrapper/core used by the native planner.

Usage: python test_reference_native_sqrt.py BASELINE_RELEASE CANDIDATE_RELEASE OUT
The directories contain sts3215-reference.elf and symbols.txt. No hardware.
"""
import hashlib,json,random,struct,sys
from pathlib import Path
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_R0,UC_ARM_REG_SP,UC_ARM_REG_LR,UC_ARM_REG_PC,UC_ARM_REG_XPSR

baseline,candidate,out=map(Path,sys.argv[1:])

def load(directory):
    data=(directory/'sts3215-reference.elf').read_bytes()
    m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
    m.mem_map(0x08000000,0x10000);m.mem_map(0x20000000,0x10000)
    ph=struct.unpack_from('<I',data,28)[0];size,count=struct.unpack_from('<HH',data,42)
    for i in range(count):
        typ,offset,address,_,file_size,memory_size,_,_=struct.unpack_from('<8I',data,ph+i*size)
        if typ==1 and memory_size:m.mem_write(address,data[offset:offset+file_size]+bytes(memory_size-file_size))
    symbols={p[-1]:int(p[0],16) for line in (directory/'symbols.txt').read_text().splitlines() if len(p:=line.split())>=3}
    def call(name,bits):
        m.reg_write(UC_ARM_REG_XPSR,0x01000000);m.reg_write(UC_ARM_REG_SP,0x20001000)
        m.reg_write(UC_ARM_REG_LR,0x0800f001);m.reg_write(UC_ARM_REG_R0,bits)
        m.emu_start(symbols[name]|1,0x0800f000,count=5000)
        assert m.reg_read(UC_ARM_REG_PC)==0x0800f000
        return m.reg_read(UC_ARM_REG_R0)
    return call,symbols,hashlib.sha256(data).hexdigest()

old,_,old_hash=load(baseline)
new,new_symbols,new_hash=load(candidate)
values=[0,1,0x7fffff,0x800000,0x3f800000,0x40000000,0x7f7fffff,0x7f800000,0x80000000,
        0x7fc00000,0xffc00000,0x7f800001,0xff800001]
rng=random.Random(517)
values += [rng.randrange(0x80000000) for _ in range(4096)]
for bits in values:
    a,b=old('sqrtf',bits),new('__ieee754_sqrtf',bits)
    assert a==b,(hex(bits),hex(a),hex(b))
assert '__errno' not in new_symbols and '_impure_data' not in new_symbols
proof=dict(scope='Actual ARM native sqrt wrapper/core parity; no hardware.',cases=len(values),mismatches=0,
    baseline_elf_sha256=old_hash,candidate_elf_sha256=new_hash,
    domain='2*accel*fabsf(remaining), accel=uint8*100*fabsf(output_scaling)*16: nonnegative or NaN.',
    limitation='Pinned newlib internal symbol; negative finite inputs are outside this call domain.')
out.write_text(json.dumps(proof,indent=2)+'\n')
print('PASS',len(values),'bit-identical native sqrt results; errno state absent')
