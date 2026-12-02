"""Actual full-ELF memory correctness and instruction counts; no hardware time."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from research.servoproject_sts.timing_core import ArmImage
from unicorn import UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_R0

SOURCE,DEST,SIZE=0x20010000,0x20018000,8192
COUNTS=(0,1,2,3,4,7,8,9,15,16,17,31,32,33,63,64,65,119,120,121,255,256,257,511,512,1025,4892,5120)


def signed(value):return value if value<0x80000000 else value-0x100000000
def sign(value):return (value>0)-(value<0)


def load(directory,measure=False):
    proof=json.loads((directory/'proof.json').read_text())
    machine=ArmImage(directory,'NONFLASHABLE-full-setup.elf')
    assert machine.elf_sha256==proof['elf_sha256']
    for address in (SOURCE-4096,SOURCE+SIZE,DEST-4096,DEST+SIZE):
        machine.uc.mem_unmap(address,4096)
    if measure:
        # Install once before translation: Unicorn may retain blocks compiled
        # without a later-added code hook and silently omit their instructions.
        machine.instructions=[0]
        def executed(*unused):machine.instructions[0]+=1
        machine.uc.hook_add(UC_HOOK_CODE,executed)
    return machine


def call(machine,name,*args,count=False):
    before=machine.instructions[0] if count else 0
    machine.call(name,*args)
    instructions=machine.instructions[0]-before if count else 0
    return machine.uc.reg_read(UC_ARM_REG_R0),instructions


def check_memory(machine):
    cases=dict(memcpy=0,memset=0,memcmp=0,guard_boundaries=0)
    source=bytes((i*73+128)&255 for i in range(SIZE))
    blank=b'\xa5'*SIZE
    for n in COUNTS:
        for a in range(4):
            for b in range(4):
                start,end=32+a,32+b
                machine.uc.mem_write(SOURCE,source);machine.uc.mem_write(DEST,blank)
                result,_=call(machine,'memcpy',DEST+end,SOURCE+start,n)
                assert result==DEST+end
                assert bytes(machine.uc.mem_read(DEST,SIZE))==blank[:end]+source[start:start+n]+blank[end+n:]
                assert bytes(machine.uc.mem_read(SOURCE,SIZE))==source
                cases['memcpy']+=1
                for mismatch in (None,0,n//2,n-1) if n else (None,):
                    second=bytearray(blank);second[end:end+n]=source[start:start+n]
                    if mismatch is not None:second[end+mismatch]^=0x80
                    machine.uc.mem_write(DEST,bytes(second))
                    result,_=call(machine,'memcmp',SOURCE+start,DEST+end,n)
                    expected=sign((source[start:start+n]>second[end:end+n])-(source[start:start+n]<second[end:end+n]))
                    assert sign(signed(result))==expected,(n,a,b,mismatch,result)
                    assert bytes(machine.uc.mem_read(SOURCE,SIZE))==source
                    assert bytes(machine.uc.mem_read(DEST,SIZE))==bytes(second)
                    cases['memcmp']+=1
            for value in (0,0x80,0x1ff,0xffffffff):
                end=32+a;machine.uc.mem_write(DEST,blank)
                result,_=call(machine,'memset',DEST+end,value,n)
                assert result==DEST+end
                assert bytes(machine.uc.mem_read(DEST,SIZE))==blank[:end]+bytes([value&255])*n+blank[end+n:]
                cases['memset']+=1
        # One-past-end zero-count pointers and guarded first/last-byte accesses.
        for start in (0,SIZE-n):
            for end in (0,SIZE-n):
                machine.uc.mem_write(SOURCE,source);machine.uc.mem_write(DEST,blank)
                assert call(machine,'memcpy',DEST+end,SOURCE+start,n)[0]==DEST+end
                assert bytes(machine.uc.mem_read(DEST,SIZE))==blank[:end]+source[start:start+n]+blank[end+n:]
                assert call(machine,'memcmp',SOURCE+start,DEST+end,n)[0]==0
                assert call(machine,'memset',DEST+end,0xff,n)[0]==DEST+end
                assert bytes(machine.uc.mem_read(DEST,SIZE))==blank[:end]+b'\xff'*n+blank[end+n:]
                cases['guard_boundaries']+=3
    for a,b in ((0x7f,0x80),(0x80,0x7f),(0xff,0),(0,0xff)):
        machine.uc.mem_write(SOURCE,bytes([a]));machine.uc.mem_write(DEST,bytes([b]))
        assert sign(signed(call(machine,'memcmp',SOURCE,DEST,1)[0]))==sign(a-b)
        cases['memcmp']+=1
    return cases


def memory_counts(machine):
    result={}
    for n in (0,4,12,32,48,84,120,256,4892,5120):
        for alignment in (0,1):
            a,b=SOURCE+alignment,DEST+alignment
            machine.uc.mem_write(SOURCE,b'\x80'*SIZE);machine.uc.mem_write(DEST,b'\x80'*SIZE)
            for name,args in (('memcpy',(b,a,n)),('memset',(b,0x80,n)),('memcmp_equal',(a,b,n))):
                _,count=call(machine,name.split('_')[0],*args,count=True)
                assert count>0,'Instruction instrumentation omitted an executed function'
                result[f'{name}:{n}:alignment{alignment}']=count
    return result


def operations(machine):
    """Actual linked bank router/status with deterministic frozen-device bytes."""
    s=machine.symbols
    uid=bytes(range(12));generation=19;crc=0x12345678
    machine.uc.mem_write(0x08100004,struct.pack('<I',generation))
    machine.uc.mem_write(s['profiles'],struct.pack('<I12sB3xI',0x08100000,uid,1,crc))
    machine.uc.mem_write(s['router'],struct.pack('<6I',s['source_bank'],s['native'],s['parser'],0,
                                                s['extension_read']|1,s['extension_write']|1))
    bank=bytearray(232)
    struct.pack_into('<12s4I',bank,0,uid,generation,6000000,3600,6000000)
    frozen=bytes((i*37+11)&255 for i in range(120));bank[68:188]=frozen
    bank[224]=bank[225]=1
    machine.uc.mem_write(s['source_bank'],bytes(bank))
    rows={}
    for label,address,n in (('profile_status',0xa1,32),('bank_descriptor',0xad,40),
                             ('bank_frozen',0xaf,120),('bank_no_receipt',0xaf,120)):
        if label=='bank_no_receipt':machine.uc.mem_write(s['source_bank']+225,b'\0')
        machine.uc.mem_write(DEST,b'\xa5'*128)
        result,count=call(machine,'read_bank',s['router'],address,DEST,n,count=True)
        assert result==n
        raw=bytes(machine.uc.mem_read(DEST,n))
        assert bytes(machine.uc.mem_read(DEST+n,128-n))==b'\xa5'*(128-n)
        if label=='profile_status':
            assert raw==struct.pack('<4s12sIIHBBHH',b'SP4\0',uid,generation,crc,0,1,0,4892,64)
        elif label=='bank_descriptor':
            assert raw==struct.pack('<4s12s4IHHI',b'SB\1\0',uid,generation,6000000,3600,6000000,84,120,7)
        elif label=='bank_frozen':assert raw==frozen
        else:assert raw==b'SR\1\7'+struct.pack('<II',0,generation)+bytes(108)
        rows[label]=dict(instructions=count,bytes=raw.hex())
    # The physical snapshot memset has the same88-byte size before binding.
    # Reproduce its real caller's outer IRQ lock without inventing sensor health.
    machine.uc.mem_map(0x48000000,4096);machine.uc.mem_map(0xe000e000,4096)
    key,_=call(machine,'board_lock',0)
    try:
        _,count=call(machine,'board_snapshot',0,DEST,count=True)
    finally:call(machine,'board_unlock',0,key)
    raw=bytes(machine.uc.mem_read(DEST,88))
    assert raw[82:85]==b'\0\1\1'  # invalid current, released, unbound inhibit
    rows['unbound_released_board_snapshot_under_irq_lock']=dict(instructions=count,bytes=raw.hex())
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline',type=Path);parser.add_argument('candidate',type=Path)
    parser.add_argument('output',type=Path);args=parser.parse_args()
    report={}
    for name,directory in (('baseline',args.baseline),('candidate',args.candidate)):
        machine=load(directory)
        correctness=check_memory(machine)
        measured=load(directory,measure=True)
        report[name]=dict(elf_sha256=machine.elf_sha256,correctness=correctness,
                          memory_instructions=memory_counts(measured),operations=operations(measured))
    assert report['baseline']['correctness']==report['candidate']['correctness']
    for name,row in report['baseline']['operations'].items():
        assert row['bytes']==report['candidate']['operations'][name]['bytes'],name
    paths=[json.loads((directory/'path-check.json').read_text()) for directory in (args.baseline,args.candidate)]
    trace=bytearray()
    for name,path in zip(('baseline','candidate'),paths):
        assert path['passed'] and path['full_elf_sha256']==report[name]['elf_sha256']
    for before,after in zip(paths[0]['cases'],paths[1]['cases']):
        assert before['direction']==after['direction'] and before['body_sha256']==after['body_sha256']
        assert before['source_bank_and_diagnostics_trace']==after['source_bank_and_diagnostics_trace']
        assert len(before['source_bank_and_diagnostics_trace'])==6
        for row in before['source_bank_and_diagnostics_trace']:trace.extend(bytes.fromhex(row))
    assert len(trace)==912
    report['short_source_trace']=dict(matched_bytes=len(trace),sha256=hashlib.sha256(trace).hexdigest(),
        baseline_fixture_sha256=paths[0]['fixture_elf_sha256'],candidate_fixture_sha256=paths[1]['fixture_elf_sha256'])
    key='unbound_released_board_snapshot_under_irq_lock'
    report['two_released_snapshot_instruction_delta']=2*(report['candidate']['operations'][key]['instructions']-report['baseline']['operations'][key]['instructions'])
    report['not_verified']=['full accepted AE critical section','UART/I2C electrical timing','hardware execution time']
    report['passed']=True
    report['scope']='Actual linked ARM functions; nonoverlapping memcpy only. Counts are executed instructions, not cycles or hardware microseconds. Bank reads use explicit frozen data and do not emulate acquisition or UART.'
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({name:{key:value for key,value in row.items() if key!='memory_instructions'}
                      for name,row in report.items() if isinstance(row,dict)},indent=2))


if __name__=='__main__':main()
