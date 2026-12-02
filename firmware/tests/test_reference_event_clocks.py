"""Actual linked ARM validation of retained event clocks versus fresh samples."""
import argparse,json,struct,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from research.servoproject_sts.timing_core import ArmImage
from unicorn.arm_const import UC_ARM_REG_R0

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('release',type=Path);p.add_argument('--expect-bug',action='store_true');a=p.parse_args()
x=ArmImage(a.release,'sts3215-reference.elf');m=x.uc
state,snapshot=0x20010000,0x20010200
rows=[]

def inspect(now,pwm=0,applied=0,sequence=0,change=None):
    bank=bytearray(232)
    struct.pack_into('<12s4I',bank,0,bytes(range(12)),1,6000000,3600,600000)
    struct.pack_into('<4i3IH2x',bank,28,-10000,10000,-4096,8192,500,18000,18000,120)
    struct.pack_into('<I',bank,220,now)
    words=[1,now-100,now,now-200,now-300,sequence,pwm,1,1,applied,sequence,1,0,0,now-100]
    if change:words[change[0]]=change[1]
    raw=struct.pack('<15I3i4Hh3B3x',*[v&0xffffffff for v in words],1234,2611,100,1234,2611,7,0,0,1,1,0)
    assert len(raw)==88
    m.mem_write(state,bytes(bank));m.mem_write(snapshot,raw)
    x.call('inspect',state,snapshot,now)
    return m.reg_read(UC_ARM_REG_R0)

for now in (0x7fffffff,0x80000000,0x80001000,0xfffffff0,0x20):
    for pwm,applied,sequence in ((0,0,0),(42,73,9)):
        faults=inspect(now,pwm,applied,sequence)
        old=((now-pwm)&0xffffffff)>=0x80000000 or ((now-100-applied)&0xffffffff)>=0x80000000
        expected=128 if a.expect_bug and old else 0
        assert faults==expected,(hex(now),pwm,applied,sequence,faults,expected)
        rows.append(dict(now=now,pwm_tick=pwm,applied_tick=applied,sequence=sequence,faults=faults))
# Isolate the two event mistakes; a nonzero sequence does not make an old event fresh.
for pwm,applied in ((0,0x80001000-200),(0x80001000-200,0)):
    assert inspect(0x80001000,pwm,applied,7)==(128 if a.expect_bug else 0)
# Current loop/acquisition clocks keep their existing ordering/freshness checks.
for index,expected in ((1,128),(2,128),(3,2),(4,2),(14,4)):
    assert inspect(100000,90000,90000,1,(index,100001))&expected,(index,expected)
assert inspect(100000,90000,90000,1,(3,81999))&2
assert inspect(100000,90000,90000,1,(14,81999))&4
print(json.dumps(dict(elf_sha256=x.elf_sha256,negative_control=a.expect_bug,cases=rows,
    independently_old_events=2,freshness_rejections=7,
    half_wrap_seconds=2**31/6000000,
    scope='Actual full-image ARM inspect; explicit fresh sensor/current/loop clocks and retained events; no hardware timing'),indent=2))
