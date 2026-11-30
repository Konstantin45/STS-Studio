"""Compare compact validation with a supplied immutable earlier firmware ELF."""
import argparse,struct,subprocess
from pathlib import Path
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_SP,UC_ARM_REG_LR,UC_ARM_REG_PC
p=argparse.ArgumentParser(description=__doc__);p.add_argument('reference',type=Path);p.add_argument('candidate',type=Path);args=p.parse_args()
class Firmware:
    def __init__(self,path):
        self.symbols={}
        for line in subprocess.check_output(['arm-none-eabi-nm',str(path/'sts3215-f6p6.elf')],text=True).splitlines():
            f=line.split()
            if len(f)==3:self.symbols[f[2]]=int(f[0],16)
        self.m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
        self.m.mem_map(0x08000000,32768);self.m.mem_map(0x20000000,4096)
        self.m.mem_write(0x08000000,(path/'sts3215-f6p6.bin').read_bytes())
    def call(self,name,data,second=0):
        m=self.m;m.mem_write(0x20000000,bytes(data))
        m.reg_write(UC_ARM_REG_R0,0x20000000);m.reg_write(UC_ARM_REG_R1,second)
        m.reg_write(UC_ARM_REG_SP,0x20001000);m.reg_write(UC_ARM_REG_LR,0x08006ff1)
        m.emu_start(self.symbols[name]|1,0x08006ff0,count=20000)
        assert m.reg_read(UC_ARM_REG_PC)==0x08006ff0
        return m.reg_read(UC_ARM_REG_R0)
a,b=Firmware(args.reference),Firmware(args.candidate)
count=0
def compare(data,size):
    global count
    x,y=a.call('coefficients_ok',data,size),b.call('coefficients_ok',data,size)
    assert x==y,(size,bytes(data).hex(),x,y)
    count+=1
for size,version in ((264,1),(272,2),(424,3),(446,4)):
    base=bytearray(size);base[:8]=bytes((version,1,6,12,5,12,0,0))
    if size>=272:base[264:266]=bytes((4,2))
    if size==446:base[424:446]=struct.pack('<4H8B3H',1600,6400,100,256,45,60,0,20,10,10,0,0,16000,1000,100)
    assert a.call('coefficients_ok',base,size)==1
    fields=[0,1,2,3,4,5,6,7]
    if size>=272:fields+=list(range(264,272))
    if size>=424:fields+=[400,416,417,418,419,420,421,422,423]
    if size==446:fields+=list(range(424,446))
    for field in fields:
        for value in range(256):
            data=bytearray(base);data[field]=value;compare(data,size)
    if size==446:
        # Same changed byte limits under every feature combination, plus all
        # 16-bit coefficient boundaries with fully enabled observer/FF/backlash.
        for flags in range(256):
            data=bytearray(base);data[7]=flags;compare(data,size)
        for field in (424,426,428,430,440,442,444):
            for value in (0,1,31,32,33,60,61,100,255,256,2048,2049,4095,4096,8192,8193,32767,32768,65535):
                data=bytearray(base);data[7]=241;struct.pack_into('<H',data,field,value);compare(data,size)
for tag in range(256):
    page=bytearray(36);page[7]=tag
    assert a.call('page_size',page)==b.call('page_size',page)
print(f'PASS {count} compiled coefficient comparisons and all256 schema tags; allbyte limits, feature flags and word boundaries agree.')
