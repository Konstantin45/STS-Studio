"""Actual linked ARM BEGIN/80 blocks/FINISH auto-reset, with modeled FMC completion.

Usage: python test_reference_profile_write.py RELEASE SP4_SLOT
No peripheral timing, power-loss electrical behavior or Flash endurance claim.
"""
import contextlib,hashlib,io,json,runpy,struct,zlib
from pathlib import Path
from unicorn import UC_HOOK_MEM_READ,UC_HOOK_MEM_WRITE,UC_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_PC,UC_ARM_REG_SP

with contextlib.redirect_stdout(io.StringIO()):
    g=runpy.run_path(str(Path(__file__).with_name('test_reference_tx_completion.py')))
# runpy's returned dictionary is distinct from the function global dictionary.
g=g['request'].__globals__;m=g['m'];symbols=g['symbols']
BASE=0x08006400;END=0x08007800
programs=[];erases=[];reads=[];active=False;fmc_status=0;reset_seen=False

class Registers(dict):
    def get(self,a,default=0):
        global fmc_status
        if a==0x4002200c:
            value=fmc_status
            if value==1:fmc_status=32
            return value
        return super().get(a,default)
    def __setitem__(self,a,v):
        global fmc_status,reset_seen
        super().__setitem__(a,v)
        if a==0x48000028:super().__setitem__(0x48000014,self.get(0x48000014)&~v)
        if a==0x4002200c:fmc_status=0
        if a==0x40022010 and v==66:
            address=self.get(0x40022014)
            assert BASE<=address<END and address%1024==0
            assert not int.from_bytes(m.mem_read(0x48000014,4),'little')&64
            assert m.mem_read(symbols['profiles']+16,1)==b'\0'
            assert m.mem_read(symbols['bound'],1)==b'\0'
            erases.append(address);m.mem_write(address,b'\xff'*1024);fmc_status=1
        if a==0xe000ed0c and v==0x05fa0004:
            reset_seen=True;g['pause']=True
regs=Registers(g['regs']);g['regs']=regs

def memory(cpu,access,address,size,value,unused):
    global fmc_status
    if access==UC_MEM_WRITE and address==0x48000028:
        old=int.from_bytes(m.mem_read(0x48000014,4),'little')
        m.mem_write(0x48000014,struct.pack('<I',old&~value))
    if BASE<=address<END:
        if access==UC_MEM_WRITE: # UC_MEM_WRITE
            assert size==2 and not int.from_bytes(m.mem_read(0x48000014,4),'little')&64
            assert regs.get(0x40022010)==1
            assert m.mem_read(symbols['bound'],1)==b'\0'
            old=int.from_bytes(m.mem_read(address,2),'little')
            assert old&value==value
            programs.append((address,value));fmc_status=1
        elif active:reads.append((address,size))
m.hook_add(UC_HOOK_MEM_READ|UC_HOOK_MEM_WRITE,memory)

def command(data):
    reply=g['request'](3,b'\xa2'+data,6)
    # The UART-only fixture does not service I2C; its sensor alarm is allowed.
    assert not reply[4]&0x40,reply.hex()

def reboot():
    regs.clear();g.update(pause=False,ready=False,irq_active=False,ticks=0)
    m.mem_write(0x20000000,bytes(4096));m.reg_write(UC_ARM_REG_SP,0x20001000)
    m.emu_start(symbols['Reset_Handler']|1,0,count=2000000)
    assert g['ready']

def status():return g['request'](2,b'\xa1\x20',38)[5:-1]

original=bytes(m.mem_read(BASE,5120));target=bytearray(original)
struct.pack_into('<I',target,4,struct.unpack_from('<I',target,4)[0]+1)
struct.pack_into('<I',target,5112,zlib.crc32(target[:5112]))
# BEGIN also clears a pending ordinary register command; ACTION cannot replay it.
assert g['request'](3,b'\x37\0',6)[4]==0
assert g['request'](4,b'\x07\x05',6)[4]==0
m.mem_write(0x48000014,struct.pack('<I',64))
active=True;command(b'SP4\1')
assert len(erases)==5 and not m.mem_read(symbols['profiles']+16,1)[0]
assert not int.from_bytes(m.mem_read(0x48000014,4),'little')&64
assert g['request'](5,b'',6)[4]==0
command(b'SP4\2'+struct.pack('<H',0)+target[:64])
assert not reads,reads[:4]
# Simulate reset after a partial save: the unchanged coldboot CRC/marker path
# rejects it, and native STOP plus another BEGIN remain reachable.
active=False;reboot();assert not status()[26]
assert not g['request'](3,b'\x28\0',6)[4]&0x40
active=True;command(b'SP4\1')
start=len(programs)
for offset in range(0,5118,64):
    command(b'SP4\2'+struct.pack('<H',offset)+target[offset:min(offset+64,5118)])
    assert m.mem_read(BASE+5118,2)==b'\xff\xff'
assert len(programs)-start==2559
before=(len(programs),len(erases))
assert g['request'](4,b'\xa2SP4\1',6)[4]&0x40
body=b'\xfe\x07\x03\xa2SP4\1'
packet=b'\xff\xff'+body+bytes([~sum(body)&255])
count=len(g['replies'])
for byte in packet:g['rx'][:]=[byte];g['interrupt']()
g['pause']=False;m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=20000)
assert len(g['replies'])==count
for bad in (b'SP4\2\1\0\0\0',b'SP4\2\xfc\x13\0\0\0\0',b'SP4\2\0\0\0',b'SP4\1\0'):
    assert g['request'](3,b'\xa2'+bad,6)[4]&64
assert (len(programs),len(erases))==before
assert not g['request'](3,b'\x28\0',6)[4]&0x40
# Reply level0 must not suppress FINISH ACK or its deferred reset.
# Change already validated RAM reply level without adding an unrelated native save.
m.mem_write(symbols['native']+16,b'\0')
command(b'SP4\3');active=False
assert programs[-1]==(BASE+5118,0x5a3c)
assert bytes(m.mem_read(BASE,5120))==bytes(target)
assert not m.mem_read(symbols['profiles']+16,1)[0]
assert not reads,reads[:4]
assert not reset_seen # TC acknowledged; foreground performs RESET next.
g['pause']=False;m.emu_start(m.reg_read(UC_ARM_REG_PC)|1,0,count=100000)
assert reset_seen
reboot();after=status()
assert after[26]==1 and struct.unpack_from('<I',after,16)[0]==struct.unpack_from('<I',target,4)[0]
assert bytes(m.mem_read(BASE,5120))==bytes(target)
print(json.dumps(dict(elf_sha256=hashlib.sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),
    passed=['BEGIN_gate_off_unbind','five_fixed_pages','80_blocks_then_last_marker','no_save_flash_reads',
            'bounds_staged_broadcast_no_write','staged_command_cleared','STOP_available','partial_reset_invalid_recoverable',
            'FINISH_auto_reset_after_ACK_even_R8zero','unchanged_coldboot_CRC_accepts_exact_slot'],
    scope='Actual linked ARM with modeled FMC BUSY/END and UART; no hardware or electrical timing proof'),indent=2))
