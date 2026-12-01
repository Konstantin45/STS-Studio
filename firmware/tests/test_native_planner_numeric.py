"""Run native UART speed/acceleration boundaries on the compiled ARM planner.

Usage: python test_native_planner_numeric.py BUILD [--expect-overflow]
The optional flag reproduces the pre-fix failure on an unmodified 0.4.7 image.
"""
import struct,subprocess,sys
from pathlib import Path
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS
from unicorn.arm_const import *
build=Path(sys.argv[1]); sy={}
for line in subprocess.check_output(['arm-none-eabi-nm',str(build/'sts3215-f6p6.elf')],text=True).splitlines():
 p=line.split()
 if len(p)==3:sy[p[2]]=int(p[0],16)
m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
for a,n in [(0x08000000,32768),(0x20000000,4096),(0x40005000,4096),(0x48000000,4096),(0xe000e000,4096),(0x40012000,8192),(0x1ffff000,4096),(0x40022000,4096)]:m.mem_map(a,n)
m.mem_write(0x08000000,(build/'sts3215-f6p6.bin').read_bytes())
m.mem_write(sy['_sdata'],bytes(m.mem_read(sy['_sidata'],sy['_edata']-sy['_sdata'])))
end=0x08006ff0;scratch=0x20000c40;sr=sy['servo_regs_arr'];pid=sy['pid_state_arr'];pc=sy['pwm_ctrl_arr'];motor=sy['motor_ctrl_arr']
assert pid % 8 == 0, 'Native int64 planner fields require an explicitly aligned base'
def call(n,*args):
 for r,v in zip([UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2],args):m.reg_write(r,v&0xffffffff)
 m.reg_write(UC_ARM_REG_SP,0x20001000);m.reg_write(UC_ARM_REG_LR,end|1)
 m.emu_start(sy[n]|1,end,count=200000)
 assert m.reg_read(UC_ARM_REG_PC)==end,n
 return m.reg_read(UC_ARM_REG_R0)
def put(a,v):m.mem_write(a,struct.pack('<I',v&0xffffffff))
def val(a):return struct.unpack('<i',m.mem_read(a,4))[0]
def wr(a,data):
 p=bytearray(129);p[0]=a;p[1:1+len(data)]=data;p[128]=1+len(data)
 m.mem_write(scratch,bytes(p));r=call('handle_write',motor,scratch)
 assert r==len(data),(a,r)
 call('pid_compute',pid)
def pos():return struct.unpack('<q',m.mem_read(pid+24,8))[0]

call('servo_defaults_init');call('usart1_baud_init',pc)
put(motor,sy['motor_calibrate_vtable']);m.mem_write(sr+55,b'\1')
initial=bytes(m.mem_read(0x20000000,4096))
legacy='--expect-overflow' in sys.argv
assert m.mem_read(sr+84,1)==bytes([150]) and val(pc+40)==75000 and val(pc+44)==50
# Both directions enter through the real UART WRITE callback and cached native
# rate/acceleration handlers. No impossible planner speed is injected here.
for direction in (-1,1):
 m.mem_write(0x20000000,initial)
 start=0 if direction>0 else 4095
 put(pc+8,start);put(sy['encoder_ctrl_arr']+4,start)
 call('position_pid_reset',pid)
 wr(41,bytes([100]));wr(46,struct.pack('<H',5000))
 wr(42,struct.pack('<H',4095-start))
 assert val(pid+8)==100 and val(pid+16)==50000
 for _ in range(500):call('position_motion_guard',pid)
 assert val(pid+12)==direction*50000
 wr(41,bytes([1]));before=pos()
 call('position_motion_guard',pid)
 expected=direction*(50000 if legacy else 49999)
 assert val(pid+12)==expected and pos()-before==expected
 print('Native WRITE direction',direction,'speed5000, accel100->1:',expected)
if legacy:
 print('Reproduced pre-fix lost braking through accepted native writes.');sys.exit()

# Exact signed truncation across every native acceleration magnitude, including
# opposite signs/zero and a brake distance larger than BOTH 32-bit ranges.
# The final value also covers the R83*R82*10 native minimum-rate floor.
def brake(accel,speed):
 call('motion_braking_distance',0,accel,speed)
 bits=m.reg_read(UC_ARM_REG_R0)|(m.reg_read(UC_ARM_REG_R1)<<32)
 return bits-(1<<64) if bits&(1<<63) else bits
checks=0
for speed in (0,1,500,800,32500,40950,46340,46341,50000,75000,127500,650250):
 for magnitude in (*range(256),65025):
  for sign in (-1,1):
   accel=sign*magnitude;v=sign*speed
   q=speed//magnitude if magnitude else 0
   expected=sign*(q*(2*speed-(q+1)*magnitude)//2) if magnitude else 0
   assert brake(accel,v)==expected,(accel,v,expected,brake(accel,v))
   assert brake(accel,-v)==0
   checks+=2
assert brake(1,127500)==8128061250
assert brake(-1,-127500)==-8128061250
print('Exact native braking values checked:',checks)

# Keep the full brake width when comparing against a legal multi-turn frame.
# The highest configured native cap is R84=255 ->127500 sub-counts per step;
# a +/- 8.2e9 sub-count remaining distance fits the existing +/-8388607 goals.
# Exercise both sides of that boundary, including both legacy profile branches.
for direction in (-1,1):
 for reset in (0,1):
  for offset in (-1,0,1):
   m.mem_write(0x20000000,initial);m.mem_write(sr+40,b'\1')
   put(pc+36,0)
   state=bytearray(44)
   struct.pack_into('<iii',state,8,1,direction*127500,127500)
   struct.pack_into('<qq',state,24,0,direction*(8128061250+offset))
   state[40]=reset;m.mem_write(pid,bytes(state))
   call('position_motion_guard',pid)
   expected=direction*(127499 if offset<=0 else 127500)
   assert val(pid+12)==expected,(direction,reset,offset,val(pid+12),expected)
print('64-bit remaining-distance comparisons passed in both directions and profile branches.')
