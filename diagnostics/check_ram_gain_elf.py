"""Actual compiled A0/ARM/MOVE/STOP RAM semantics; takes a firmware build directory.

Requires the same Unicorn/arm-none-eabi-nm environment as firmware tests.
No serial port is opened.
"""
import json
import struct
from pathlib import Path

root=Path(__file__).resolve().parents[1]
fixture=root/'firmware/tests/test_native_feedback_frame.py'
scope={'__name__':'ram_gain_elf','__file__':str(fixture)}
exec(fixture.read_text().split('families=')[0],scope)
globals().update({key:value for key,value in scope.items() if not key.startswith('__')})
image=bytes.fromhex(json.loads((root/'calibration/tests/data/holding_profile_gen19.json').read_text())['payload_hex'])
profile_at=0x08006900
m.mem_write(profile_at,image)
flash=bytes(m.mem_read(0x08000000,32768))

def read(address,size):
    assert call('reg_read',address,scratch,size)==size
    return bytes(m.mem_read(scratch,size))

def settings(kp):
    packet=bytes((68,1,1,6,kp,5,12,100))
    m.mem_write(scratch,packet)
    assert call('reg_write',0xa0,scratch,len(packet))==len(packet)
    return packet[2:]

def motion(packet,state):
    uart=s['motor_ctrl_arr']
    m.mem_write(uart+0x85,b'\xa5'+packet)
    m.mem_write(uart+0x105,bytes((len(packet)+1,1,0,1,3)))
    m.mem_write(sr+8,b'\0')
    call('uart_dispatch',uart)
    status=read(0xa5,32)
    assert status[:4]==b'SM\1\0' and status[10]==state,status.hex()

for kp in (12,24):
    reset(zero=85);call('dual_load_profile',profile_at)
    publish(2613,1_000_000)
    m.mem_write(s['motor'],struct.pack('<4I',20,0,1_000_000,3000))
    m.mem_write(s['warm'],b'\x10')
    expected=settings(kp)
    token=4000+kp
    motion(b'\1'+struct.pack('<I',token)+bytes(12)+struct.pack('<HHB',2515,2539,120),1)
    for packet,state in ((b'\2'+struct.pack('<IHhH',token,1,-1,64),2),
                         (b'\4'+struct.pack('<IH',token,2),2),
                         (b'\5'+struct.pack('<I',token),4)):
        df=read(0xa0,42)
        assert df[4:9]+df[36:37]==expected
        assert read(0xa8,24)[4]==133
        motion(packet,state)
    df=read(0xa0,42)
    assert df[4:9]+df[36:37]==expected and m.mem_read(sr+40,1)==b'\0'
    baseline=settings(12)
    df=read(0xa0,42)
    assert df[4:9]+df[36:37]==baseline
    assert bytes(m.mem_read(0x08000000,32768))==flash
print('PASS actual ARM A0 override persists through ordinary ARM/MOVE/KEEPALIVE/STOP, restores original6/12/5; features/maps/flash unchanged forboth12/24.')
