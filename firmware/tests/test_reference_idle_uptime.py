"""Replay actual UART ARM/AE/AF above half-wrap without inventing PWM edges."""
from pathlib import Path
import json,struct,sys

target=Path(__file__).with_name('test_reference_uart_arm.py')
source=target.read_text()
old=",'pwm_changed_at'";assert source.count(old)==1
source=source.replace(old,'')
old='fresh(None,0,0,None)\npayload='
assert source.count(old)==1
source=source.replace(old,"g['ticks']=0x80002000;u32('cycles',0x80002000)\nfresh(None,0,0,None)\npayload=")
env={'__file__':str(target),'__name__':'__main__'}
if '--expect-bug' in sys.argv:
    try:exec(compile(source,str(target),'exec'),env)
    except AssertionError:
        assert env['reply'][4]==0x40
        m,s=env['m'],env['symbols']
        assert struct.unpack('<I',m.mem_read(s['source_bank']+204,4))[0]==128
        print(json.dumps(dict(negative_control=True,arm_status=64,source_faults=128,uptime_ticks=0x80002000)))
    else:raise AssertionError('Old image unexpectedly accepted stale event clocks')
else:
    exec(compile(source,str(target),'exec'),env)
    for receipt in env['receipts']:
        raw=bytes.fromhex(receipt)
        assert struct.unpack_from('<I',raw,40)[0]==0,'Invented PWM edge time'
        assert struct.unpack_from('<I',raw,112)[0]==0,'Invented reference event time'
