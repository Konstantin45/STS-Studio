"""Actual full ARM A5 request/response, without a source ARM or control restart.

Usage: python test_reference_paired_snapshot.py RELEASE SP4_SLOT
Peripheral readiness/clock and acquisition publications are explicit inputs.
The existing I2C fixture separately tests complete publication and failed reads.
"""
import contextlib,hashlib,io,json,runpy,struct
from pathlib import Path
from unicorn import UC_HOOK_CODE

with contextlib.redirect_stdout(io.StringIO()):
    fixture=runpy.run_path(str(Path(__file__).with_name('test_reference_tx_completion.py')))
g=fixture['request'].__globals__;m=g['m'];s=g['symbols']
manifest=json.loads((g['release']/'manifest.json').read_text())
for name in ('sts3215-reference.bin','sts3215-reference.elf'):
    assert hashlib.sha256((g['release']/name).read_bytes()).hexdigest()==manifest['artifacts'][name]['sha256']

def put(name,value,offset=0,size=4):
    m.mem_write(s[name]+offset,(value&((1<<(8*size))-1)).to_bytes(size,'little'))

# Prevent unrelated automatic boot bind in this read-only endpoint fixture.
put('profile_bound',1,size=1)
forbidden={s[n] for n in ('board_bind','board_unbind','sp_cpp_init','board_receive_bank') if n in s}
def no_control(cpu,address,size,user):
    assert address not in forbidden,'A5 restarted or commanded the source controller'
m.hook_add(UC_HOOK_CODE,no_control)
before=bytes(m.mem_read(s['source_bank'],16))
records=[]
for motor_count,output_count in ((0,0),(9,0),(9,4),(0,4)):
    put('motor',motor_count);put('motor',101,8)
    put('stock',output_count);put('stock',77,8)
    put('total_motor',-1234567);put('paired_output',4095,size=2)
    packet=g['request'](2,b'\xa5\x14',26)
    assert packet[4]==0
    values=struct.unpack('<IIiIHH',packet[5:-1])
    now,mt,position,ot,raw,flags=values
    assert (mt,position,ot,raw,flags)==(101,-1234567,77,4095,bool(motor_count)|(bool(output_count)<<1))
    assert now>=mt
    records.append(values)
# Stale acquisitions retain their original ticks rather than being restamped.
assert records[-1][0]>records[-2][0] and records[-1][1:5]==records[-2][1:5]
assert g['request'](2,b'\xa5\x13',6)[4]&0x40
assert g['request'](3,b'\xa5\x00',6)[4]&0x40
assert bytes(m.mem_read(s['source_bank'],16))==before
identity=g['request'](2,b'\xa0\x2c',50)[5:-1]
assert identity[:16]==b'FW1\0'+g['uid']
assert identity[16:32].hex()==manifest['build_id']
assert identity[32:]==manifest['version'].encode().ljust(12,b'\0')
print(json.dumps(dict(version=manifest['version'],build_id=manifest['build_id'],
    records=records,flags='sample acquired, freshness remains in original timestamps',
    no_arm_or_rebind=True,identity_exact=True,scope='Full ARM UART with modeled peripherals; no hardware timing')))
