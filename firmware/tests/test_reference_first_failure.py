"""Actual UART error payload preserves the exact first inspect input."""
import contextlib,io,json,runpy,struct
from pathlib import Path

with contextlib.redirect_stdout(io.StringIO()):
    result=runpy.run_path(str(Path(__file__).with_name('test_reference_uart_arm.py')))
failures=result['first_failures']
assert [f['first_mask'] for f in failures]==[128,4]
for f in failures:
    snapshot=bytes.fromhex(f['snapshot'])
    assert len(snapshot)==88
    if f['extension']=='FD2':assert f['temperature_observation']==400|(4095<<12)|(40<<24)
    if f['first_mask']==128:
        assert struct.unpack_from('<I',snapshot,84)[0]==128
    else:
        assert struct.unpack_from('<i',snapshot,68)[0]==1000
m,s,g=result['m'],result['symbols'],result['g']
before=g['request'](2,b'\xaf\x78',126)
g['ticks']+=100000
assert g['request'](3,b'\x28\0',6)[4]==0
after=g['request'](2,b'\xaf\x78',126)
assert before[21:-1]==after[21:-1], 'STOP/read refreshed the first failure'
assert struct.unpack_from('<I',after,17)[0]==(4|512)
assert struct.unpack_from('<I',after,117)[0]==4
print(json.dumps(dict(first_failures=failures,later_stop_and_read_preserve_sample=True,
    elf_sha256=result['hashlib'].sha256((g['release']/'sts3215-reference.elf').read_bytes()).hexdigest(),
    scope='Actual ARM inspect inputs and UART inline/AF receipts; modeled fresh sensors/ADC, no hardware'),indent=2))
