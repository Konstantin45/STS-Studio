"""Inject UART commands at every IRQ-enabled boundary in compiled foreground code."""
import argparse
import struct
import subprocess
import zlib
from pathlib import Path

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_READ
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
    UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_SP, UC_ARM_REG_PRIMASK, UC_ARM_REG_XPSR)

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("build", type=Path)
parser.add_argument("--expect-race", action="store_true")
args = parser.parse_args()
symbols = {}
for line in subprocess.check_output(["arm-none-eabi-nm", str(args.build / "sts3215-f6p6.elf")], text=True).splitlines():
    fields = line.split()
    if len(fields) == 3:
        symbols[fields[2]] = int(fields[0], 16)
m = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
regions = [(0x08000000, 32768), (0x20000000, 4096), (0x40005000, 4096),
           (0x48000000, 4096), (0xe000e000, 4096), (0x40012000, 4096), (0x1ffff000, 4096), (0x40022000, 4096)]
for base, size in regions:
    m.mem_map(base, size)
m.mem_write(0x08000000, (args.build / "sts3215-f6p6.bin").read_bytes())
m.mem_write(symbols['_sdata'], bytes(m.mem_read(symbols['_sidata'], symbols['_edata'] - symbols['_sdata'])))
uid = bytes(range(12))
m.mem_write(0x1ffff7ac, uid)
scratch, sr = 0x20000c40, symbols['servo_regs_arr']
end = 0x08006ff0

def word(address, value):
    m.mem_write(address, struct.pack('<I', value & 0xffffffff))

def clock(now):
    word(symbols['cycles'], now)
    word(symbols['origin_counter'], 0)
    word(0xe000e018, (-now) & 0xffffff)

def ready(now, raw=500, errors=0):
    clock(now)
    for name in ('motor', 'stock'):
        m.mem_write(symbols[name], struct.pack('<4I', 100, errors, now, 3000))
    m.mem_write(symbols['paired_output'], struct.pack('<H', raw))

def call(name, *values, stack=0x20001000):
    # Cortex-M exception entry clears the interrupted Thumb IT state.
    m.reg_write(UC_ARM_REG_XPSR, m.reg_read(UC_ARM_REG_XPSR) & ~((3 << 25) | (63 << 10)))
    for reg, value in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2), values):
        m.reg_write(reg, value & 0xffffffff)
    m.reg_write(UC_ARM_REG_SP, stack)
    m.reg_write(UC_ARM_REG_LR, end | 1)
    m.emu_start(symbols[name] | 1, end, count=80000)
    return m.reg_read(UC_ARM_REG_R0)

def command(op, token, tail=b'', bank=0xa5):
    packet = bytes([op]) + struct.pack('<I', token) + tail
    state = symbols['motor_ctrl_arr']
    m.mem_write(state + 0x85, bytes([bank]) + packet)
    m.mem_write(state + 0x105, bytes([len(packet) + 1, 1, 0, 1, 3]))
    m.mem_write(sr + 8, b'\0')
    call('uart_dispatch', state, stack=0x20000e00)
    call('reg_read', 0xa5 if bank == 0xa5 else 0xa3, scratch, 32, stack=0x20000e00)
    return -1 if m.mem_read(scratch + 3, 1)[0] else len(packet)

def arm(token):
    return command(1, token, uid + struct.pack('<HHB', 470, 530, 60))

def status():
    assert call('reg_read', 0xa5, scratch, 32) == 32
    return bytes(m.mem_read(scratch, 32))

call('servo_defaults_init')
m.mem_write(sr + 9, struct.pack('<HH', 0, 4095))
m.mem_write(sr + 16, struct.pack('<H', 700))
m.mem_write(sr + 18, b'\x0c')
m.mem_write(sr + 48, struct.pack('<H', 120))
m.mem_write(sr + 55, b'\x01' + struct.pack('<H', 500))
# Profile activation publishes the actual tracked native coordinate. Keep the
# fixture's encoder/PWM state coherent with its R56 and accepted raw sample.
m.mem_write(symbols['encoder_ctrl_arr'],struct.pack('<9I',symbols['encoder_vtable'],500,0,500,500,500,1,500,0))
word(symbols['pwm_ctrl_arr']+8,500)
m.mem_write(sr + 33, b'\0'); m.mem_write(sr + 40, b'\0'); m.mem_write(sr + 64, bytes(2))
m.mem_write(symbols['pid_state_arr'], bytes(4))
now = 0xffff0000
ready(now)
assert arm(901) == 22, status().hex()
assert status()[10] == 1, (status().hex(), hex(m.reg_read(UC_ARM_REG_PC)))
initial = bytes(m.mem_read(0x20000000, 4096))
m.reg_write(UC_ARM_REG_PRIMASK, 0)

def restore():
    m.mem_write(0x20000000, initial)
    clock(now)
    m.reg_write(UC_ARM_REG_PRIMASK, 0)

trace = []
irq = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
for base, size in regions:
    irq.mem_map(base, size)
    irq.mem_write(base, bytes(m.mem_read(base, size)))
control = dict(record=True, target=None, count=0, kind=None, injected=False)
def record(machine, address, size, user):
    global m
    if control['record']:
        trace.append((address, machine.reg_read(UC_ARM_REG_PRIMASK)))
        return
    index = control['count']
    control['count'] += 1
    if index != control['target']:
        return
    assert not machine.reg_read(UC_ARM_REG_PRIMASK)
    control['injected'] = True
    # A separate CPU models exception entry/return without disturbing Unicorn's
    # foreground Thumb IT state. Both execute the exact ELF and share memory.
    for base, size in regions[1:]:
        irq.mem_write(base, bytes(machine.mem_read(base, size)))
    m = irq
    m.reg_write(UC_ARM_REG_PRIMASK, 0)
    clock((now + 147) & 0xffffffff)
    if control.get('action'):
        control['action']()
    elif control['kind'] == 'stop_arm':
        assert command(5, 901) == 5
        ready((now + 147) & 0xffffffff, raw=501, errors=1)
        assert arm(902) == 22
    else:
        op = 2 if control['kind'] == 'move' else 3
        assert command(op, 901, struct.pack('<HhH', 1, 12, 6 if op == 2 else 50)) == 11
    for base, size in regions[1:]:
        machine.mem_write(base, bytes(irq.mem_read(base, size)))
    m = machine
hook = m.hook_add(UC_HOOK_CODE, record)
m.ctl_remove_cache(0x08000000, 0x08006800)
call('motion_poll', now)
boundaries = [i for i, (_, mask) in enumerate(trace) if not mask]
assert boundaries, trace[:10]
failures = []
tested = 0
for kind in ('move', 'pulse', 'stop_arm'):
    for boundary in boundaries:
        restore()
        control.update(record=False, target=boundary, count=0, kind=kind, injected=False)
        call('motion_poll', now)
        assert control['injected'], (kind, boundary, control['count'])
        control['target'] = None
        assert m.reg_read(UC_ARM_REG_PC) == end
        expected, token = (1, 902) if kind == 'stop_arm' else (2 if kind == 'move' else 3, 901)
        st = status()
        good = st[10:12] == bytes([expected, 0]) and int.from_bytes(st[4:8], 'little') == token
        if good and kind == 'stop_arm':
            clock((now + 147 + 11999) & 0xffffffff)
            call('encoder_pwm_update')
            good = status()[10:12] == bytes([1, 0])
        if not good:
            failures.append((kind, boundary, hex(trace[boundary][0]), st.hex()))
        tested += 1
if args.expect_race:
    assert failures, 'The prior image did not reproduce the concurrency defect'
    print(f'REPRODUCED {len(failures)}/{tested} interrupt interleavings; first:', failures[:3])
else:
    assert not failures, failures[:5]
    longest = run = 0
    for _, mask in trace:
        run = run + 1 if mask else 0
        longest = max(longest, run)
    print(f'PASS {tested} UART interleavings, healthy poll mask {longest} instructions; no mixed state/torque, old error basis, raw origin or health deadline.')

if args.expect_race:
    raise SystemExit(0)

def longest_masked(rows):
    longest = run = 0
    for _, mask in rows:
        run = run + 1 if mask else 0
        longest = max(longest, run)
    return longest

def exercise(label, function, values, setup, interrupt, validate):
    """Every enabled instruction in a complete foreground invocation, not a C model."""
    control.update(record=False, target=None, action=None)
    restore()
    setup()
    ram = bytes(m.mem_read(0x20000000, 4096))
    trace.clear()
    control['record'] = True
    call(function, *values)
    control['record'] = False
    path = list(trace)
    enabled = [i for i, (_, mask) in enumerate(path) if not mask]
    for boundary in enabled:
        m.mem_write(0x20000000, ram)
        clock(now)
        m.reg_write(UC_ARM_REG_PRIMASK, 0)
        control.update(target=boundary, count=0, action=interrupt, injected=False)
        call(function, *values)
        assert control['injected'], (label, boundary)
        control['target'] = None
        validate()
    control['action'] = None
    print(f'PASS {label}: {len(enabled)} interrupt boundaries; longest mask {longest_masked(path)} instructions.')
    return path

def move():
    assert command(2, 901, struct.pack('<HhH', 1, 12, 6)) == 11

def stop():
    assert command(5, 901) == 5

def stopped():
    assert status()[10:12] == bytes([4, 1])
    assert m.mem_read(sr + 40, 1) == b'\0'
    assert m.mem_read(symbols['pid_state_arr'], 4) == bytes(4)

for mode, flag in ((0, 0), (3, 0), (1, 1), (4, 1), (2, 2)):
    def pending(mode=mode, flag=flag):
        move()
        m.mem_write(sr + 33, bytes([mode]))
        m.mem_write(symbols['pid_state_arr'], bytes(4))
        m.mem_write(symbols['pid_state_arr'] + flag, b'\1')
    exercise(f'pending native mode {mode} / STOP', 'pid_compute', (symbols['pid_state_arr'],), pending, stop, stopped)

# The timer can expire before the foreground ever consumes the accepted goal.
restore(); move()
clock((now + 250 * 6000) & 0xffffffff)
call('encoder_pwm_update')
assert status()[10:12] == bytes([4, 2])
call('pid_compute', symbols['pid_state_arr'])
assert m.mem_read(sr + 40, 1) == b'\0'
assert m.mem_read(symbols['pid_state_arr'], 4) == bytes(4)
print('PASS already-expired pending position command stays released.')

def stopped_then_arm():
    stop()
    ready((now + 147) & 0xffffffff, raw=501, errors=1)
    assert arm(902) == 22
    control['accepted_profile'] = bytes(m.mem_read(symbols['config'], 5))
    control['accepted_epoch'] = bytes(m.mem_read(symbols['profile_epoch'], 4))

def still_armed():
    st = status()
    assert st[10:12] == bytes([1, 0]) and int.from_bytes(st[4:8], 'little') == 902
    assert int.from_bytes(st[22:24], 'little') == 501
    assert m.mem_read(sr + 40, 1) == b'\0'
    assert bytes(m.mem_read(symbols['config'], 5)) == control['accepted_profile']
    assert bytes(m.mem_read(symbols['profile_epoch'], 4)) == control['accepted_epoch']

# Use the real PWM deadline ISR, with a later timer value, then keep that clock
# for the foreground restoration and the nested UART commands.
old_now = now
restore(); move()
now = (now + 250 * 6000) & 0xffffffff
ready(now); call('encoder_pwm_update')
expired_ram = bytes(m.mem_read(0x20000000, 4096))
def restore_expired():
    m.mem_write(0x20000000, expired_ram)
    clock(now)
exercise('expired cleanup / STOP + fresh ARM', 'motion_poll', (), restore_expired, stopped_then_arm, still_armed)
now = old_now

# Invalid native mode/torque and truly stale sensors must still stop the lease.
for field, value, reason in ((40, 1, 6), (33, 2, 6), (65, 1, 5)):
    restore(); m.mem_write(sr + field, bytes([value])); call('motion_poll')
    assert status()[10:12] == bytes([4, reason])
restore(); clock((now + 12001) & 0xffffffff); call('motion_poll')
assert status()[10:12] == bytes([4, 3])
print('PASS actual changed torque/mode, alarm and stale sensors still stop.')

def preview():
    stop()
    call('profile_boot')
    payload = bytes([1, 1, 6, 12, 0, 12, 0, 0]) + bytes(256)
    assert command(1, 1001, uid + struct.pack('<IHI', 0, len(payload), zlib.crc32(payload)), bank=0xa4) == 27
    for offset in range(0, len(payload), 32):
        chunk = struct.pack('<H', offset) + payload[offset:offset+32]
        assert command(2, 1001, chunk, bank=0xa4) == len(chunk) + 5
    assert command(3, 1001, bank=0xa4) == 5
    assert command(7, 1001, bank=0xa4) == 5
    assert m.mem_read(scratch + 22, 1)[0] & 8

def flash(machine, address, size, user):
    destination = machine.reg_read(UC_ARM_REG_R0)
    assert 0x08006800 <= destination < 0x08007000
    if address == symbols['flash_page_erase']:
        machine.mem_write(destination, b'\xff' * 1024)
    else:
        value = machine.reg_read(UC_ARM_REG_R1) & 65535
        machine.mem_write(destination, struct.pack('<H', value))
    machine.reg_write(UC_ARM_REG_PC, machine.reg_read(UC_ARM_REG_LR))
for name in ('flash_page_erase', 'flash_write_halfword'):
    m.hook_add(UC_HOOK_CODE, flash, begin=symbols[name], end=symbols[name])
m.hook_add(UC_HOOK_MEM_READ, lambda *unused: word(0x4002200c, 0), begin=0x4002200c, end=0x4002200f)
m.ctl_remove_cache(0x08000000, 0x08006800)

def expired_preview():
    global now
    preview()
    now = (int.from_bytes(m.mem_read(symbols['arm_by'], 4), 'little') + 1) & 0xffffffff
    ready(now)

exercise('preview timeout / fresh ARM', 'profile_poll', (), expired_preview, stopped_then_arm, still_armed)
now = old_now

def expired_preview_move():
    global now
    preview()
    assert arm(903) == 22
    assert command(2, 903, struct.pack('<HhH', 1, 12, 6)) == 11
    now = (now + 250 * 6000) & 0xffffffff
    ready(now); call('encoder_pwm_update')

exercise('expired cleanup with preview / STOP + ARM', 'motion_poll', (), expired_preview_move, stopped_then_arm, still_armed)
now = old_now

# Count all pending native flags together and the complete UART A5 transitions,
# including nested masks and profile restoration. No instruction timing is
# inferred from Unicorn; these are deterministic instruction path bounds.
measurements = {}
def measure(label, operation):
    trace.clear(); control.update(record=True, target=None, action=None)
    operation()
    control['record'] = False
    measurements[label] = longest_masked(trace)
    assert measurements[label] < 1000, (label, measurements[label])

restore(); stop(); ready(now)
measure('ARM', lambda: arm(904))
measure('MOVE', lambda: command(2, 904, struct.pack('<HhH', 1, 12, 6)))
m.mem_write(symbols['pid_state_arr'], b'\1\1\1\1')
measure('all pending native flags', lambda: call('pid_compute', symbols['pid_state_arr']))
measure('STOP', lambda: command(5, 904))
preview(); ready(now); assert arm(905) == 22
assert command(2, 905, struct.pack('<HhH', 1, 12, 6)) == 11
measure('STOP plus preview restore', lambda: command(5, 905))
print('Masked instruction counts:', measurements)

# Nested callers must never accidentally enable interrupts owned by their caller.
for function, values in (('motion_poll', ()), ('profile_poll', ()), ('pid_compute', (symbols['pid_state_arr'],))):
    restore(); m.reg_write(UC_ARM_REG_PRIMASK, 1)
    call(function, *values)
    assert m.reg_read(UC_ARM_REG_PRIMASK) == 1
print('PASS nested PRIMASK ownership preserved.')
