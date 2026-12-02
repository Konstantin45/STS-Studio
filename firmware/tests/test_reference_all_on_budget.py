"""Full ARM foreground + acquisition IRQs + one-byte UART RX timing model.

Usage: python THIS RELEASE PERFORMANCE_ONLY_SLOT ACQUISITION_TEST OUT [CPI] [BUS_HZ]
Reuses the maintained acquisition MMIO model; never writes a device. CPI is an
explicit sensitivity assumption, not a measurement of Cortex-M4/Flash cycles.
"""
import collections
import hashlib
import heapq
import json
import struct
import subprocess
import sys
from pathlib import Path
from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.arm_const import *

release, slot, acquisition, output = map(Path, sys.argv[1:5])
cpi = int(sys.argv[5]) if len(sys.argv) > 5 else 2
bus_hz = int(sys.argv[6]) if len(sys.argv) > 6 else 400000
assert cpi > 0 and bus_hz in (200000, 400000)
identity = hashlib.sha256((release / 'sts3215-reference.elf').read_bytes()).hexdigest()
original_check = subprocess.check_output
def nm(command, **kwargs):
    if command[0] == 'arm-none-eabi-nm' and (release / 'symbols.txt').exists():
        return '\n'.join(' '.join((f[0], f[2], f[3])) for line in
            (release / 'symbols.txt').read_text().splitlines() if len(f := line.split()) == 4)
    return original_check(command, **kwargs)
subprocess.check_output = nm
argv = sys.argv
sys.argv = [str(acquisition), str(release), str(slot)]
h = {'__file__': str(acquisition), '__name__': 'acquisition_fixture'}
try:
    exec(compile(acquisition.read_text().split('# Start on an exact 125us tick.')[0],
                 str(acquisition), 'exec'), h)
finally:
    subprocess.check_output = original_check
    sys.argv = argv
g, m, symbols, registers = (h[k] for k in ('g', 'm', 's', 'r'))
get, put = h['get'], h['put']
g['pause'] = False
g['irq_active'] = True  # Our scheduler, not the old fixture hook, owns stopping.
g['rx'].clear()
g['replies'].clear()
h['events'].clear()
cycles = h['now'] * 8
start = h['now']
pending = set()
active = []
instruction_counts = collections.Counter()
irq_counts = collections.Counter()
irq_max = collections.Counter()
maximum_masked = masked = 0
minimum_sp = 0x20001000
core_entries = []
board_samples = []
core_costs = []
core_call = None
rx_bytes = rx_dropped = overruns = 0
frames = []
responses = []
tx_busy_until = 0
stop_reason = None
end_tick = start + 600000  # 100 ms including released warm-up and actual ARM.
event_read, event_write = h['read'], h['write']
event_later = h['later']
def bus_later(dt, kind, value=0):
    event_later(dt * (400000 // bus_hz) if dt in (135, 270) else dt, kind, value)
h['later'] = bus_later
loop_function = next(v for k, v in symbols.items() if 'createThread' in k and '_FUN' in k)

def schedule(at, kind, value=0):
    h['serial'] += 1
    heapq.heappush(h['events'], (at, h['serial'], kind, value))

def gpio(cpu, access, address, size, value, user):
    previous = int.from_bytes(cpu.mem_read(0x48000014, 4), 'little')
    cpu.mem_write(0x48000014, struct.pack('<I', (previous | (value & 65535)) & ~(value >> 16)))
m.hook_add(UC_HOOK_MEM_WRITE, gpio, begin=0x48000018, end=0x4800001b)

def read(cpu, offset, size, base):
    if base + offset == 0x4001244c and registers.get(0x40012434, 3) == 4:
        return 1280  # 8.0 V, within the saved native 4.0..14.0 V limits.
    return event_read(cpu, offset, size, base)

def write(cpu, offset, size, value, base):
    global tx_busy_until
    address = base + offset
    event_write(cpu, offset, size, value, base)
    if address == 0x40020044 and value == 0x91:
        packet = g['replies'][-1]
        responses.append({'tick': h['now'], 'hex': packet.hex()})
        tx_busy_until = h['now'] + len(packet) * 60
        schedule(tx_busy_until, 'tx_done')
    g['pause'] = False

for base, size in ((0x40000000, 0x30000), (0xe000e000, 4096), (0x42248000, 4096)):
    m.mem_unmap(base, size)
    m.mmio_map(base, size, read, base, write, base)

def hardware():
    global rx_bytes, rx_dropped, overruns
    while h['events'] and h['events'][0][0] <= h['now']:
        when, _, kind, value = heapq.heappop(h['events'])
        if kind == 'timer':
            pending.add('timer')
            schedule(when + 750, 'timer')
        elif kind == 'stop':
            registers[0x40005400] &= ~0x200
            registers[0x40005418] = 0
        elif kind == 'tx_done':
            registers[0x40020048] = 0
            registers[0x4000441c] = registers.get(0x4000441c, 0) | 0x40
        elif kind == 'uart':
            rx_bytes += 1
            if not registers.get(0x40004400, 0) & 4:
                rx_dropped += 1
            elif g['rx']:
                overruns += 1
                registers[0x4000441c] = registers.get(0x4000441c, 0) | 8
            else:
                g['rx'][:] = [value]
        elif kind == 'flag':
            registers[0x40005414] = value
        elif kind == 'rx':
            h['data'][:] = [2, 188] if value == 2 else [100 if get('encoder_i2c_arr', 5, 1) == 3 else 0]
            registers[0x40005414] = 4 if value == 2 else 64
            if value == 1:
                schedule(h['now'] + 12, 'stop')
        else:
            raise AssertionError(kind)
    ctl = registers.get(0x40004400, 0)
    if 'uart' not in active and (g['rx'] or (registers.get(0x4000441c, 0) & 0x4f and ctl & 0x40)):
        pending.add('uart')
    status = registers.get(0x40005414, 0)
    ien = registers.get(0x40005404, 0)
    if 'i2c' not in active and ien & 0x200 and (status & (1 | 2 | 4 | 0x700) or (status & 64 and ien & 0x400)):
        pending.add('i2c')

priorities = {'uart': 1, 'timer': 2, 'i2c': 2}
addresses = {'uart': symbols['USART1_IRQHandler'],
             'timer': symbols['TIMER0_BRK_UP_TRG_COM_IRQHandler'],
             'i2c': symbols['I2C0_ER_IRQHandler']}

def next_irq():
    if m.reg_read(UC_ARM_REG_PRIMASK):
        return None
    level = priorities[active[-1]] if active else 255
    eligible = [name for name in pending if priorities[name] < level]
    return min(eligible, key=lambda name: (priorities[name], name)) if eligible else None

def executed(cpu, address, size, unused):
    global cycles, maximum_masked, masked, stop_reason, minimum_sp, core_call
    h['now'] = cycles // 8
    hardware()
    if next_irq() is not None:
        stop_reason = 'irq'
        cpu.emu_stop()
        return
    if h['now'] >= end_tick:
        stop_reason = 'end'
        cpu.emu_stop()
        return
    instruction_counts[active[-1] if active else 'foreground'] += 1
    minimum_sp = min(minimum_sp, cpu.reg_read(UC_ARM_REG_SP))
    if cpu.reg_read(UC_ARM_REG_PRIMASK):
        masked += 1
        maximum_masked = max(maximum_masked, masked)
    else:
        masked = 0
    if address == loop_function:
        assert core_call is None
        core_call = (cpu.reg_read(UC_ARM_REG_LR) & ~1, h['now'], instruction_counts['foreground'])
        core_entries.append(h['now'])
        board_samples.append({'tick': h['now'], 'loop_tick': get('loop_tick'),
                              'next_tick': get('next_tick'), 'faults': get('faults')})
    elif core_call and not active and address == core_call[0]:
        core_costs.append({'tick': core_call[1], 'elapsed_ticks_including_irqs': h['now'] - core_call[1],
                           'foreground_instructions': instruction_counts['foreground'] - core_call[2]})
        core_call = None
    cycles += cpi
m.hook_add(UC_HOOK_CODE, executed)

def run(until_return=False):
    global cycles, stop_reason
    while h['now'] < end_tick:
        name = next_irq()
        if name:
            pending.remove(name)
            context = m.context_save()
            active.append(name)
            irq_counts[name] += 1
            before = instruction_counts[name]
            cycles += 12  # Explicit ideal entry assumption, separate from body CPI.
            m.reg_write(UC_ARM_REG_SP, m.reg_read(UC_ARM_REG_SP) - 32)
            m.reg_write(UC_ARM_REG_LR, 0x08007ff1)
            m.reg_write(UC_ARM_REG_PC, addresses[name] | 1)
            run(True)
            irq_max[name] = max(irq_max[name], instruction_counts[name] - before)
            m.context_restore(context)
            active.pop()
            cycles += 12  # Explicit ideal return assumption; no tail-chain saving.
            continue
        stop_reason = None
        m.emu_start(m.reg_read(UC_ARM_REG_PC) | 1, 0x08007ff0 if until_return else 0, count=2000000)
        if until_return and m.reg_read(UC_ARM_REG_PC) == 0x08007ff0:
            return
        if stop_reason == 'end':
            return
        assert stop_reason == 'irq', (stop_reason, hex(m.reg_read(UC_ARM_REG_PC)))

def packet(at, opcode, data, label):
    body = bytes((1, len(data) + 2, opcode)) + data
    wire = b'\xff\xff' + body + bytes((~sum(body) & 255,))
    frames.append({'tick': at, 'label': label, 'bytes': len(wire)})
    for i, value in enumerate(wire):
        schedule(at + i * 60, 'uart', value)

# Only initial thermal/current readiness is seeded. All subsequent acquisitions,
# controller steps, ARM and bank transactions run the actual linked functions.
for name in ('current_tick', 'voltage_tick', 'temperature_tick'):
    put(name, start)
for name in ('current_valid', 'voltage_valid'):
    put(name, 1, n=1)
put('temperature_samples', 4, n=1)
put('temperature_filter', 32 << 8, n=2)
put('older_temperature', 1060, n=2)
put('previous_temperature', 1060, n=2)
put('servo_regs_arr', 0, 65, 1)
schedule(start, 'timer')
arm = b'ARM1' + bytes(range(12)) + struct.pack('<II4i3IH', 52, 1500000,
    -20000000, 20000000, -1000000, 1000000, 310, 18000, 18000, 300)
packet(start + 120000, 3, b'\xa4' + arm, 'ARM')
for sequence in range(1, 8):
    at = start + 180000 + (sequence - 1) * 60000
    direction = -1 if sequence % 2 else 1
    chars = bytearray(16)
    chars[3:9] = bytes((20, 20, 20, 2, 1, 8))
    chars[10] = 128
    ints = [round((700 + direction) * 32) & 65535, direction * 200 & 65535,
            direction * 64 & 65535] + [0] * 13
    payload = b'BC\1\0' + bytes(range(12)) + struct.pack('<IIIHHHH', sequence, 52, 1500000,
        65535, 65535, 7, sum(1 << i for i in (2, 3, 4, 5, 6, 7, 8, 10)))
    payload += struct.pack('<16H', *ints) + chars
    assert len(payload) == 84
    packet(at, 3, b'\xae' + payload, f'AE{sequence}')
    packet(at + 30000, 2, b'\xaf\x78', f'AF{sequence}')
run()
assert identity == hashlib.sha256((release / 'sts3215-reference.elf').read_bytes()).hexdigest()
intervals = [b - a for a, b in zip(core_entries, core_entries[1:])]
active_entries = [t for t in core_entries if t >= start + 180000]
active_intervals = [b - a for a, b in zip(active_entries, active_entries[1:])]
replies = [bytes.fromhex(v['hex']) for v in responses]
success = len(replies) == len(frames) and not rx_dropped and not overruns
protocol_errors = []
if success:
    if not all(sum(v[2:]) & 255 == 255 for v in replies): protocol_errors.append('checksum')
    if not (len(replies[0]) == 6 and replies[0][4] == 0): protocol_errors.append('ARM rejected')
    for sequence in range(1, 8):
        ae, af = replies[2 * sequence - 1:2 * sequence + 1]
        if not (len(ae) == len(af) == 126 and ae == af): protocol_errors.append(f'AE/AF {sequence}')
        if not (ae[5:9] == b'SR\1\0' and int.from_bytes(ae[9:13], 'little') == sequence): protocol_errors.append(f'SR {sequence}')
    if get('faults') or get('source_bank', 204): protocol_errors.append('latched fault')
success = success and not protocol_errors
result = dict(elf_sha256=identity, slot_sha256=hashlib.sha256(slot.read_bytes()).hexdigest(),
    acquisition_model_sha256=hashlib.sha256(acquisition.read_bytes()).hexdigest(), bus_hz=bus_hz,
    body_cycles_per_instruction_assumption=cpi, exception_entry_return_assumed_cycles=24,
    elapsed_ms=(h['now'] - start) / 6000, passed=success, protocol_errors=protocol_errors, received_bytes=rx_bytes,
    rx_dropped_while_tx=rx_dropped, rx_overruns=overruns, frames=frames, responses=responses,
    instructions=dict(instruction_counts), irq_calls=dict(irq_counts), irq_max_instructions=dict(irq_max),
    max_continuous_primask_instructions=maximum_masked, core_steps=len(core_entries),
    max_core_entry_interval_ticks=max(intervals, default=0),
    max_active_core_entry_interval_ticks=max(active_intervals, default=0),
    max_active_due_lateness_ticks=max(((v['loop_tick']-(v['next_tick']-3600)) & 0xffffffff
        for v in board_samples if v['tick'] >= start+180000), default=0),
    minimum_sp=hex(minimum_sp), stack_bytes_from_top=0x20001000-minimum_sp,
    core_costs=core_costs, board_faults=get('faults'),
    source_faults=get('source_bank', 204), motor_count=get('motor'), motor_errors=get('motor', 4),
    output_count=get('stock'), output_errors=get('stock', 4), core_samples=board_samples,
    scope='Actual full ARM main/core/IRQs with explicit I2C events and 1Mbps single-byte RX. '
          'Synthetic all-on performance profile; no physical plant. Constant-CPI sensitivity '
          'model excludes Flash/bus wait variation and is NOT hardware deadline qualification.')
output.parent.mkdir(parents=True, exist_ok=True)
output.write_text(json.dumps(result, indent=2) + '\n')
print(json.dumps({k: v for k, v in result.items() if k not in ('frames', 'responses', 'core_samples', 'core_costs')}, indent=2))
