"""Actual ARM UART completion, including delayed idle TC and immediate requests.

Usage: python test_reference_tx_completion.py RELEASE SP4_SLOT
Clock/ADC readiness, DMA progress and peripheral TC events are explicit models;
this does not establish electrical timing or the cause of a hardware failure.
"""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_LR

release = Path(sys.argv[1])
slot = Path(sys.argv[2]).read_bytes()
image = (release / 'sts3215-reference.bin').read_bytes()
symbols = {}
for row in subprocess.check_output(
        ['arm-none-eabi-nm', str(release / 'sts3215-reference.elf')], text=True).splitlines():
    fields = row.split()
    if len(fields) == 3:
        symbols[fields[2]] = int(fields[0], 16)

m = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
for address, size in ((0x08000000, 32768), (0x20000000, 4096),
                      (0x48000000, 4096), (0x1ffff000, 4096)):
    m.mem_map(address, size)
m.mem_write(0x08000000, image)
m.mem_write(0x08006400, slot)
uid = bytes(range(12))
m.mem_write(0x1ffff7ac, uid)
regs, rx, replies = {}, [], []
ticks = 0
pause = False
ready = False
irq_active = False


def read(cpu, offset, size, base):
    global ticks
    address = base + offset
    value = regs.get(address, 0)
    if address == 0xe000e018:
        ticks += 10
        value = (-ticks) & 0xffffff
    if address == 0x40021000 and value & (1 << 24):
        value |= 1 << 25
    if address == 0x40021004 and value & 3 == 2:
        value |= 8
    if address == 0x40012408:
        value &= ~12
    if address == 0x4000441c:
        value = 0x80 | (value & 0x40) | (0x20 if rx else 0)
    if address == 0x40004424:
        value = rx.pop(0) if rx else 0
    return value & ((1 << (size * 8)) - 1)


def write(cpu, offset, size, value, base):
    global pause, ready
    address = base + offset
    previous = regs.get(address, 0)
    regs[address] = value
    if address == 0x40004420 and value & 0x40:
        regs[0x4000441c] = regs.get(0x4000441c, 0) & ~0x40
    if address == 0x40003000 and value == 0xcccc and not ready:
        ready = pause = True
    if address == 0x40020044 and value == 0x91:
        assert regs[0x40004400] & 8
        assert regs[0x4002004c] == 0x40004428
        replies.append(bytes(m.mem_read(regs[0x40020050], regs[0x40020048])))
        # Modeled TE-idle event occurs after ICR, before TCIE is armed.
        regs[0x4000441c] = regs.get(0x4000441c, 0) | 0x40
    if address == 0x40004400 and value & 0x40 and not previous & 0x40:
        pause = True


def executed(cpu, address, size, unused):
    assert address != symbols['Default_Handler']
    if pause and not irq_active:
        cpu.emu_stop()


for base, size in ((0x40000000, 0x30000), (0xe000e000, 4096)):
    m.mmio_map(base, size, read, base, write, base)
m.hook_add(UC_HOOK_CODE, executed)
m.reg_write(UC_ARM_REG_SP, 0x20001000)
m.emu_start(symbols['Reset_Handler'] | 1, 0, count=2000000)
assert ready
irq = int.from_bytes(m.mem_read(0x08000000 + (16 + 28) * 4, 4), 'little')
assert irq == symbols['USART1_IRQHandler'] | 1


def interrupt():
    global irq_active
    saved = m.context_save()
    irq_active = True
    m.reg_write(UC_ARM_REG_LR, 0x08007ff1)
    m.emu_start(irq, 0x08007ff0, count=20000)
    assert m.reg_read(UC_ARM_REG_PC) == 0x08007ff0
    m.context_restore(saved)
    irq_active = False


def request(opcode, data, expected):
    global pause
    body = bytes([1, len(data) + 2, opcode]) + data
    packet = b'\xff\xff' + body + bytes([~sum(body) & 255])
    # Deliberately receive the whole next frame before foreground tx_done work.
    for byte in packet:
        rx[:] = [byte]
        interrupt()
        assert not rx
    previous = len(replies)
    pause = False
    m.emu_start(m.reg_read(UC_ARM_REG_PC) | 1, 0, count=2000000)
    assert pause and len(replies) == previous + 1, hex(m.reg_read(UC_ARM_REG_PC))
    reply = replies[-1]
    assert len(reply) == expected and sum(reply[2:]) & 255 == 255
    assert regs[0x40004400] & 0x40
    for remaining in (len(reply), 1):
        regs[0x40020048] = remaining
        regs[0x4000441c] |= 0x40
        interrupt()
        assert regs[0x40004400] & 8, 'Premature TC disabled TE with DMA bytes pending'
        assert regs[0x40004400] & 0x40, 'Premature TC disabled completion interrupt'
        assert not regs[0x40004400] & 4, 'Premature TC enabled RX during TX'
        assert not regs[0x4000441c] & 0x40, 'Uncleared premature TC causes IRQ storm'
    regs[0x40020048] = 0
    regs[0x4000441c] |= 0x40
    interrupt()
    assert not regs[0x40004400] & (8 | 0x40)
    assert regs[0x40004400] & 4
    assert not regs[0x4000441c] & 0x40
    return reply


first = request(2, b'\xa0\x2c', 50)
assert first[5:9] == b'FW1\0' and first[9:21] == uid
request(3, b'\xa2SP4\x07\x00\x00\x78', 6)
request(2, b'\xa1\x20', 38)
flash = request(2, b'\xa3\x78', 126)
assert flash[5:-1] == image[:120]
assert request(2, b'\xa0\x2c', 50) == first
print(json.dumps(dict(
    elf_sha256=hashlib.sha256((release / 'sts3215-reference.elf').read_bytes()).hexdigest(),
    bootstrap_sha256=hashlib.sha256(slot).hexdigest(),
    response_bytes=list(map(len, replies)), delayed_tc_events=2 * len(replies),
    final_tc_events=len(replies), full_flash_payload_matches=True,
    scope='Actual ARM reset/parser/UART IRQ; modeled readiness, DMA count and delayed/final TC; no electrical timing'),
    indent=2))
