"""Exercise the released 0.4.10 telemetry contract, without device access."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_SP


ELF_SHA256 = '4860494fa4b18f85c0b1869910e93e6828535dc128d7c252bcb6593ee178bfa5'
BIN_SHA256 = 'dc3d5f937b5f77a704c9646c3e9ca13c109327b63cbf9bd1da652ad6d6b895c5'
BUILD_ID = 'a085fcfc1b56e6f412fffa194c7d310f'


def checked_image(path, expected):
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != expected:
        raise ValueError(f'{path}: not the pinned released 0.4.10 artifact')
    return data


def audit(elf):
    checked_image(elf, ELF_SHA256)
    binary = checked_image(elf.with_suffix('.bin'), BIN_SHA256)
    symbols = {}
    for line in subprocess.check_output(['arm-none-eabi-nm', str(elf)], text=True).splitlines():
        fields = line.split()
        if len(fields) == 3:
            symbols[fields[2]] = int(fields[0], 16)
    machine = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    for address, size in ((0x08000000, 32768), (0x20000000, 4096)):
        machine.mem_map(address, size)
    machine.mem_write(0x08000000, binary)
    machine.mem_write(symbols['_sdata'], bytes(machine.mem_read(
        symbols['_sidata'], symbols['_edata'] - symbols['_sdata'])))

    def call(name, argument):
        machine.reg_write(UC_ARM_REG_R0, argument)
        machine.reg_write(UC_ARM_REG_SP, 0x20001000)
        machine.reg_write(UC_ARM_REG_LR, 0x08006ff1)
        machine.emu_start(symbols[name] | 1, 0x08006ff0, count=10000)
        assert machine.reg_read(UC_ARM_REG_PC) == 0x08006ff0

    registers = symbols['servo_regs_arr']
    control = symbols['pwm_ctrl_arr']

    def signed(address, sign_bit=0x8000):
        value = int.from_bytes(machine.mem_read(registers + address, 2), 'little')
        return -(value & ~sign_bit) if value & sign_bit else value

    cases = []
    for sign in (-1, 1):
        for config in (0, 12):
            for mode in (0, 3):
                machine.mem_write(registers, bytes(88))
                machine.mem_write(registers + 18, bytes((config,)))
                machine.mem_write(registers + 30, b'\x01')
                machine.mem_write(registers + 33, bytes((mode,)))
                machine.mem_write(control, bytes(48))
                for offset, value in ((0, 400), (8, 405), (12, 401), (16, sign * 13)):
                    machine.mem_write(control + offset, struct.pack('<i', value))
                machine.mem_write(control + 4, struct.pack('<hh', sign * 7, sign * 11))
                machine.mem_write(control + 20, struct.pack('<h', sign * 18))
                call('pid_output_apply', control)
                result = dict(config=config, mode=mode, sign=sign,
                              r56=signed(56), r58=signed(58), r60=signed(60, 0x400),
                              r67=signed(67), r69=signed(69), r71=signed(71))
                scale = 50 if config & 4 else 1
                assert result['r58'] == sign * 7 * scale, result
                assert result['r60'] == sign * 11, result
                assert result['r69'] == sign * 18, result
                assert result['r71'] == sign * 13 * scale, result
                assert result['r56'] == (-5 if mode == 3 else 405), result
                assert result['r67'] == 401, result
                cases.append(result)

    # Execute the released command decoder and planner, not a Python velocity formula.
    state = symbols['pid_state_arr']
    motion_cases = []
    for divisor in (1, 50, 100):
        for sign in (-1, 1):
            machine.mem_write(registers, bytes(88))
            machine.mem_write(registers + 18, b'\x0c')
            machine.mem_write(registers + 30, b'\x01')
            machine.mem_write(registers + 33, b'\x03')
            machine.mem_write(registers + 42, struct.pack('<H', 100 | (0x8000 if sign < 0 else 0)))
            machine.mem_write(registers + 46, struct.pack('<H', 149))
            machine.mem_write(control, bytes(48))
            machine.mem_write(control, struct.pack('<i', 400))
            machine.mem_write(control + 40, struct.pack('<ii', 20000, divisor))
            machine.mem_write(state, bytes(64))
            machine.mem_write(state, b'\x01\x01')
            machine.mem_write(state + 24, struct.pack('<q', 4000000))
            call('pid_compute', state)
            command = struct.unpack('<i', machine.mem_read(control, 4))[0]
            assert command == 400 + sign * 100
            assert struct.unpack('<i', machine.mem_read(state + 16, 4))[0] == 1490
            call('position_motion_guard', state)
            raw_speed = struct.unpack('<i', machine.mem_read(control + 16, 4))[0]
            assert raw_speed == sign * (149 // divisor)
            call('pid_output_apply', control)
            assert signed(71) == sign * (149 // divisor) * 50
            assert machine.mem_read(state + 4, 1) == b'\x01'
            machine.mem_write(state, b'\x01')
            call('pid_compute', state)
            accumulated = struct.unpack('<i', machine.mem_read(control, 4))[0]
            assert accumulated == 400 + sign * 200
            # No position flag: a speed-only update leaves the accumulated goal intact.
            machine.mem_write(state + 1, b'\x01')
            call('pid_compute', state)
            assert struct.unpack('<i', machine.mem_read(control, 4))[0] == accumulated
            motion_cases.append(dict(divisor=divisor, sign=sign, command=command,
                                     accumulated=accumulated, r71=signed(71)))
    return dict(build_id=BUILD_ID, elf_sha256=ELF_SHA256, binary_sha256=BIN_SHA256,
                method='released ARM image with synthetic RAM inputs; no device access',
                cases=cases, motion_cases=motion_cases)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', type=Path, help='Pinned release ELF; matching .bin must be beside it')
    args = parser.parse_args()
    print(json.dumps(audit(args.elf), indent=2))
