"""Compare host profile validation with the supplied compiled ARM validator.

Usage: python firmware/tests/test_host_profile_validation.py BUILD_DIR
Requires Unicorn, host Python dependencies and arm-none-eabi-nm on PATH.
No device connection, firmware build or profile write is performed.
"""
import argparse
import hashlib
import struct
import subprocess
import sys
from pathlib import Path

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_SP

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "host"), str(ROOT)]
import profile_transactions as profiles


SCHEMA_BYTES = ((1, 264), (2, 272), (3, 424), (4, 446))
EXPECTED_CASES = 32729


def cases():
    """The fixed byte/word/flag boundaries from the independent 0.4.8 audit."""
    for schema, size in SCHEMA_BYTES:
        base = bytearray(size)
        base[:8] = bytes((schema, 1, 6, 12, 5, 12, 100, 0))
        if schema >= 2:
            base[264:266] = bytes((4, 2))
        if schema == 4:
            base[424:446] = struct.pack(
                "<4H8B3H", 1600, 6400, 100, 256, 45, 60, 0, 20, 10, 10, 0, 0, 16000, 1000, 100
            )
        fields = list(range(8))
        if schema >= 2:
            fields += list(range(264, 272))
        if schema >= 3:
            fields += list(range(400, 424))
        if schema == 4:
            fields += list(range(424, 446))
        for field in fields:
            for value in range(256):
                data = bytearray(base)
                data[field] = value
                yield f"schema {schema}, byte {field}={value}", data
        if schema >= 3:
            for left in (-128, -127, -1, 0, 1, 126, 127):
                for right in (-128, -127, -1, 0, 1, 126, 127):
                    data = bytearray(base)
                    data[7] = 4
                    struct.pack_into("<bb", data, 272, left, right)
                    yield f"schema {schema}, signed output knots {left},{right}", data
        if schema == 4:
            for flags in range(256):
                data = bytearray(base)
                data[7] = flags
                yield f"schema 4, flags {flags}", data
            for field in (424, 426, 428, 430, 440, 442, 444):
                for value in (0, 1, 31, 32, 60, 61, 255, 256, 2048, 2049, 4095, 4096,
                              8192, 8193, 32767, 32768, 65535):
                    data = bytearray(base)
                    data[7] = 241
                    struct.pack_into("<H", data, field, value)
                    yield f"schema 4, enabled precision word {field}={value}", data


class ArmValidator:
    def __init__(self, build):
        elf = build / "sts3215-f6p6.elf"
        self.binary = (build / "sts3215-f6p6.bin").read_bytes()
        symbols = {}
        for line in subprocess.check_output(["arm-none-eabi-nm", str(elf)], text=True).splitlines():
            fields = line.split()
            if len(fields) == 3:
                symbols[fields[2]] = int(fields[0], 16)
        if "coefficients_ok" not in symbols:
            raise ValueError("The ELF must retain the compiled coefficients_ok symbol.")
        self.entry = symbols["coefficients_ok"]
        self.machine = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.machine.mem_map(0x08000000, 32768)
        self.machine.mem_map(0x20000000, 4096)
        self.machine.mem_write(0x08000000, self.binary)

    def accepts(self, data):
        # coefficients_ok is pure: two arguments, flash constants, no IO/globals.
        # SRAM holds the input and an ordinary ARM call stack, not fake validator output.
        m = self.machine
        m.mem_write(0x20000000, bytes(data))
        for register, value in ((UC_ARM_REG_R0, 0x20000000), (UC_ARM_REG_R1, len(data)),
                                (UC_ARM_REG_SP, 0x20001000), (UC_ARM_REG_LR, 0x08006FF1)):
            m.reg_write(register, value)
        m.emu_start(self.entry | 1, 0x08006FF0, count=20000)
        if m.reg_read(UC_ARM_REG_PC) != 0x08006FF0:
            raise AssertionError("Compiled validator did not return within the instruction budget.")
        return bool(m.reg_read(UC_ARM_REG_R0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build_dir", type=Path, metavar="BUILD_DIR",
                        help="Matching sts3215-f6p6.elf and .bin from one firmware build")
    args = parser.parse_args()
    firmware = ArmValidator(args.build_dir)
    count = 0
    for label, data in cases():
        try:
            profiles.validate(data)
            host = True
        except ValueError:
            host = False
        compiled = firmware.accepts(data)
        if host != compiled:
            raise AssertionError(f"{label}: host={host}, ARM={compiled}, payload={data.hex()}")
        count += 1
    if count != EXPECTED_CASES:
        raise AssertionError(f"Reference case count changed: {count} != {EXPECTED_CASES}")
    print(f"PASS host validate == compiled coefficients_ok for {count} byte/word/flag/signed-map cases")
    print(f"Firmware binary SHA-256: {hashlib.sha256(firmware.binary).hexdigest()}")


if __name__ == "__main__":
    main()
