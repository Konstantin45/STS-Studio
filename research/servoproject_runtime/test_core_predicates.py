"""Compare compacted guards on host and Cortex-M3 soft-float (Unicorn).

Run in Linux/WSL with g++, arm-none-eabi GCC and Python unicorn installed:
  python research/servoproject_runtime/test_core_predicates.py build/<release>

The release supplies storage/include-paths.json. All generated artifacts go to
build/core-predicate-test; this test never reads a device or builds a flash image.
"""

import argparse
import ctypes
import hashlib
import json
from pathlib import Path
import random
import struct
import subprocess

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import (
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC,
)


def run(command):
    return subprocess.check_output(list(map(str, command)), text=True)


def bits(value):
    return struct.unpack('<I', struct.pack('<f', value))[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('release_directory', type=Path,
                        help='Existing release containing storage/include-paths.json')
    args = parser.parse_args()
    release = args.release_directory.resolve(strict=True)
    source = Path(__file__).with_suffix('.cpp').resolve()
    out = source.parents[2] / 'build/core-predicate-test'
    out.mkdir(parents=True, exist_ok=True)
    proof = out / 'predicate-proof.json'
    proof.unlink(missing_ok=True)  # A failed run must not leave an earlier pass.
    includes = json.loads((release / 'storage/include-paths.json').read_text())
    eigen = next((item for item in includes if item.startswith('-I') and
                  (Path(item[2:]) / 'Eigen/Dense').is_file()), None)
    if eigen is None:
        parser.error('Release include paths do not contain an accessible Eigen/Dense')
    flags = ['-std=c++11', '-Oz', '-fno-fast-math', '-fno-exceptions', '-fno-rtti',
             '-ffunction-sections', '-fdata-sections', '-DEIGEN_DONT_VECTORIZE',
             '-DEIGEN_DONT_ALIGN', '-DEIGEN_NO_DEBUG', '-DNDEBUG',
             '-fno-unwind-tables', '-fno-asynchronous-unwind-tables']
    arm_flags = ['-mcpu=cortex-m3', '-mthumb', '-mfloat-abi=soft']
    shared = out / 'predicates.so'
    obj = out / 'predicates.o'
    run(['g++', *flags, eigen, '-fPIC', '-shared', source, '-o', shared])
    run(['arm-none-eabi-g++', *flags, *arm_flags, *includes,
         '-c', source, '-o', obj])
    linker = out / 'predicates.ld'
    linker.write_text('SECTIONS { .text 0x08000000 : { *(.text*) *(.rodata*) } '
                      '.data 0x20000000 : { *(.data*) } .bss : { *(.bss*) } '
                      '/DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) } }')
    elf = out / 'NONFLASHABLE-predicates.elf'
    run(['arm-none-eabi-gcc', *arm_flags, '-nostdlib', '-Wl,--gc-sections',
         '-Wl,-u,compare_predicates', '-Wl,-T,' + str(linker), obj, '-lgcc', '-o', elf])
    symbols = run(['arm-none-eabi-nm', '-S', '-n', elf])
    (out / 'predicate-symbols.txt').write_text(symbols)
    entry = int(next(line.split()[0] for line in symbols.splitlines()
                     if line.split()[-1] == 'compare_predicates'), 16)
    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc.mem_map(0x08000000, 0x100000)
    uc.mem_map(0x20000000, 0x40000)
    blob = elf.read_bytes()
    phoff = struct.unpack_from('<I', blob, 28)[0]
    size, count = struct.unpack_from('<HH', blob, 42)
    for n in range(count):
        kind, offset, address, _, file_size, mem_size, _, _ = struct.unpack_from(
            '<8I', blob, phoff + n * size)
        if kind == 1 and mem_size:
            uc.mem_write(address, blob[offset:offset + file_size] +
                         bytes(mem_size - file_size))
    host = ctypes.CDLL(str(shared)).compare_predicates
    host.argtypes = [ctypes.POINTER(ctypes.c_uint32), ctypes.c_uint32]
    host.restype = ctypes.c_uint32

    special = [0, 0x80000000, 1, 0x80000001, 0x007fffff, 0x807fffff,
               0x00800000, 0x80800000, 0x7f7fffff, 0xff7fffff,
               0x7f800000, 0xff800000, 0x7fc00000, 0xffc00000,
               0x7f800001, 0xff800001, 0x7fbfffff, 0xffbfffff,
               0x7fffffff, 0xffffffff]
    for value in [2147483648.0, 4194303.0, 2000000000.0, 2000.0, 1.0]:
        boundary = bits(value)
        special.extend(boundary + delta for delta in range(-3, 4))
        special.extend((boundary + delta) | 0x80000000 for delta in range(-3, 4))
    special = list(dict.fromkeys(special))
    bounds = [bits(x) for x in [0., 1., 2000., 4194303., 2147483648.]] + [0x7f7fffff]
    rows = []
    for bound in bounds:
        for x in special:
            for component in range(4):
                row = [bits(1.)] * 4 + [bound]
                row[component] = x
                rows.append(row)
            for y in special:
                rows.append([x, y, x, y, bound])
    rng = random.Random(526)
    for _ in range(8192):
        rows.append([rng.getrandbits(32) for _ in range(4)] + [rng.choice(bounds)])

    def check_batch(data, arm):
        flat = [value for row in data for value in row]
        values = (ctypes.c_uint32 * len(flat))(*flat)
        mismatch = host(values, len(data))
        if mismatch:
            raise RuntimeError(f'Host predicate mismatch mask: {mismatch:#x}')
        if arm:
            uc.mem_write(0x20001000, struct.pack('<' + str(len(flat)) + 'I', *flat))
            uc.reg_write(UC_ARM_REG_R0, 0x20001000)
            uc.reg_write(UC_ARM_REG_R1, len(data))
            uc.reg_write(UC_ARM_REG_SP, 0x2003f000)
            uc.reg_write(UC_ARM_REG_LR, 0x080ff001)
            uc.emu_start(entry | 1, 0x080ff000, count=12000000)
            if uc.reg_read(UC_ARM_REG_PC) != 0x080ff000:
                raise RuntimeError('ARM execution did not return')
            mismatch = uc.reg_read(UC_ARM_REG_R0)
            if mismatch:
                raise RuntimeError(f'ARM predicate mismatch mask: {mismatch:#x}')

    for start in range(0, len(rows), 256):
        check_batch(rows[start:start + 256], True)
    extra_rows = 1048576
    for _ in range(0, extra_rows, 4096):
        check_batch([[rng.getrandbits(32) for _ in range(4)] + [rng.choice(bounds)]
                     for _ in range(4096)], False)
    report = {
        'pass': True,
        'compiler': run(['arm-none-eabi-gcc', '-dumpfullversion']).strip(),
        'host_compiler': run(['g++', '-dumpfullversion']).strip(),
        'release_directory': str(release),
        'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
        'arm_rows': len(rows), 'extra_host_random_rows': extra_rows, 'guards': 5,
        'float_flags': flags, 'arm_flags': arm_flags,
        'coverage': ('signed zero, subnormals, normal edges, quiet/signaling NaN, '
                     'infinities, +/-3 neighboring float32 values at every boundary, '
                     'deterministic random bitpatterns'),
        'assumption': 'velocity_bound is finite as required by profile validator before healthy=true',
        'hardware': False,
    }
    proof.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report), flush=True)


if __name__ == '__main__':
    main()
