"""Exact selected ARM setup calculator; explicit artifacts, no device or compiler."""
import hashlib
from pathlib import Path
import struct

try:
    from . import servoproject_profile as profile
except ImportError:
    import servoproject_profile as profile

ELF_NAME = 'NONFLASHABLE-cpp-core.elf'
ELF_SHA256 = '1e2cbd3826a537343e7500a758f6e9cf63b0655b5b5d67b9626e05b3a867cc92'
SYMBOLS_SHA256 = 'e372a205d70fe4f176ea31333a206fd394366160814764d9201b594706311dbc'
UINT16_ELF_SHA256 = 'c25845e94852ade09adccaba5a688dcf0345d7ce678533082b12d4ac1dd5ae16'
UINT16_SYMBOLS_SHA256 = '86c5a82373063686e4dce819f534082594459a42a769f3ccca406aedc7db9b3d'
PINNED_ARTIFACTS = {(ELF_SHA256,SYMBOLS_SHA256),(UINT16_ELF_SHA256,UINT16_SYMBOLS_SHA256)}
INSTRUCTION_LIMIT = 4_000_000
TIMEOUT_US = 2_000_000


def _artifact(directory):
    directory = Path(directory)
    elf = (directory / ELF_NAME).read_bytes()
    symbols_raw = (directory / 'symbols.txt').read_bytes()
    hashes=hashlib.sha256(elf).hexdigest(),hashlib.sha256(symbols_raw).hexdigest()
    if hashes not in PINNED_ARTIFACTS:
        raise ValueError('Setup calculator artifacts differ from the pinned original ARM build.')
    return elf,symbols_raw,dict(elf_sha256=hashes[0],symbols_sha256=hashes[1])


def artifact_identity(directory):
    """Verify the explicit calculator pair without emulation or device I/O."""
    return _artifact(directory)[2]


def calculator(directory):
    """Bind pinned GCC13.2.1 float6/default-Eigen setup before any I/O.

    The uint16 variant changes admission only; full body bytes reach the same
    original setup code. Neither selection substitutes or clips PWM entries.
    """
    elf,symbols_raw,_=_artifact(directory)
    try:
        import unicorn
        from unicorn.arm_const import (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2,
                                       UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC)
    except ImportError as error:
        raise RuntimeError('Setup calculation requires this Python environment to install '
                           'host/requirements-setup.txt; no WSL fallback is used.') from error
    if unicorn.__version__ != '2.1.4':
        raise RuntimeError('Setup calculation requires the tested Unicorn2.1.4 addon.')
    symbols = {parts[3]: int(parts[0], 16) for line in symbols_raw.decode('ascii').splitlines()
               if len(parts := line.split()) == 4}
    phoff = struct.unpack_from('<I', elf, 28)[0]
    size, count = struct.unpack_from('<HH', elf, 42)
    segments = [struct.unpack_from('<8I', elf, phoff + i * size) for i in range(count)]

    def derive(body):
        if not isinstance(body, bytes) or len(body) != profile.BODY_BYTES:
            raise ValueError('Setup calculation requires exactly 4844 model bytes.')
        profile.validate(body)
        machine = unicorn.Uc(unicorn.UC_ARCH_ARM, unicorn.UC_MODE_THUMB | unicorn.UC_MODE_MCLASS)
        machine.mem_map(0x08000000, 0x200000)
        machine.mem_map(0x20000000, 0x40000)
        for typ, offset, address, _, filesz, memsz, _, _ in segments:
            if typ == 1 and memsz:
                machine.mem_write(address, elf[offset:offset + filesz] + bytes(memsz - filesz))

        def call(name, *args):
            for register, value in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2), args):
                machine.reg_write(register, value)
            stop = 0x081ff000
            machine.reg_write(UC_ARM_REG_SP, 0x2003f000)
            machine.reg_write(UC_ARM_REG_LR, stop | 1)
            try:
                machine.emu_start(symbols[name] | 1, stop, timeout=TIMEOUT_US, count=INSTRUCTION_LIMIT)
            except unicorn.UcError as error:
                raise ValueError('Original ARM setup calculation failed: ' + name) from error
            if machine.reg_read(UC_ARM_REG_PC) != stop:
                raise ValueError('Original ARM setup exceeded its execution bound: ' + name)
            return machine.reg_read(UC_ARM_REG_R0)

        machine.mem_write(0x08100000, body)
        machine.mem_write(0x2003d000, bytes(12))
        # Execute the board's binary32 units conversion on the same ARM helpers.
        scaling = struct.unpack_from('<I', body, profile.OFFSETS['output_scaling'])[0] & 0x7fffffff
        units = call('__aeabi_fmul', scaling, 0x47800000)  # 65536.0f
        units = call('__aeabi_fdiv', units, 0x43ac8000)    # 345.0f
        call('core_test_init_units', 0x08100000, 0x2003d000, units)
        if not call('sp_cpp_healthy'):
            raise ValueError('Original ARM controller rejected the profile during setup.')
        gains = profile.OFFSETS['initial_gains']
        machine.mem_write(0x2003d100, body[gains:gains + 12])
        if not call('sp_setup_derive', 0x2003d100, 0x2003d120):
            raise ValueError('Original ARM controller rejected the initial gains.')
        return bytes(machine.mem_read(0x2003d120, 48))

    return derive
