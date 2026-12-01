"""Run the literal C++ core/communication fixture; never opens a device."""
import json
import hashlib
from pathlib import Path
import struct
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC
from host import servoproject_profile


class ArmImage:
    def __init__(self, build, filename):
        self.directory = Path(build)
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.uc.mem_map(0x08000000, 0x200000)
        self.uc.mem_map(0x20000000, 0x40000)
        blob = (self.directory/filename).read_bytes()
        self.elf_sha256=hashlib.sha256(blob).hexdigest()
        if blob[:7] != b'\x7fELF\x01\x01\x01':
            raise ValueError('Expected ARM ELF32 little endian.')
        phoff = struct.unpack_from('<I', blob, 28)[0]
        size, count = struct.unpack_from('<HH', blob, 42)
        for i in range(count):
            typ, offset, address, _, filesz, memsz, _, _ = struct.unpack_from('<8I', blob, phoff+i*size)
            if typ == 1 and memsz:
                self.uc.mem_write(address, blob[offset:offset+filesz]+bytes(memsz-filesz))
        self.symbols = {parts[3]:int(parts[0],16) for line in
            (self.directory/'symbols.txt').read_text().splitlines()
            if len(parts := line.split()) == 4}
    def call(self,name,*args):
        stack = 0x2003f000
        for reg,value in zip((UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3),args):
            self.uc.reg_write(reg,value & 0xffffffff)
        if len(args)>4:
            self.uc.mem_write(stack,struct.pack('<'+'I'*(len(args)-4),*[a&0xffffffff for a in args[4:]]))
        stop=0x081ff000
        self.uc.reg_write(UC_ARM_REG_SP,stack)
        self.uc.reg_write(UC_ARM_REG_LR,stop|1)
        self.uc.emu_start(self.symbols[name]|1,stop,count=4_000_000)
        if self.uc.reg_read(UC_ARM_REG_PC)!=stop:
            raise RuntimeError('ARM function did not return: '+name)


class Core(ArmImage):
    def __init__(self,build):
        super().__init__(build,'NONFLASHABLE-cpp-core.elf')
        self.provenance = dict(elf_sha256=self.elf_sha256,
            core=json.loads((self.directory/'core-proof.json').read_text()),
            fixture='deterministic 600 us source thread; nominal duty clamp; no board I/O')
        coefficients = Path(__file__).resolve().parents[2]/'diagnostics/servoproject_oracle/data/reference_coefficients.json'
        generator = json.loads(coefficients.read_text())
        body, _ = servoproject_profile.from_artifacts(generator,
            force=[0]*512, friction=[0]*512, output=[0]*1025,
            maximum_velocity=20000., output_scaling=1/16,
            initial_gains=dict(inertia=1.,velocity_speed=80,filter_speed=640,
                position_speed=20,outer_speed=10,outer_velocity_gain=0,backlash_size=0),
            internal_ff=False,pwm_invert=False,stage_mask=0,method_revision=1,chain_id='00'*16)
        self.uc.mem_write(0x08100000,body)
        self.uc.mem_write(0x2003d000,bytes(12))
        self.call('core_test_init',0x08100000,0x2003d000)

    def step(self,now,position):
        phase = int(round(position*1380)) % 16384 // 4
        self.uc.mem_write(0x2003d000,struct.pack('<ffH2x',position,position,phase))
        self.call('core_test_step',now,0x2003d000)
        self.call('core_test_diagnostics',0x2003d100)
        request,limited,damping,brake,faults,loops,cycle = struct.unpack('<7i',self.uc.mem_read(0x2003d100,28))
        if faults:
            raise AssertionError('Source core fixture entered failsafe.')
        return dict(limited_duty=limited,reference_feedforward=limited,
                    loop_number=loops,cycle_us=cycle,requested=request,
                    damping=damping,brake=brake)

    def snapshot(self,now,cycle=True):
        self.call('core_test_clock',now)
        self.call('sp_cpp_capture_bank',0,0x2003d200,0x2003d240,int(cycle))
        ints=struct.unpack('<16H',self.uc.mem_read(0x2003d200,32))
        chars=struct.unpack('<16B',self.uc.mem_read(0x2003d240,16))
        return ints,chars

    def receive(self,now,integers,characters,mask_i,mask_c):
        self.call('core_test_clock',now)
        self.uc.mem_write(0x2003d200,struct.pack('<16H',*integers))
        self.uc.mem_write(0x2003d240,struct.pack('<16B',*characters))
        self.call('sp_cpp_receive_bank',0,0x2003d200,0x2003d240,mask_i,mask_c)
