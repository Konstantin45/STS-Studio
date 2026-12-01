"""Prove Python full-profile bytes against the actual ARM C layout and literals.

Requires the separately owned profile_store.h/.c and runtime.h; never copies
their declarations into the codec. The compiled ELF cannot be flashed.
"""
from pathlib import Path
import argparse
import hashlib
import json
import shutil
import struct
import subprocess
from host import servoproject_profile as codec
from host.test_servoproject_profile import fixture
from .runtime import Oracle


def check(source,build):
    source=source.resolve();build=build.resolve();build.mkdir(parents=True,exist_ok=True)
    generator,args=fixture();body,sidecar=codec.from_artifacts(generator,**args)
    for name in ['profile_store.h','profile_store.c','runtime.h']:shutil.copyfile(source/name,build/name)
    def floats(values):return ','.join(str(float(v))+'f'for v in values)
    def ints(values):return ','.join(str(int(round(v)))for v in values)
    def flatten(values):return [v for row in values for v in row]
    fields={**codec.OFFSETS}
    layout=[('sizeof', 'sizeof(struct sp_profile)',4844),('plant.sizeof','sizeof(struct sp_plant)',168),('gains.sizeof','sizeof(struct sp_gains)',12),('provenance.sizeof','sizeof(struct sp_provenance)',32)]
    layout += [(name,'offsetof(struct sp_profile,'+name+')',offset)for name,offset in fields.items()]
    for prefix,typename,offsets in [('plant','sp_plant',codec.PLANT_OFFSETS),('gains','sp_gains',codec.GAIN_OFFSETS),('provenance','sp_provenance',codec.PROVENANCE_OFFSETS)]:
        layout += [(prefix+'.'+name,'offsetof(struct '+typename+','+name+')',offset)for name,offset in offsets.items()]
    literals=['1.0000000596046448','-1.0000000596046448','1.000000059604644775390625','1.000000178813934326171875',
              '0.0','-0.0','1e-45','-1e-45','1e-50','1.1754943508222875e-38','3.4028234663852886e38']
    literals += [str(v)for matrix in ['A','B','A_inverse','observer_gain_polynomial']for v in flatten(generator[matrix])]
    proof=args['initial_gains']
    code='''#include "profile_store.h"
#include <math.h>
struct sp_profile profile_reference={
'''
    for name,values in [('force',args['force']),('friction',args['friction']),('output',args['output']),('pwm',generator['linearization'])]:code+='.'+name+'={'+ints(values)+'},\n'
    code+='.plant={'+','.join('.'+name+'={'+floats(flatten(generator[key]))+'}'for name,key in [('a','A'),('b','B'),('a_inverse','A_inverse'),('poly_k','observer_gain_polynomial')])+'},\n'
    for name,value in [('maximum_velocity',args['maximum_velocity']),('stall_current',generator['current_model'][0]),('back_emf',generator['current_model'][1]),('output_scaling',args['output_scaling'])]:code+='.'+name+'='+str(float(value))+'f,\n'
    code+='.initial_gains={'+','.join('.'+k+'='+str(v)+('f'if k=='inertia'else'')for k,v in proof.items())+'},\n'
    flags=int(args['internal_ff'])|int(args['pwm_invert'])<<1
    code+='.provenance={.stage_mask='+str(args['stage_mask'])+'u,.method_revision='+str(args['method_revision'])+'u,.chain_id={'+ints(bytes.fromhex(args['chain_id']))+'}},.flags='+str(flags)+'};\n'
    code+='const uint32_t profile_layout[]={'+','.join(expr for _,expr,_ in layout)+'};\n'
    code+='const float source_literals[]={'+','.join(v+'f'for v in literals)+'};\n'
    code+='void oracle_init(void){int nonzero=0;for(int i=0;i<512;i++)nonzero|=profile_reference.friction[i];if(!nonzero){int16_t f=(int16_t)roundf('+str(float(generator['reduced_friction']))+'f);for(int i=0;i<512;i++)profile_reference.friction[i]=f;}}\n'
    # Field assignment uses the actual C members, not memcpy of an opaque blob.
    code+='''void profile_copy(const struct sp_profile*s,struct sp_profile*d){
for(int i=0;i<512;i++){d->force[i]=s->force[i];d->friction[i]=s->friction[i];}
for(int i=0;i<1025;i++)d->output[i]=s->output[i];for(int i=0;i<256;i++)d->pwm[i]=s->pwm[i];
d->alignment=s->alignment;d->plant=s->plant;d->maximum_velocity=s->maximum_velocity;
d->stall_current=s->stall_current;d->back_emf=s->back_emf;d->output_scaling=s->output_scaling;
d->initial_gains=s->initial_gains;d->provenance=s->provenance;d->flags=s->flags;
for(int i=0;i<3;i++)d->reserved[i]=s->reserved[i];}
'''
    (build/'check.c').write_text(code)
    (build/'oracle.ld').write_text('''ENTRY(oracle_init)
MEMORY { FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 2M
RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 256K }
SECTIONS { .text : { *(.text*) *(.rodata*) } > FLASH
.ARM.exidx : { *(.ARM.exidx*) } > FLASH
.data : { *(.data*) } > RAM
.bss (NOLOAD) : { *(.bss*) *(COMMON) } > RAM }
''')
    elf=build/'NONFLASHABLE-upstream-oracle.elf'
    command=['arm-none-eabi-gcc','-std=c11','-Os','-mcpu=cortex-m3','-mthumb','-mfloat-abi=soft','-ffunction-sections','-fdata-sections','-I'+str(build),str(build/'check.c'),str(build/'profile_store.c'),'-nostartfiles','-Wl,--gc-sections','-Wl,-T,'+str(build/'oracle.ld'),'-Wl,-u,profile_layout','-Wl,-u,source_literals','-Wl,-u,profile_copy','-Wl,-u,sp_store_crc','-lm','-lc','-lgcc','--specs=nosys.specs','-o',str(elf)]
    subprocess.run(command,check=True)
    (build/'symbols.txt').write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    machine=Oracle(build)
    got=struct.unpack('<'+str(len(layout))+'I',machine.uc.mem_read(machine.symbols['profile_layout'],4*len(layout)))
    for (name,_,expected),actual in zip(layout,got):
        if actual!=expected:raise AssertionError((name,actual,expected))
    c_body=bytes(machine.uc.mem_read(machine.symbols['profile_reference'],codec.BODY_BYTES))
    if c_body!=body:raise AssertionError(('profile bytes differ',[i for i,(a,b)in enumerate(zip(c_body,body))if a!=b][:12]))
    c_bits=struct.unpack('<'+str(len(literals))+'I',machine.uc.mem_read(machine.symbols['source_literals'],4*len(literals)))
    for literal,actual in zip(literals,c_bits):
        if codec.source_float32_bits(literal)!=actual:raise AssertionError(('source literal',literal,actual,codec.source_float32_bits(literal)))
    machine.uc.mem_write(0x20028000,body);machine.call('profile_copy',0x20028000,0x2002a000)
    returned=bytes(machine.uc.mem_read(0x2002a000,codec.BODY_BYTES))
    if codec.encode(codec.decode(returned))!=body:raise AssertionError('C field roundtrip differs')
    from unicorn.arm_const import UC_ARM_REG_R0
    machine.call('sp_store_crc',0x20028000,codec.BODY_BYTES)
    if machine.uc.reg_read(UC_ARM_REG_R0)!=codec.crc32(body):raise AssertionError('C CRC differs')
    report=dict(passed=True,body_bytes=len(body),layout=dict((name,value)for (name,_,_),value in zip(layout,got)),source_literal_cases=len(literals),full_raw_c_initializer_matches=True,c_field_roundtrip_matches=True,crc32=codec.crc32(body),
        source={name:hashlib.sha256((build/name).read_bytes()).hexdigest()for name in ['profile_store.h','profile_store.c','runtime.h']},compiler=subprocess.check_output(['arm-none-eabi-gcc','--version'],text=True).splitlines()[0],elf_sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),profile=sidecar,accepted_for_hardware=False)
    (build/'profile.bin').write_bytes(body);(build/'profile-proof.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(passed=True,layout_fields=len(layout),bytes=len(body),literal_cases=len(literals),report=str(build/'profile-proof.json'))))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();check(a.source,a.output)
