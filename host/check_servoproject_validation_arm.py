"""Offline differential gate against the frozen a29ba4d full ARM validator.

Run with the original selected float6 fixture, never the reduced MCU validator.
Requires Unicorn only for this independent check; normal host writes do not.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import random
import struct

from host import servoproject_profile as p
from host.servoproject_bootstrap import bootstrap_profile
from host.test_servoproject_validation import invalid_profiles


ELF_SHA256='701d62d236e90eb4ebfc594e17a97f99d635d386f52fb9b70eb8da8fb2e7cf98'


def cases():
    yield from invalid_profiles()
    base=p.decode(bootstrap_profile(maximum_velocity=2000,chain_id='11'*16)[0])
    for period in (.0001,.0161):
        bits=struct.unpack('<I',struct.pack('<f',period))[0]
        for offset in range(-3,4):
            value=copy.deepcopy(base);value['plant']['a'][4]=1
            value['plant']['a'][1]=struct.unpack('<f',struct.pack('<I',bits+offset))[0]
            yield f'period {period} ulp {offset}',p.encode(value)
    for inertia in (1,2.9921875):
        for velocity in (1,20,80,500,65535):
            for filter_speed in (1,65533,65534,65535):
                value=copy.deepcopy(base)
                value['initial_gains'].update(inertia=inertia,velocity_speed=velocity,filter_speed=filter_speed)
                yield f'gains {inertia} {velocity} {filter_speed}',p.encode(value)
    rng=random.Random(34927)
    for index in range(80):
        value=copy.deepcopy(base)
        value['initial_gains'].update(inertia=1+rng.randrange(256)/128,
            position_speed=rng.randrange(256),velocity_speed=rng.randrange(1,65536),
            filter_speed=rng.randrange(1,65536),outer_speed=rng.randrange(256))
        yield 'random gains '+str(index),p.encode(value)


def check(build):
    from research.servoproject_sts.timing_core import ArmImage
    from unicorn.arm_const import UC_ARM_REG_R0
    if hashlib.sha256((build/'NONFLASHABLE-cpp-core.elf').read_bytes()).hexdigest()!=ELF_SHA256:
        raise ValueError('Use the frozen full-validator a29ba4d float6 ARM fixture.')
    rows=[]
    for name,body in cases():
        try:p.validate(body);host=True;reason=None
        except ValueError as error:host=False;reason=str(error)
        machine=ArmImage(build,'NONFLASHABLE-cpp-core.elf')
        machine.uc.mem_write(0x08100000,body)
        machine.uc.mem_write(0x2003d000,bytes(12))
        units=struct.unpack('<I',struct.pack('<f',4096/345))[0]
        machine.call('core_test_init_units',0x08100000,0x2003d000,units)
        machine.call('sp_cpp_healthy');arm=bool(machine.uc.reg_read(UC_ARM_REG_R0))
        rows.append(dict(name=name,host=host,arm=arm,reason=reason))
    unsafe=[row for row in rows if row['host'] and not row['arm']]
    result=dict(elf_sha256=ELF_SHA256,cases=len(rows),unsafe_accepts=unsafe,
        conservative_rejections=[row for row in rows if not row['host'] and row['arm']],
        both_accepted=sum(row['host'] and row['arm'] for row in rows),accepted_for_hardware=False)
    print(json.dumps(result,indent=2))
    if unsafe:raise AssertionError('Host accepted a source profile rejected by the frozen ARM core.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('build',type=Path)
    check(parser.parse_args().build)
