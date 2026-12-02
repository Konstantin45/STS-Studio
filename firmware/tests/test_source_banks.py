"""Compile real C dispatch with sanitizers and Cortex-M3; decode its wire output.

Run from the repo: python firmware/tests/test_source_banks.py [BUILD_DIR]
Windows uses installed WSL compilers; Linux uses cc/arm-none-eabi-gcc directly.
This harness never imports serial, opens a port, or changes a device.
"""
from pathlib import Path
import os
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from research.servoproject_sts.adapter import (
    Capabilities, Receipt, REQUEST, CAP_ATOMIC_BANK, CAP_DEVICE_CLOCKS, CAP_STS_ONLY, CAP_INLINE_RECEIPT,
)


def native_path(path):
    path=str(Path(path).resolve())
    if os.name=='nt':
        return '/mnt/'+path[0].lower()+path[2:].replace('\\','/')
    return path


def run(args):
    if os.name=='nt':
        args=['wsl','-e',*args]
    result=subprocess.run(args,cwd=ROOT,text=True,encoding='utf-8',errors='replace',capture_output=True)
    if result.returncode:
        raise RuntimeError(result.stderr or result.stdout)
    return result.stdout


def main():
    build=Path(sys.argv[1]) if len(sys.argv)>1 else ROOT/'build/source-banks-test'
    build.mkdir(parents=True,exist_ok=True)
    module=native_path(ROOT/'firmware/reference/source_banks.c')
    include='-I'+native_path(ROOT/'research/servoproject_runtime')
    harness=native_path(ROOT/'firmware/tests/source_banks_harness.c')
    executable=native_path(build/'source_banks_test')
    run(['cc','-std=c11','-Wall','-Wextra','-Werror','-pedantic','-g',
         '-fsanitize=address,undefined','-fno-omit-frame-pointer',include,module,harness,'-o',executable])
    output=run([executable])
    vectors=dict(line.split(' ',1) for line in output.splitlines() if not line.startswith('PASS'))
    capabilities=Capabilities.decode(bytes.fromhex(vectors['descriptor']),'000102030405060708090a0b')
    assert capabilities==Capabilities('000102030405060708090a0b',19,6000000,3600,360000,
                                     CAP_ATOMIC_BANK | CAP_DEVICE_CLOCKS | CAP_STS_ONLY | CAP_INLINE_RECEIPT)
    first=Receipt.decode(bytes.fromhex(vectors['first']),7,19)
    assert not first.measurement_ready and first.ints[0]==65535
    second=Receipt.decode(bytes.fromhex(vectors['second']),8,19)
    assert second.measurement_ready and second.ints[0]==65535 and second.ints[2]==102
    assert second.motor_unwrapped==-2 and second.motor_phase==16382 and second.physical_pwm==-120
    assert second.applied_sequence==7 and second.applied_tick<second.loop_tick<second.cycle_tick
    assert second.chars[3]==14 and second.received_tick==105999 and second.cycle_tick==106000
    try:
        Receipt.decode(bytes.fromhex(vectors['collision']),8,19)
    except ValueError as error:
        assert 'rejected' in str(error)
    else:
        raise AssertionError('Conflicting request was decoded as successful.')
    obj=native_path(build/'source_banks.o')
    run(['arm-none-eabi-gcc','-std=c11','-mcpu=cortex-m3','-mthumb','-Os','-ffreestanding',
         '-ffunction-sections','-fdata-sections','-Wall','-Wextra','-Werror',include,'-c',module,'-o',obj])
    # Compile the harness assertions under the actual MCU ABI too.
    run(['arm-none-eabi-gcc','-std=c11','-mcpu=cortex-m3','-mthumb','-Os',
         '-Wall','-Wextra','-Werror',include,'-c',harness,
         '-o',native_path(build/'source_banks_harness.o')])
    print(output.splitlines()[-1])
    print('PASS native sanitized C to actual Python codec; Cortex-M3 compile')
    print(run(['arm-none-eabi-size',obj]).strip())
    parser=ROOT/'research/servoproject_runtime/lean_sts.c'
    if parser.exists():
        combined=native_path(build/'source_banks_sts_test')
        run(['cc','-std=c11','-Wall','-Wextra','-Werror','-pedantic','-g',
             '-fsanitize=address,undefined','-fno-omit-frame-pointer',include,module,native_path(parser),
             native_path(ROOT/'research/servoproject_runtime/lean_registers.c'),
             native_path(ROOT/'research/servoproject_runtime/settings_store.c'),
             native_path(ROOT/'firmware/reference/source_banks_sts.c'),
             native_path(ROOT/'firmware/tests/source_banks_sts_harness.c'),'-o',combined])
        output=run([combined])
        vectors=dict(line.split(' ',1) for line in output.splitlines() if not line.startswith('PASS'))
        def payload(name):
            wire=bytes.fromhex(vectors[name])
            assert wire[:3]==b'\xff\xff\1' and len(wire)==wire[3]+4 and sum(wire[2:])%256==255
            assert wire[4]==0
            return wire[5:-1]
        assert Capabilities.decode(payload('wire_descriptor'),capabilities.uid)==capabilities
        assert not Receipt.decode(payload('wire_first'),7,19).measurement_ready
        assert payload('wire_inline_first')==payload('wire_first')
        assert payload('wire_inline_second')==payload('wire_second')
        actual=Receipt.decode(payload('wire_second'),8,19)
        assert actual.measurement_ready and actual.applied_sequence==7
        assert actual.chars[11]==actual.loop_number%256
        wire=bytes.fromhex(vectors['wire_request'])
        assert wire[:6]==b'\xff\xff\1\x57\3\xae' and len(wire)==91 and sum(wire[2:])%256==255
        words=[0]*16;chars=[0]*16;chars[3]=14
        assert wire[6:-1]==REQUEST.pack(b'BC\1\0',bytes.fromhex(capabilities.uid),7,19,
            180000,65535,65535,0,8,*words,*chars)
        print(output.splitlines()[-1])
        router=native_path(ROOT/'firmware/reference/source_banks_sts.c')
        router_obj=native_path(build/'source_banks_sts.o')
        run(['arm-none-eabi-gcc','-std=c11','-mcpu=cortex-m3','-mthumb','-Os','-ffreestanding',
             '-ffunction-sections','-fdata-sections','-Wall','-Wextra','-Werror','-c',router,'-o',router_obj])
        print(run(['arm-none-eabi-size',router_obj]).strip())
    else:
        raise RuntimeError('The integration test requires research/servoproject_runtime/lean_sts.c.')


if __name__=='__main__':
    main()
