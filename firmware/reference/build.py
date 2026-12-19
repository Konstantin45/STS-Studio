"""Build the real STS-only application; never substitute component-link stubs.

Requires the ARM 13.2.1 toolchain and Eigen headers. Original source inputs and
overlay generators are checked in. No profile coefficients are embedded into
the device image: the example model is used only to generate/test the core seam.
"""
from pathlib import Path
import argparse
import hashlib
import json
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RUNTIME = ROOT / 'research/servoproject_runtime'
sys.path[:0] = [str(ROOT), str(RUNTIME)]
from diagnostics.servoproject_oracle import build_runtime
import cpp_storage
import cpp_application
from experiment_float_math import float_copy
from lean_platform_sources import prepare
from optimization_flags import c_flags,compact_memory_flags
from experiments.precomputed_setup.build import prepare_persisted
from firmware.reference.control_overlay import prepare_control
from firmware.tools.encrypt import encrypt_firmware,AES,KEY


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_identity(eigen, version):
    files = set()
    for directory in (HERE, RUNTIME, ROOT/'firmware/src', ROOT/'firmware/lib',
                      ROOT/'diagnostics/servoproject_oracle'):
        files.update(p for p in directory.rglob('*') if p.is_file() and
                     (p.suffix in ('.c', '.cpp', '.h', '.s', '.ld', '.py', '.inc') or
                      (p.name=='manifest.json' and 'upstream' in p.parts)))
    files.add(HERE/'VERSION')
    files.add(ROOT/'firmware/linker/startup_gd32f130.s')
    files.add(ROOT/'firmware/tools/encrypt.py')
    files.add(ROOT/'diagnostics/servoproject_oracle/data/reference_coefficients.json')
    sources = {p.relative_to(ROOT).as_posix(): hashlib.sha256(
        p.read_bytes().replace(b'\r\n', b'\n')).hexdigest() for p in sorted(files)}
    dependency = hashlib.sha256()
    for path in sorted(p for p in eigen.rglob('*') if p.is_file()):
        dependency.update(path.relative_to(eigen).as_posix().encode()+b'\0')
        dependency.update(path.read_bytes())
    compiler = subprocess.check_output(['arm-none-eabi-gcc', '-dumpfullversion'], text=True).strip()
    if compiler != '13.2.1':
        raise ValueError('Revalidate numerical oracle for compiler '+compiler)
    identity = dict(version=version, compiler=compiler, sources=sources,
                    eigen_sha256=dependency.hexdigest(), math='persisted-setup48-q9-carry-hold-half',
                    profile_body_bytes=4892,variant='oz-release-one')
    source_hash = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()
    return identity, source_hash, bytes.fromhex(source_hash)[:16]


def symbols(elf):
    text = subprocess.check_output(['arm-none-eabi-nm', '-S', '-n', str(elf)], text=True)
    values = {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) >= 3:
            try:
                values[parts[-1]] = int(parts[0], 16)
            except ValueError:
                pass
    return text, values


def build(out, eigen):
    out=out.resolve();eigen=eigen.resolve();out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        raise ValueError('Release output must be empty; cached objects/overlays are not release inputs')
    required = [HERE/'app.c', HERE/'profile_wire.c', RUNTIME/'board_control.c']
    for path in required:
        if not path.exists():
            raise FileNotFoundError('Real board integration is missing: '+str(path))
    version=(HERE/'VERSION').read_text().strip()
    if not 0 < len(version.encode('ascii')) < 12:
        raise ValueError('Identity version must fit the native identity field')
    provenance, source_hash, build_id = source_identity(eigen, version)

    # The checked-in original-source generators retain the tested storage/HAL
    # adaptation; their fixture objects are never linked into this application.
    oracle=out/'oracle';storage=out/'storage';core=out/'core';selected=out/'core-float6'
    build_runtime.build(oracle, eigen, ROOT/'diagnostics/servoproject_oracle/data/reference_coefficients.json')
    cpp_storage.build(oracle, storage, normal_optimization=True, variant='oz-release-one')
    cpp_application.build(storage, RUNTIME/'upstream', core, variant='oz-release-one')
    includes=json.loads((storage/'include-paths.json').read_text())
    includes=[x.replace(str(storage/'source'),str(core/'source')) for x in includes]
    proof=float_copy(core, selected, includes, 'core-proof.json', 'command',
                     'NONFLASHABLE-cpp-core.elf', round_cycle=True)
    # All final objects are compiled afresh from this inspected loaded overlay.
    # The original setup calculator above remains available for host derivation.
    loaded=out/'loaded-core';shutil.copytree(selected/'source',loaded,dirs_exist_ok=True)
    runtime=out/'runtime';reference=out/'reference'
    for original,destination in ((RUNTIME,runtime),(HERE,reference)):
        destination.mkdir(exist_ok=True)
        for path in original.iterdir():
            if path.suffix in ('.c','.h'):shutil.copyfile(path,destination/path.name)
    router=reference/'source_banks_sts.h'
    router.write_text(router.read_text().replace('../../research/servoproject_runtime/',''))
    prepare_persisted(runtime,loaded)
    prepare_control(loaded)
    source=out/'source';prepare(ROOT/'firmware', source)
    (source/'build_identity.h').write_text(
        '#pragma once\n#define REFERENCE_BUILD_VERSION '+json.dumps(version)+'\n'
        '#define REFERENCE_BUILD_ID {'+','.join(map(str,build_id))+'}\n')
    old=proof['command'];cppflags=old[1:old.index(proof['objects'][0])]
    if any('fast-math' in flag or 'EIGEN_UNROLLING_LIMIT' in flag for flag in cppflags):
        raise ValueError('The release must preserve strict FP and original Eigen evaluation')
    flags=c_flags(cppflags)
    flags += ['-DGD32F130_150']
    include=['-I'+str(reference), '-I'+str(runtime), '-I'+str(source),
             '-I'+str(ROOT/'firmware/lib/CMSIS'), '-I'+str(ROOT/'firmware/lib/SPL/Include')]
    cppinclude=['-I'+str(loaded),*json.loads((storage/'include-paths.json').read_text())[1:]]
    cppfiles=[loaded/'cpp_core.cpp',*sorted((loaded/'Control').glob('*.cpp')),
              loaded/'Communication/CommunicationHandlers.cpp']
    objects=[]
    for path in cppfiles:
        obj=out/(path.stem+'.o');objects.append(obj)
        subprocess.run(['arm-none-eabi-g++',*cppflags,*cppinclude,'-c',str(path),'-o',str(obj)],check=True)
    generated=['sensor_bus','sensor_i2c','sensor_output','hardware_init','adc']
    cfiles=[source/(name+'.c') for name in generated]
    cfiles += [runtime/(name+'.c') for name in ('profile_store','lean_sts','lean_registers','board_control','profile_validate')]
    cfiles += [p for p in sorted(reference.glob('*.c')) if p.name!='flash_store.c']
    for index, path in enumerate(cfiles):
        obj=out/(str(index)+'-'+path.stem+'.o');objects.append(obj)
        selected_flags=compact_memory_flags(flags) if path.name=='compact_memory.c' else flags
        subprocess.run(['arm-none-eabi-gcc', *selected_flags, *include, '-Wall', '-Wextra',
                        '-c', str(path), '-o', str(obj)], check=True)
    startup=out/'startup.o';objects.append(startup)
    subprocess.run(['arm-none-eabi-gcc', '-mcpu=cortex-m3', '-mthumb', '-c',
                    str(ROOT/'firmware/linker/startup_gd32f130.s'), '-o', str(startup)], check=True)
    elf=out/'sts3215-reference.elf'
    command=['arm-none-eabi-gcc', *flags, *map(str,objects), '-nostartfiles', '-specs=nano.specs',
             '-Wl,--gc-sections', '-Wl,-T,'+str(HERE/'application.ld'),
             '-Wl,-Map,'+str(out/'sts3215-reference.map'), '-lm', '-lnosys', '-o', str(elf)]
    (out/'build-inputs.json').write_text(json.dumps(dict(provenance, source_sha256=source_hash,
        build_id=build_id.hex(), compile_sources=list(map(str,cppfiles+cfiles)), link=command,
        generated_sources={path.relative_to(out).as_posix():hashlib.sha256(path.read_bytes().replace(b'\r\n',b'\n')).hexdigest()
                           for directory in (loaded,runtime,reference,source)
                           for path in sorted(directory.rglob('*')) if path.is_file() and path.suffix in ('.c','.cpp','.h','.inc')}), indent=2)+'\n')
    subprocess.run(command, check=True)
    nm, sym=symbols(elf);(out/'symbols.txt').write_text(nm)
    if sym['Reset_Handler'] & ~1 != 0x080000cc:
        raise ValueError('Bootloader reset address changed')
    if 'sp_native_' in nm or 'Communication3run' in nm or 'link_support' in nm or 'oracle_' in nm:
        raise ValueError('Obsolete/test-only protocol or budget glue linked')
    if any(name in nm for name in ('__ieee754_expf','__ieee754_logf','calculateNewKVector','setFilterSpeed')):
        raise ValueError('Unexpected on-device setup calculator')
    binary=out/'sts3215-reference.bin'
    subprocess.run(['arm-none-eabi-objcopy', '-O', 'binary', str(elf), str(binary)], check=True)
    image=binary.read_bytes()
    if len(image) != sym['__application_end']-0x08000000 or len(image)>25600:
        raise ValueError('Binary exceeds or disagrees with the application region')
    if int.from_bytes(image[:4],'little') != 0x20001000 or int.from_bytes(image[4:8],'little') != 0x08007801:
        raise ValueError('Bootloader vector contract changed')
    encoded=out/'sts3215-reference.enc'
    programmed=image.ljust(25600,b'\xff');ciphertext=encrypt_firmware(programmed)
    if AES.new(KEY,AES.MODE_ECB).decrypt(ciphertext)!=programmed:
        raise ValueError('Encrypted application failed exact round-trip verification')
    encoded.write_bytes(ciphertext)
    size=subprocess.check_output(['arm-none-eabi-size',str(elf)],text=True)
    print(size)
    text,data,bss=map(int,size.splitlines()[-1].split()[:3])
    if source_identity(eigen,version)[1]!=source_hash:
        raise ValueError('Build inputs changed during compilation; rebuild a frozen source tree')
    result=dict(schema=1,target='sts3215-gd32f130f6p6',version=version,build_id=build_id.hex(),
                source_sha256=source_hash,compiler=provenance['compiler'],application_linked=True,
                hardware_qualified=False,math='persisted ARM setup; Q9 error carry, float gain schedule, software hold damping, half-count hold threshold',
                profile_body_bytes=4892,initial_setup_bytes=48,programmed_bytes=25600,
                setup_calculator='Pinned host ARM calculator; never linked as fixture objects',
                app_limit=25600,flash=len(image),text=text,data=data,bss_including_heap_stack_reservation=bss,
                static_ram_end=sym['_ebss'],ramfunc_bytes=sym['__ramfunc_end']-sym['__ramfunc_start'],
                static_ram_bytes=sym['_ebss']-0x20000000,available_stack_bytes=0x20001000-sym['_ebss'],
                linker_minimum_stack_bytes=1024,heap_bytes=0,
                profile_region=[0x08006400,0x08007800],settings_region=None,
                bootloader_region=[0x08007800,0x08008000],artifacts={})
    for path in (elf,binary,encoded):
        result['artifacts'][path.name]=dict(size=path.stat().st_size,sha256=digest(path))
    (out/'manifest.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({key:result[key] for key in ('flash','ramfunc_bytes','source_sha256','build_id')},indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--eigen',type=Path,required=True)
    parser.add_argument('--out',type=Path,default=ROOT/'build/reference-candidate')
    args=parser.parse_args();build(args.out,args.eigen)
