"""Build and compare an external C port with the original ARM source oracle."""
from pathlib import Path
import argparse
import hashlib
import json
import math
import shutil
import struct
import subprocess
from .runtime import Oracle,FIELDS,DEFAULTS
from .export_runtime import export


def build_port(port,original,out):
    out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    for name in ['runtime.c','runtime.h']:shutil.copyfile(port/name,out/name)
    shutil.copyfile(Path(__file__).with_name('compare_port.c'),out/'compare_port.c')
    shutil.copyfile(original/'source/coefficients.h',out/'coefficients.h')
    elf=out/'NONFLASHABLE-upstream-oracle.elf'
    command=['arm-none-eabi-gcc','-std=c11','-Os','-mcpu=cortex-m3','-mthumb','-mfloat-abi=soft','-ffunction-sections','-fdata-sections','-I'+str(out),str(out/'runtime.c'),str(out/'compare_port.c'),'-nostartfiles','-Wl,--gc-sections','-Wl,-T,'+str((original/'oracle.ld').resolve()),'-Wl,-u,oracle_step','-Wl,-u,oracle_seed','-Wl,-u,oracle_force','-lm','-lc','-lgcc','--specs=nosys.specs','-o',str(elf)]
    subprocess.run(command,check=True)
    (out/'symbols.txt').write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    return dict(command=command,source={name:hashlib.sha256((out/name).read_bytes()).hexdigest()for name in ['runtime.c','runtime.h','compare_port.c']},elf_sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),original=json.loads((original/'provenance.json').read_text()))


def compare(original,port_build):
    suites=[]
    exported=export(original)
    def history(label,rows,seed=None,maps=False):
        reference,candidate=Oracle(original),Oracle(port_build)
        if maps:
            for index in range(512):
                for item in [reference,candidate]:item.force(index,(index%11-5)*13,17+index%5)
        differences=[];count=0
        if seed:
            for item in [reference,candidate]:
                item.step(enabled=1,only_main=1)
                item.seed(**seed)
        for i,row in enumerate(rows):
            a=reference.step(**row);b=candidate.step(**row)
            for field in FIELDS:
                if field=='model_u':continue
                count+=1
                if not math.isfinite(a[field]) or not math.isfinite(b[field]) or struct.pack('<f',a[field])!=struct.pack('<f',b[field]):
                    if len(differences)<30:differences.append(dict(frame=i,field=field,upstream=a[field],port=b[field],upstream_bits=struct.unpack('<I',struct.pack('<f',a[field]))[0],port_bits=struct.unpack('<I',struct.pack('<f',b[field]))[0]))
        suites.append(dict(name=label,compared_values=count,first_differences=differences,passed=not differences))
    for label,inertia,outer,vel_gain,size in [('ordinary',1,10,0,0),('inertia',1.8,30,7,3),('outer_disabled',2.5,0,255,4)]:
        rows=[row|dict(inertia=inertia,outer_speed=outer,outer_velocity_gain=vel_gain,backlash_size=size)for row in exported['input']]
        history(label,rows)
    history('force_friction_maps',exported['input'],maps=True)
    for sign in [-1,1]:
        rows=[DEFAULTS|dict(time_us=i*600,enabled=1,only_main=1,main_position=sign*i*.001,output_position=0,raw_phase12=(i*31)%4096,new_reference=int(i==0),ref_velocity=sign*4,ref_ff=sign*123)for i in range(8)]
        history('saturation_backcalc_'+str(sign),rows,seed=dict(integral=sign*40000,velocity_reference=sign*8,velocity=-sign*2,pwm=sign*32000,limited_ref=sign*1023,pending=1,predicted=(0,0,sign*.75)),maps=True)
    for inertia in [1,1.05,1.8,2.5]:
        for speed,velocity,filter_speed in [(1,4,32),(20,80,640),(50,200,1600),(255,1020,8160)]:
            history('gain_%s_%s'%(inertia,speed),[DEFAULTS|dict(enabled=1,inertia=inertia,control_speed=speed,velocity_speed=velocity,filter_speed=filter_speed,outer_speed=13,outer_velocity_gain=23,backlash_size=4)])
    return dict(suites=suites,passed=all(x['passed']for x in suites),excluded=['model_u: prototype does not store this diagnostic state'],scope='same zero-start input history, finite states, nominal limiter +/-1023; no board electrical parity')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--port',type=Path,required=True);p.add_argument('--original',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    provenance=build_port(a.port,a.original,a.output);result=compare(a.original,a.output);result['build']=provenance
    report=a.output/'comparison.json';report.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(passed=result['passed'],histories=len(result['suites']),values=sum(s['compared_values']for s in result['suites']),report=str(report),differences=[d for s in result['suites']for d in s['first_differences']][:6]),indent=2))
    if not result['passed']:raise SystemExit(1)
