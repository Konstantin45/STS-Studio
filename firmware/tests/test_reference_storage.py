"""Offline physical-driver boundaries and generated-profile numerical checks."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from test_source_banks import ROOT,native_path,run
from host.test_servoproject_profile import fixture
from host.servoproject_profile import from_artifacts

def main():
    out=ROOT/'build/reference-storage-tests';out.mkdir(parents=True,exist_ok=True)
    common=['-std=c11','-Wall','-Wextra','-Werror','-O2']
    for name,files,extra in [
        ('flash',['firmware/reference/flash_store.c','firmware/tests/test_flash_store.c'],
         ['-DREFERENCE_FLASH_TEST','-I'+native_path(ROOT/'firmware/tests')]),
        ('profile',['research/servoproject_runtime/profile_validate.c','research/servoproject_runtime/test_profile_validate.c'],[])]:
        exe=native_path(out/name)
        run(['cc',*common,'-fsanitize=address,undefined',*extra,*[native_path(ROOT/f) for f in files],'-lm','-o',exe])
        args=[]
        if name=='profile':
            g,a=fixture();body,_=from_artifacts(g,**a);path=out/'generated-profile.bin';path.write_bytes(body);args=[native_path(path)]
        print(run([exe,*args]).strip())
        obj=native_path(out/(name+'.o'))
        run(['arm-none-eabi-gcc',*common,'-Os','-mcpu=cortex-m3','-mthumb','-ffunction-sections','-fdata-sections',
             '-c',native_path(ROOT/files[0]),'-o',obj])
        print(run(['arm-none-eabi-size',obj]).strip())
        if name=='flash':
            relocations=run(['arm-none-eabi-objdump','-r',obj]);(out/'flash-relocations.txt').write_text(relocations)
            section=relocations.partition('RELOCATION RECORDS FOR [.ramfunc]:')[2].split('\n\n')[0]
            assert all('.ramfunc' in line or 'timeout_reset' in line for line in section.splitlines() if 'R_ARM_' in line),section
            (out/'flash-disassembly.txt').write_text(run(['arm-none-eabi-objdump','-d',obj]))
            print('PASS RAM Flash operation has no Flash-function/data relocations')

if __name__=='__main__':main()
