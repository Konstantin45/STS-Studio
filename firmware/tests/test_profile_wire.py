from pathlib import Path
import sys
import struct

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from firmware.tests.test_source_banks import native_path,run
STATUS=struct.Struct('<4s12sIIHBBHH')

def main():
    build=ROOT/'build/profile-wire-test';build.mkdir(parents=True,exist_ok=True)
    runtime=ROOT/'research/servoproject_runtime'
    executable=native_path(build/'profile_wire_test')
    files=[runtime/'profile_store.c',ROOT/'firmware/reference/profile_wire.c',Path(__file__).with_name('profile_wire_harness.c')]
    run(['cc','-std=c11','-Wall','-Wextra','-Werror','-g','-fsanitize=address,undefined',
         '-I'+native_path(runtime),*[native_path(p) for p in files],'-o',executable])
    output=run([executable]);values=STATUS.unpack(bytes.fromhex(output.splitlines()[0].split()[1]))
    assert values[:2]==(b'SP2\0',b'offline\1\2\3\4\5')
    assert (values[2],values[4],values[5],values[6],values[7],values[8])==(1,4844,1,0,4844,64)
    print(output)

if __name__=='__main__':main()
