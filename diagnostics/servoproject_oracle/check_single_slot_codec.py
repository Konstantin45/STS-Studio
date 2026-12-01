"""Compile actual supplied single-slot C store and compare all 5120 host bytes."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile

from host import servoproject_profile as profile, servoproject_slot as slot
from host.test_servoproject_profile import fixture


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--store',type=Path,required=True,help='Directory containing the frozen single-slot profile_store.c/.h')
    parser.add_argument('--compiler',default='cc')
    args=parser.parse_args()
    generator,settings=fixture()
    body,_=profile.from_artifacts(generator,**settings)
    with tempfile.TemporaryDirectory() as directory:
        root=Path(directory);(root/'body.bin').write_bytes(body)
        subprocess.run([args.compiler,'-std=c11','-Wall','-Wextra','-Werror','-I',str(args.store.resolve()),
            str(Path(__file__).with_name('slot_codec_oracle.c')), '-o',str(root/'oracle')],check=True)
        result=subprocess.run([str(root/'oracle'),str(root/'body.bin'),str(root/'record.bin')],check=True,capture_output=True,text=True)
        offsets=list(map(int,result.stdout.split()))
        assert offsets==[64,8,20,28,40,56,60],offsets
        expected=slot.encode(body,uid='564a574c30343107484b3735',generation=19,transaction=7,
            prior_valid=False,prior_generation=0,prior_crc32=slot.crc32(b'\xff'*5120),archive_receipt='11'*16)
        actual=(root/'record.bin').read_bytes()
        assert actual==expected,'Actual C store/host full-record mismatch'
        slot.decode(actual)
        print(json.dumps(dict(bytes_matched=len(actual),actual_c_header_offsets=offsets,
                              record_crc32=slot.crc32(actual),hardware_validation=False)))


if __name__=='__main__':main()
