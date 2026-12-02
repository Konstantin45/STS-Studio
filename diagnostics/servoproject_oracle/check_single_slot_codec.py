"""Compile the supplied read-only SP4 store and compare all 5120 host bytes."""
import argparse
import hashlib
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
    parser.add_argument('--body',type=Path,help='Exact model body; use derived 4892-byte body for a loaded-setup store')
    args=parser.parse_args()
    if args.body:body=args.body.read_bytes()
    else:
        generator,settings=fixture()
        body,_=profile.from_artifacts(generator,**settings)
    native=bytearray(49);native[0]=3;native[3]=9;native[4]=3;native[5]=1;native[8]=1
    native[11:13]=b'\xff\x0f';native[16]=120;native=bytes(native)
    with tempfile.TemporaryDirectory() as directory:
        root=Path(directory);(root/'body.bin').write_bytes(body);(root/'native.bin').write_bytes(native)
        subprocess.run([args.compiler,'-std=c11','-Wall','-Wextra','-Werror','-I',str(args.store.resolve()),
            str(Path(__file__).with_name('slot_codec_oracle.c')), '-o',str(root/'oracle')],check=True)
        result=subprocess.run([str(root/'oracle'),str(root/'body.bin'),str(root/'native.bin'),str(root/'record.bin')],check=True,capture_output=True,text=True)
        offsets=list(map(int,result.stdout.split()))
        assert offsets==[16,len(body),5048,49,5112,5118],offsets
        expected=slot.encode(body,native49=native,generation=19)
        actual=(root/'record.bin').read_bytes()
        assert actual==expected,'Actual C store/host full-record mismatch'
        slot.decode(actual)
        print(json.dumps(dict(bytes_matched=len(actual),actual_c_header_offsets=offsets,
                              model_sha256=hashlib.sha256(body).hexdigest(),
                              record_sha256=hashlib.sha256(actual).hexdigest(),hardware_validation=False)))


if __name__=='__main__':main()
