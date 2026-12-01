"""Record pinned, unmodified ServoProject inputs for offline builds."""
from pathlib import Path
import argparse
import hashlib
import json
import subprocess

REVISION='7a80c914be54e71f6d608ed3854188e269883d7c'
HERE=Path(__file__).resolve().parent

def verify(directory):
    manifest=json.loads((directory/'manifest.json').read_text())
    if manifest['revision']!=REVISION:
        raise ValueError('Unexpected ServoProject revision')
    for name,expected in manifest['files'].items():
        actual=hashlib.sha256((directory/name).read_text().encode()).hexdigest()
        if actual!=expected:
            raise ValueError('Changed pinned source: '+name)
    return manifest

def vendor(source):
    revision=subprocess.check_output(['git','-C',str(source),'rev-parse','HEAD'],text=True).strip()
    if revision!=REVISION:
        raise ValueError('Expected pinned ServoProject checkout')
    destination=HERE/'upstream'
    paths=[source/'LICENSE.txt']
    for folder in ('Control','Communication'):
        paths+=sorted((source/'ArduinoSketch/src'/folder).glob('*.cpp'))
        paths+=sorted((source/'ArduinoSketch/src'/folder).glob('*.h'))
    paths += [source/'ArduinoSketch/src'/name for name in
              ('ArduinoC++BugFixes.h','adam_stl.h','SampleAveragingHandler.h')]
    files={}
    for path in paths:
        name=path.relative_to(source).as_posix()
        blob=subprocess.check_output(['git','-C',str(source),'show',REVISION+':'+name])
        text=blob.decode().replace('\r\n','\n')
        target=destination/name;target.parent.mkdir(parents=True,exist_ok=True)
        target.write_text(text,newline='\n')
        files[name]=hashlib.sha256(text.encode()).hexdigest()
    manifest=dict(repository='https://github.com/adamb314/ServoProject',revision=REVISION,
                  author='Adam Backstrom',license='CC BY 3.0 US',hash_encoding='UTF-8, LF',files=files)
    (destination/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',newline='\n')
    verify(destination)
    print('Verified',len(files),'pinned original files')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('source',type=Path,nargs='?');a=p.parse_args()
    if a.source:vendor(a.source)
    else:print('Verified',len(verify(HERE/'upstream')['files']),'pinned original files')
