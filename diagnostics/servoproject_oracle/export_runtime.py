"""Export selected original ARM gains and same-input state vectors for a port."""
from pathlib import Path
import argparse
import json
import struct
from .runtime import Oracle,DEFAULTS


def export(build):
    oracle=Oracle(build)
    inputs=[];traces=[]
    # Initial output/main are both zero, making the explicitly zeroed filter
    # history identical to a first accepted main sample. Never imply arbitrary
    # uninitialized upstream storage has a reproducible reference behavior.
    for i in range(240):
        row=DEFAULTS|dict(time_us=60000+i*600,enabled=int(5<=i<220),main_position=i*.001,output_position=round(i*.001*16)/16,
            raw_phase12=(i*17)%4096,only_main=int(80<=i<100),internal_ff=int(i>=40),open_loop=int(160<=i<200),pwm_mode=int(180<=i<200),
            timing_event=int(i%30==0),new_reference=int(i%30==0),ref_position=.25 if i<120 else -.125,ref_velocity=2 if i<120 else -1,
            ref_ff=60 if i<120 else -45)
        inputs.append(row);traces.append(oracle.step(**row))
    selected=traces[5]
    floats={k:selected[k]for k in [*['L'+str(i)for i in range(7)],*['AInvK'+str(i)for i in range(3)]]}
    return dict(provenance=json.loads((Path(build)/'provenance.json').read_text()),
                config=json.loads((Path(build)/'coefficients.json').read_text()),selected=floats,
                selected_float32_bits={k:struct.unpack('<I',struct.pack('<f',v))[0]for k,v in floats.items()},
                input=inputs,trace=traces,hardware_qualified=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('build',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    a.output.write_text(json.dumps(export(a.build),indent=2)+'\n');print(a.output)
