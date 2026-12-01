"""Collect ALL numerical differences in the existing 22 ARM histories."""
from pathlib import Path
import argparse,inspect,json,math,struct,sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from diagnostics.servoproject_oracle import compare_port
from diagnostics.servoproject_oracle.runtime import FIELDS

def bits(value):return struct.unpack('<I',struct.pack('<f',value))[0]
def ordered(value):
    b=bits(value)
    return 0x80000000-(b&0x7fffffff) if b&0x80000000 else 0x80000000+b

class Metrics:
    def __init__(self):self.fields={};self.nonfinite=[];self.values=0;self.different=0
    def observe(self,label,frame,a,b):
        for field in FIELDS:
            if field=='model_u':continue
            self.values+=1;x,y=a[field],b[field]
            if not math.isfinite(x) or not math.isfinite(y):
                self.nonfinite.append(dict(history=label,frame=frame,field=field,reference=x,candidate=y));continue
            if bits(x)==bits(y):continue
            self.different+=1
            row=self.fields.setdefault(field,dict(different=0,max_absolute=0.,max_relative=0.,max_ulp=0))
            row['different']+=1;absolute=abs(x-y);ulp=abs(ordered(x)-ordered(y))
            witness=dict(history=label,frame=frame,reference=x,candidate=y,reference_bits=bits(x),candidate_bits=bits(y))
            if absolute>row['max_absolute']:row['max_absolute']=absolute;row['absolute_witness']=witness
            if x and absolute/abs(x)>row['max_relative']:row['max_relative']=absolute/abs(x);row['relative_witness']=witness
            if ulp>row['max_ulp']:row['max_ulp']=ulp;row['ulp_witness']=witness

def compare(original,candidate,out,history_source=None):
    metrics=Metrics()
    # Reuse the maintained histories verbatim; only insert an observation hook.
    source=inspect.getsource(compare_port.compare)
    needle='a=reference.step(**row);b=candidate.step(**row)'
    assert source.count(needle)==1
    source=source.replace(needle,needle+'\n            metrics.observe(label,i,a,b)')
    namespace=dict(vars(compare_port));namespace['metrics']=metrics
    if history_source is not None:
        namespace['export']=lambda unused:compare_port.export(history_source)
    exec(source,namespace)
    result=namespace['compare'](original,candidate)
    assert len(result['suites'])==22 and metrics.values==44640
    result.update(values=metrics.values,different_values=metrics.different,nonfinite=metrics.nonfinite,
                  all_field_differences=metrics.fields,bitwise_equal=result['passed'],
                  interpretation='Numerical difference measurement, NOT acceptance or physical equivalence')
    result['original_elf_sha256']=__import__('hashlib').sha256((original/'NONFLASHABLE-upstream-oracle.elf').read_bytes()).hexdigest()
    result['candidate_elf_sha256']=__import__('hashlib').sha256((candidate/'NONFLASHABLE-upstream-oracle.elf').read_bytes()).hexdigest()
    if history_source is not None:
        result['history_source_elf_sha256']=__import__('hashlib').sha256((history_source/'NONFLASHABLE-upstream-oracle.elf').read_bytes()).hexdigest()
    out.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(histories=22,values=metrics.values,different=metrics.different,nonfinite=len(metrics.nonfinite),
          bitwise_equal=result['passed'],largest_absolute=sorted([(k,v['max_absolute'])for k,v in metrics.fields.items()],key=lambda x:x[1],reverse=True)[:8]),indent=2))
    if metrics.nonfinite:raise SystemExit('Nonfinite state encountered')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('original',type=Path);p.add_argument('candidate',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--history-source',type=Path);a=p.parse_args()
    compare(a.original,a.candidate,a.output,a.history_source)
