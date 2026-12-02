"""Bit-compare actual selected ARM setup against loaded coefficients; no I/O."""
from pathlib import Path
import argparse, hashlib, json, struct, sys

ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT))
from research.servoproject_sts.timing_core import ArmImage
from host import servoproject_profile as codec
from host.test_servoproject_profile import fixture
from diagnostics.servoproject_oracle import compare_port,export_runtime
from diagnostics.servoproject_oracle.runtime import DEFAULTS,INPUT_FIELDS,FIELDS
from unicorn.arm_const import UC_ARM_REG_R0

PROFILE,FRAME,GAINS,VALUES,INPUT,SNAPSHOT,DIAGNOSTICS=0x08100000,0x2003d000,0x2003d100,0x2003d120,0x2003d200,0x2003d400,0x2003d800


def bits(value):return struct.unpack('<I',struct.pack('<f',value))[0]
def gain_bytes(g):return struct.pack('<fHH4B',g['inertia'],g['velocity_speed'],g['filter_speed'],g['position_speed'],g['outer_speed'],g['outer_velocity_gain'],g['backlash_size'])
def gains(row):
    r=DEFAULTS|row
    return dict(inertia=r['inertia'],velocity_speed=r['velocity_speed'],filter_speed=r['filter_speed'],
        position_speed=r['control_speed'],outer_speed=r['outer_speed'],outer_velocity_gain=r['outer_velocity_gain'],backlash_size=r['backlash_size'])


class Core(ArmImage):
    def __init__(self,directory,body):
        super().__init__(directory,'NONFLASHABLE-cpp-core.elf')
        self.body=body;self.uc.mem_write(PROFILE,body);self.uc.mem_write(FRAME,bytes(12))
    def healthy(self):self.call('sp_cpp_healthy');return bool(self.uc.reg_read(UC_ARM_REG_R0))
    def initialize(self,position=0.,units=4096.):
        self.uc.mem_write(FRAME,struct.pack('<ffH2x',position,position,0))
        self.call('core_test_init_units',PROFILE,FRAME,bits(units));return self.healthy()
    def prepare(self,g,value,profile_crc=None):
        self.uc.mem_write(GAINS,gain_bytes(g));self.uc.mem_write(VALUES,value)
        self.call('sp_setup_prepare',PROFILE,GAINS,VALUES,codec.crc32(self.body) if profile_crc is None else profile_crc)
        return bool(self.uc.reg_read(UC_ARM_REG_R0))
    def derive(self,g):
        self.uc.mem_write(GAINS,gain_bytes(g));self.call('sp_setup_derive',GAINS,VALUES)
        if not self.uc.reg_read(UC_ARM_REG_R0):return None
        return bytes(self.uc.mem_read(VALUES,48))
    def snapshot(self):
        self.call('sp_setup_snapshot',SNAPSHOT);count=self.uc.reg_read(UC_ARM_REG_R0)
        assert count<256
        values=bytes(self.uc.mem_read(SNAPSHOT,count*4))
        self.call('core_test_diagnostics',DIAGNOSTICS)
        return values+bytes(self.uc.mem_read(DIAGNOSTICS,28))
    def replay(self,row):
        r=DEFAULTS|row;assert r['duty_cap']==1023
        self.uc.mem_write(INPUT,struct.pack('<22f',*[r[k] for k in INPUT_FIELDS]))
        self.call('sp_setup_replay',INPUT)
    def seed(self,g):
        values=[g.get(k,0) for k in ('integral','velocity_reference','velocity','pwm','limited_ref','pending')]
        self.uc.mem_write(INPUT,struct.pack('<9f',*values,*g.get('predicted',(0,0,0))))
        self.call('sp_setup_seed',INPUT)
    def bank(self,time,integers=None,characters=None):
        self.call('core_test_clock',time)
        ii,cc=[0]*16,[0]*16;im=cm=0
        for index,value in (integers or {}).items():ii[index]=value&65535;im|=1<<index
        for index,value in (characters or {}).items():cc[index]=value&255;cm|=1<<index
        self.uc.mem_write(INPUT,struct.pack('<16H',*ii));self.uc.mem_write(INPUT+32,bytes(cc))
        self.call('sp_cpp_receive_bank',0,INPUT,INPUT+32,im,cm)
    def step(self,time,main=0.,output=0.):
        self.uc.mem_write(FRAME,struct.pack('<ffH2x',main,output,0));self.call('core_test_step',time,FRAME)


def source_histories(source_build):
    """Record the maintained 22 histories verbatim, without changing their loops."""
    records=[]
    class Recorder:
        def __init__(self,*unused):self.events=[];self.maps={};records.append(self)
        def step(self,**row):self.events.append(('step',row));return dict.fromkeys(FIELDS,0.)
        def seed(self,**row):self.events.append(('seed',row))
        def force(self,index,force,friction):self.maps[index]=(force,friction)
    old_a,old_b=compare_port.Oracle,export_runtime.Oracle
    try:
        compare_port.Oracle=export_runtime.Oracle=Recorder
        report=compare_port.compare(source_build,source_build)
    finally:compare_port.Oracle,export_runtime.Oracle=old_a,old_b
    assert len(report['suites'])==22 and len(records)==45
    return [(suite['name'],record) for suite,record in zip(report['suites'],records[1::2])]


def compare(build,source_build):
    generator,args=fixture();initial=gains({})
    args.update(force=[0]*512,friction=[0]*512,output=[0]*1025,maximum_velocity=20000.,
                internal_ff=False,initial_gains=initial)
    body,_=codec.from_artifacts(generator,**args);base=codec.decode(body);base['friction']=[0]*512
    suites=[];cache={};exported={};total=0
    def run(name,events,maps=None):
        nonlocal total
        p=codec.decode(codec.encode(base))
        for index,pair in (maps or {}).items():p['force'][index],p['friction'][index]=pair
        body=codec.encode(p);identity=hashlib.sha256(body).hexdigest()
        oracle=Core(build/'reference/trace',body);assert oracle.initialize()
        reference=Core(build/'reference/trace',body);loaded=Core(build/'loaded/trace',body)
        def coefficients(g):
            key=(identity,gain_bytes(g))
            if key not in cache:
                cache[key]=oracle.derive(g)
                assert cache[key] is not None,('invalid original gain',name,g)
                exported[identity+':'+key[1].hex()]=cache[key].hex()
            return cache[key]
        assert loaded.prepare(initial,coefficients(initial));assert reference.initialize() and loaded.initialize()
        comparisons=0;trace=hashlib.sha256()
        def equal(label):
            nonlocal comparisons,total
            a,b=reference.snapshot(),loaded.snapshot()
            if a!=b:
                words=[(i,hex(x),hex(y)) for i,(x,y) in enumerate(zip(struct.unpack('<'+'I'*(len(a)//4),a),struct.unpack('<'+'I'*(len(b)//4),b))) if x!=y]
                raise AssertionError((name,label,words[:12]))
            assert reference.healthy() and loaded.healthy(),(name,label,'fault')
            comparisons+=len(a)//4;total+=len(a)//4;trace.update(a)
        equal('initial')
        last=initial
        for index,(operation,row) in enumerate(events):
            if operation=='seed':
                reference.seed(row);loaded.seed(row)
            else:
                g=gains(row)
                if gain_bytes(g)!=gain_bytes(last):assert loaded.prepare(g,coefficients(g));last=g
                reference.replay(row);loaded.replay(row)
            equal(index)
        suites.append(dict(name=name,events=len(events),compared_words=comparisons,trace_sha256=trace.hexdigest()))
    for name,record in source_histories(source_build):run(name,record.events,record.maps)
    # Change each source setting while enabled; old L/K must survive until the
    # following disabled->enabled transition, including intervening released steps.
    events=[];row=DEFAULTS.copy()
    for number,g in enumerate((gains({}),gains(dict(control_speed=50,velocity_speed=200,filter_speed=1600,inertia=1.8,outer_speed=30,outer_velocity_gain=7,backlash_size=3)),
                              gains(dict(control_speed=1,velocity_speed=4,filter_speed=32,inertia=2.5,outer_speed=0,outer_velocity_gain=255,backlash_size=4)))):
        row.update(control_speed=g['position_speed'],velocity_speed=g['velocity_speed'],filter_speed=g['filter_speed'],inertia=g['inertia'],
                   outer_speed=g['outer_speed'],outer_velocity_gain=g['outer_velocity_gain'],backlash_size=g['backlash_size'])
        for enabled in (1,1,1,0,0,1,1,0):
            index=len(events);events.append(('step',row|dict(time_us=index*600,enabled=enabled,main_position=index/1380.,output_position=index/1380.,new_reference=1,ref_position=.5,ref_velocity=2,ref_ff=23)))
    run('deferred_gain_changes_and_reenable',events)
    events=[]
    for field,scale,offset,start in [('control_speed',1,0,0),('velocity_speed',4,0,1),
        ('filter_speed',32,0,1),('inertia',1/128,1,0),('outer_speed',1,0,0),
        ('outer_velocity_gain',1,0,0),('backlash_size',1,0,0)]:
        for value in range(start,256):
            for enabled in (0,1):
                events.append(('step',DEFAULTS|{field:value*scale+offset,'enabled':enabled,'time_us':len(events)*600}))
    # Byte fields other than inertia remain integer-valued in the C interface.
    for _,row in events:
        for field in ('control_speed','velocity_speed','filter_speed','outer_speed','outer_velocity_gain','backlash_size'):row[field]=int(row[field])
    run('each_wire_gain_byte_disabled_then_enabled',events)
    run('uint16_profile_filter_boundary',[
        ('step',DEFAULTS|dict(enabled=0,control_speed=50,velocity_speed=200,filter_speed=65535)),
        ('step',DEFAULTS|dict(time_us=600,enabled=1,control_speed=50,velocity_speed=200,filter_speed=65535))])
    # Exercise the actual source bank handler's sticky settings and deferred
    # enable path, not just direct setters in the maintained runtime corpus.
    body=codec.encode(base);oracle=Core(build/'reference/trace',body);assert oracle.initialize()
    first=oracle.derive(initial);reference=Core(build/'reference/trace',body);loaded=Core(build/'loaded/trace',body)
    assert loaded.prepare(initial,first) and reference.initialize() and loaded.initialize()
    bank_states=[]
    def bank_equal():
        a,b=reference.snapshot(),loaded.snapshot();assert a==b,'source bank state mismatch'
        assert reference.healthy() and loaded.healthy();bank_states.append(a)
    bank_equal()
    for m in (reference,loaded):m.bank(100,{0:16,1:8,2:20});m.step(600)
    bank_equal()
    changed=gains(dict(control_speed=50,velocity_speed=200,filter_speed=1600,inertia=1.5,outer_speed=30,outer_velocity_gain=7,backlash_size=3))
    assert loaded.prepare(changed,oracle.derive(changed))
    for m in (reference,loaded):m.bank(700,{0:24,1:8,2:20},{3:50,4:50,5:50,10:64,6:30,7:7,8:3});m.step(1200)
    bank_equal()
    for m in (reference,loaded):m.bank(1300);m.step(1800)
    bank_equal()
    # Source position LOAD leaves the effort-changed bit sticky; the first
    # empty packet consumes it as open-loop. The second actually disables.
    assert struct.unpack_from('<I',bank_states[-1],8)[0]==1
    for m in (reference,loaded):m.bank(1900);m.step(2400)
    bank_equal();assert struct.unpack_from('<I',bank_states[-1],8)[0]==0
    for m in (reference,loaded):m.bank(2500,{0:32,1:0,2:-10});m.step(3000)
    bank_equal()
    assert struct.unpack_from('<I',bank_states[-1],8)[0]==1
    reference.call('sp_setup_export',VALUES)
    assert bytes(reference.uc.mem_read(VALUES,48))==oracle.derive(changed)!=first
    suites.append(dict(name='source_bank_deferred_settings',events=len(bank_states),compared_words=sum(len(x)//4 for x in bank_states),
                       trace_sha256=hashlib.sha256(b''.join(bank_states)).hexdigest()))
    total+=suites[-1]['compared_words']
    initial_states=[]
    for position in (8192.,-8193.,4000000.):
        reference=Core(build/'reference/trace',body);loaded=Core(build/'loaded/trace',body)
        assert loaded.prepare(initial,first)
        assert reference.initialize(position,4096/345) and loaded.initialize(position,4096/345)
        for frame in range(11):
            a,b=reference.snapshot(),loaded.snapshot();assert a==b,('initial unwrapped position',position,frame)
            assert reference.healthy() and loaded.healthy();initial_states.append(a)
            reference.step((frame+1)*600,position,position);loaded.step((frame+1)*600,position,position)
    suites.append(dict(name='unwrapped_initial_positions',events=len(initial_states),compared_words=sum(len(x)//4 for x in initial_states),
                       trace_sha256=hashlib.sha256(b''.join(initial_states)).hexdigest()))
    total+=suites[-1]['compared_words']
    rejected=[]
    for field,value in (('velocity_speed',0),('filter_speed',0),('inertia',.5)):
        g=initial|{field:value};assert oracle.derive(g) is None
        m=Core(build/'loaded/trace',body)
        assert not m.prepare(g,first) and not m.initialize()
        rejected.append('invalid_source_gain_'+field)
    for label,offset,value,fmt in [('nan_gain',0,float('nan'),'f'),('negative_gain',0,-1.,'f'),
                                  ('bad_period_low',40,199,'I'),('bad_period_high',40,16001,'I'),
                                  ('bad_filter_negative',44,-1,'i'),('bad_filter_high',44,512,'i'),
                                  ('backlash_tuple_mismatch',24,99.,'f')]:
        m=Core(build/'loaded/trace',body);bad=bytearray(first);struct.pack_into('<'+fmt,bad,offset,value)
        assert not m.prepare(initial,bytes(bad)) and not m.initialize(),label;rejected.append(label)
    m=Core(build/'loaded/trace',body);assert not m.initialize();rejected.append('missing_cache')
    p=codec.decode(body);p['force'][0]=1;different=codec.encode(p)
    m=Core(build/'loaded/trace',different)
    assert not m.prepare(initial,first,codec.crc32(body)) and not m.initialize()
    rejected.append('old_payload_envelope_with_new_profile')
    m=Core(build/'loaded/trace',body);assert m.prepare(initial,first)
    changed_body=bytearray(body);changed_body[0]^=1;m.uc.mem_write(PROFILE,bytes(changed_body))
    assert not m.initialize();rejected.append('changed_profile_same_address')
    m=Core(build/'loaded/trace',body);assert m.prepare(initial,first) and m.initialize()
    m.replay(DEFAULTS|dict(enabled=1,control_speed=50,velocity_speed=200,filter_speed=1600))
    assert not m.healthy();rejected.append('stale_gain_tuple_on_enable')
    m=Core(build/'loaded/trace',body);assert m.prepare(initial,first) and m.initialize()
    bad=bytearray(first);struct.pack_into('<I',bad,40,800)
    assert m.prepare(initial,bytes(bad));m.replay(DEFAULTS|dict(enabled=1))
    assert not m.healthy();rejected.append('changed_clock_after_construction')
    result=dict(bitwise_equal=True,suites=suites,compared_words=total,exact_arm_coefficients=exported,rejected_cache_cases=rejected,
        build=json.loads((build/'build-proof.json').read_text()),scope='Current guarded source seam; unchanged maintained 22 input histories plus actual gain transitions. No hardware qualification.')
    (build/'comparison.json').write_text(json.dumps(result,indent=2)+'\n')
    summary={k:v for k,v in result.items() if k!='exact_arm_coefficients'}
    summary.update(setup_tuple_count=len(exported),setup_export_sha256=hashlib.sha256(json.dumps(exported,sort_keys=True,separators=(',',':')).encode()).hexdigest(),
                   full_comparison_sha256=hashlib.sha256((build/'comparison.json').read_bytes()).hexdigest())
    (build/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(dict(bitwise_equal=True,histories=len(suites),compared_words=total,setup_tuples=len(exported),saved_flash=result['build']['saved_flash']),indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('build',type=Path);p.add_argument('source_corpus',type=Path)
    a=p.parse_args();compare(a.build,a.source_corpus)
