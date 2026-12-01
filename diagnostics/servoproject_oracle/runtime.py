"""Execute the original ARM controller in Unicorn; no serial/device access."""
from pathlib import Path
import struct
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3,UC_ARM_REG_SP,UC_ARM_REG_LR,UC_ARM_REG_PC

FIELDS=['integral_before','integral','previous_velocity_reference','previous_velocity','previous_pwm','previous_limited_ref',
        'x_position','x_velocity','x_disturbance','predicted_position','predicted_velocity','predicted_disturbance',
        'velocity_reference','force_compensated_reference','nominal_observer_input','position_error','filtered_output','output_offset',
        'filter_q9','filter_last_main_q9','filter_wrap','model_u','model_y','limited_ref','damping',
        'reference_position','reference_velocity','reference_feedforward','next_position','next_velocity','next_feedforward',
        *['L'+str(i) for i in range(7)],*['AInvK'+str(i)for i in range(3)],
        'current_model_velocity','pending_integral','limited_duty','reference_time_offset_us','load_interval_us']
INPUT_FIELDS=['time_us','main_position','output_position','raw_phase12','enabled','open_loop','pwm_mode','only_main','internal_ff',
              'new_reference','ref_position','ref_velocity','ref_ff','timing_event','duty_cap','control_speed','velocity_speed',
              'filter_speed','inertia','outer_speed','outer_velocity_gain','backlash_size']
DEFAULTS=dict(time_us=0,main_position=0,output_position=0,raw_phase12=0,enabled=0,open_loop=0,pwm_mode=0,only_main=0,internal_ff=0,
              new_reference=0,ref_position=0,ref_velocity=0,ref_ff=0,timing_event=0,duty_cap=1023,control_speed=20,velocity_speed=80,
              filter_speed=640,inertia=1,outer_speed=10,outer_velocity_gain=0,backlash_size=0)


class Oracle:
    def __init__(self,directory):
        self.directory=Path(directory);self.uc=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
        self.uc.mem_map(0x08000000,0x200000);self.uc.mem_map(0x20000000,0x40000)
        blob=(self.directory/'NONFLASHABLE-upstream-oracle.elf').read_bytes()
        if blob[:7]!=b'\x7fELF\x01\x01\x01':raise ValueError('Expected little-endian ELF32.')
        phoff=struct.unpack_from('<I',blob,28)[0];entsize,count=struct.unpack_from('<HH',blob,42)
        for n in range(count):
            typ,offset,address,_,filesize,memsize,_,_=struct.unpack_from('<8I',blob,phoff+n*entsize)
            if typ==1 and memsize:self.uc.mem_write(address,blob[offset:offset+filesize]+bytes(memsize-filesize))
        self.symbols={}
        for line in (self.directory/'symbols.txt').read_text().splitlines():
            parts=line.split()
            if len(parts)==4:self.symbols[parts[3]]=int(parts[0],16)
        self.call('oracle_init')

    def call(self,name,*args):
        for reg,value in zip([UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3],args):self.uc.reg_write(reg,value&0xffffffff)
        stop=0x081ff000;self.uc.reg_write(UC_ARM_REG_SP,0x2003f000);self.uc.reg_write(UC_ARM_REG_LR,stop|1)
        self.uc.emu_start(self.symbols[name]|1,stop,count=4000000)
        if self.uc.reg_read(UC_ARM_REG_PC)!=stop:raise RuntimeError('Oracle did not return: '+name)

    def step(self,**kwargs):
        unknown=set(kwargs)-set(INPUT_FIELDS)
        if unknown:raise ValueError('Unknown inputs: '+str(unknown))
        values=DEFAULTS|kwargs;self.uc.mem_write(0x2003d000,struct.pack('<22f',*[values[k]for k in INPUT_FIELDS]))
        self.call('oracle_step',0x2003d000,0x2003d100)
        return dict(zip(FIELDS,struct.unpack('<'+str(len(FIELDS))+'f',self.uc.mem_read(0x2003d100,4*len(FIELDS)))))

    def seed(self,integral=0,velocity_reference=0,velocity=0,pwm=0,limited_ref=0,pending=0,predicted=(0,0,0)):
        self.uc.mem_write(0x2003d000,struct.pack('<9f',integral,velocity_reference,velocity,pwm,limited_ref,pending,*predicted))
        self.call('oracle_seed',0x2003d000)

    def force(self,index,force,friction):self.call('oracle_force',index,force,friction)


if __name__=='__main__':
    import argparse,json
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('build',type=Path);p.add_argument('--input',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    oracle=Oracle(a.build);rows=json.loads(a.input.read_text());traces=[oracle.step(**row)for row in rows]
    a.output.write_text(json.dumps(dict(inputs=rows,traces=traces,provenance=json.loads((a.build/'provenance.json').read_text())),indent=2)+'\n')
