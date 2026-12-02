"""Extract retained STS acquisition/hardware primitives for the lean app.

No control, profile, or vtable implementation is retained. The complete sensor
transaction state machines/deadlines are retained, with explicit safety hooks.
Generated files remain inspectable alongside hashes of their original inputs.
"""
from pathlib import Path
import hashlib,json,re,shutil


def function(text,name):
    match=re.search(r'\b'+name+r'\s*\([^;{}]*\)\s*\{',text)
    if not match:raise ValueError(name)
    start=text.rfind('\n',0,match.start())+1
    opening=match.end()-1;level=1
    for token in re.finditer(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|[{}]',text[opening+1:],re.S):
        if token[0]=='{':level+=1
        elif token[0]=='}':
            level-=1
            if not level:return text[start:opening+1+token.end()]+'\n'
    raise ValueError(name)


def prepare(firmware,out):
    out.mkdir(parents=True,exist_ok=True)
    src=firmware/'src'
    for name in ['servo_types.h','encoder_bus.h','as5600.h']:
        shutil.copyfile(src/name,out/name)
    here=Path(__file__).resolve().parent
    shutil.copyfile(here/'lean_board.h',out/'lean_board.h')
    text=(src/'encoder_bus.c').read_text()
    for header in ['kinematics.h','dual_feedback.h','cal_motion.h','profile.h']:
        text=text.replace('#include "'+header+'"','')
    text='#include "lean_board.h"\n#include "reference_i2c.h"\n'+text
    text=text[:text.index('/* One current snapshot, assembled on demand.')]
    text=text.replace('motion_deadline_irq(','lean_deadline_irq(').replace('motion_poll();','lean_deadline_poll();').replace('profile_poll();','lean_profile_poll();')
    for line in ['    kinematics_watch_output(now);','    dual_watch(now);','    kinematics_sample(1,stock.latest,output_counts);','    dual_output_sample(stock.latest);','            if (prior) dual_motor_sample(now,delta,interval);','            kinematics_sample(0,now,angle);']:
        assert line in text; text=text.replace(line,'')
    text=text.replace('static uint16_t paired_output;','static uint16_t paired_output;\nstatic uint32_t total_output;')
    text=text.replace('        successful(&stock,now);\n        paired_output=output_counts;',
        '        int delta=(int)((output_counts-paired_output+2048u)&4095u)-2048;\n        total_output=stock.count ? total_output+(uint32_t)delta : output_counts;\n        successful(&stock,now);\n        paired_output=output_counts;')
    # The scheduler/deadlines/publication remain unchanged; only the repeated
    # address/register/receive sequence now uses the same engine as AS5600.
    start=text.index('enum phase {')
    end=text.index(';',start)+1
    text=text[:start]+'enum phase { IDLE, BUS_FREE, TRANSFER, STOPPED };'+text[end:]
    start=text.index('        /* Stock completion has disabled')
    end=text.index('    case STOPPED:',start)
    text=text[:start]+'''        lean_i2c_motor_start(reg);
        phase=TRANSFER;
        break;
    case TRANSFER:
        {
        unsigned state=lean_i2c_motor_step();
        if(state==7){abandon(clock_now());return 0;}
        if(state==6){
            uint8_t byte=lean_i2c_motor_byte();
            if(reg==3)high=byte;else low=byte;
            phase=STOPPED;
        }
        break;
        }
'''+text[end:]
    text=text.replace('    ++motor.errors;', '    encoder_i2c_arr[0]=0;\n    ++motor.errors;')
    text+='''
void lean_sensor_snapshot(struct lean_sensor_snapshot *s)
{
    uint32_t mask;asm volatile("mrs %0,primask\\n\\tcpsid i":"=r"(mask)::"memory");
    *s=(struct lean_sensor_snapshot){clock_sample(),motor.latest,stock.latest,motor.count,stock.count,
        motor.errors,stock.errors,(int32_t)total_motor,(int32_t)total_output,pwm_changed_at,pwm_sequence,
        previous_motor,paired_output,applied_pwm};
    asm volatile("msr primask,%0"::"r"(mask):"memory");
}
'''
    (out/'sensor_bus.c').write_text(text)
    i2c=(src/'i2c.c').read_text()
    names=['i2c_master_reset','i2c_start_reinit']
    header='''#include "servo_types.h"
#include "encoder_bus.h"
#include "as5600.h"
extern uint8_t encoder_i2c_arr[];
void i2c_master_reset(uint8_t *);void i2c_start_reinit(uint8_t *);
'''
    shutil.copyfile(here/'reference_i2c.h',out/'reference_i2c.h')
    (out/'sensor_i2c.c').write_text((here/'reference_i2c.c').read_text()+'\n'+header+'\n'.join(function(i2c,n) for n in names))
    encoder=(src/'encoder.c').read_text()
    header='''#include "servo_types.h"
#include "encoder_bus.h"
extern uint8_t encoder_i2c_arr[];extern volatile uint8_t *const servo_regs;
uint8_t encoder_output_reversed;
void i2c_configure(uint8_t *);uint8_t i2c_get_state(uint8_t *);uint16_t i2c_read_data(uint8_t *);
'''
    (out/'sensor_output.c').write_text(header+function(encoder,'encoder_start_read')+function(encoder,'encoder_read_complete'))
    text=(src/'as5600.c').read_text().replace('#include "cal_motion.h"','#include "lean_board.h"')
    (out/'as5600.c').write_text(text)
    main=(src/'main.c').read_text()
    motor=(src/'pid_motor.c').read_text()
    hardware='''#include "gd32f1x0.h"
#include "servo_types.h"
#include "encoder_bus.h"
#define DMA_CH3_BASE 0x40020044U
extern uint8_t encoder_i2c_arr[];
extern const uint32_t baud_rate_config[];
'''
    hardware+='\n'.join(function(main,n) for n in ['SystemInit','gpio_config_pin','timer0_hw_init'])
    hardware+=function(encoder,'encoder_init')
    hardware+=function(motor,'usart1_dma_init')
    hardware+=function(i2c,'i2c_hw_init')
    (out/'hardware_init.c').write_text(hardware)
    # Existing ADC conversion/filter/protection inputs remain in their native
    # raw units. This driver does not invent a current-to-mA conversion.
    shutil.copyfile(src/'adc.c',out/'adc.c')
    result={'inputs':{n:hashlib.sha256((src/n).read_bytes()).hexdigest() for n in ['encoder_bus.c','encoder.c','i2c.c','as5600.c']},'reference_i2c':{n:hashlib.sha256((here/n).read_bytes()).hexdigest() for n in ['reference_i2c.c','reference_i2c.h']},'retained_i2c_functions':names,'changes':['replace old control/profile poll hooks','remove legacy kinematics publication','add atomic unwrapped output snapshot','share address/register/receive engine between MT6701 and AS5600'],'nonflashable':True}
    (out/'sensor-source-proof.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('firmware',type=Path);p.add_argument('out',type=Path);a=p.parse_args();prepare(a.firmware,a.out)
