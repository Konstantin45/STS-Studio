"""Extract retained STS acquisition/hardware primitives for the lean app.

No control, profile, or vtable implementation is retained. Angle acquisition
and its deadlines are retained; optional AS5600 diagnostics/CONF are absent.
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
    for name in ['servo_types.h','encoder_bus.h']:
        shutil.copyfile(src/name,out/name)
    for name in ['as5600.c','as5600.h']:
        (out/name).unlink(missing_ok=True)
    header=out/'encoder_bus.h';text=header.read_text()
    for line in ['int encoder_as_read(uint8_t *out,unsigned len);\n',
                 'int encoder_as_complete(uint8_t reg,uint16_t value);\n']:
        assert text.count(line)==1;text=text.replace(line,'')
    header.write_text(text+'\n/* Reference acquisition has no AS5600 diagnostics or CONF write API. */\n')
    here=Path(__file__).resolve().parent
    shutil.copyfile(here/'lean_board.h',out/'lean_board.h')
    text=(src/'encoder_bus.c').read_text()
    for header in ['kinematics.h','dual_feedback.h','cal_motion.h','profile.h','as5600.h']:
        text=text.replace('#include "'+header+'"','')
    text='#include "lean_board.h"\n#include "reference_i2c.h"\n'+text
    text=text[:text.index('/* One current snapshot, assembled on demand.')]
    text=text.replace('motion_deadline_irq(','lean_deadline_irq(').replace('profile_poll();','lean_profile_poll();')
    for line in ['    motion_poll();','    kinematics_watch_output(now);','    dual_watch(now);','    kinematics_sample(1,stock.latest,output_counts);','    dual_output_sample(stock.latest);','            if (prior) dual_motor_sample(now,delta,interval);','            kinematics_sample(0,now,angle);']:
        assert line in text; text=text.replace(line,'')
    text=text.replace('static uint16_t paired_output;','static uint16_t paired_output;\nstatic uint32_t total_output;')
    text=text.replace('        successful(&stock,now);\n        paired_output=output_counts;',
        '        int delta=(int)((output_counts-paired_output+2048u)&4095u)-2048;\n        total_output=stock.count ? total_output+(uint32_t)delta : output_counts;\n        successful(&stock,now);\n        paired_output=output_counts;')
    for name in ['encoder_as_read','encoder_as_complete']:
        text=text.replace(function(text,name),'')
    text=text.replace('    as_boot();\n','').replace('started, total_motor, last_diagnostic','started, total_motor')
    start=text.index('        /* A 2-byte diagnostic read')
    end=text.index('        if (motor_slack>0)',start)
    text=text[:start]+text[end:]
    text=text.replace('''            if (stock_pending==1) {
                ++stock.errors;
                stock_due=now+STOCK_PERIOD;
            }''','''            ++stock.errors;
            stock_due=now+STOCK_PERIOD;''')
    text=text.replace('(stock_pending==2 ? TIMEOUT/2 : TIMEOUT)','TIMEOUT')
    text=text.replace(' && !(bus[1]&0x200u)','')
    text=text.replace('            encoder_i2c_arr[EI2C_REG_ADDR]=0x0c;\n','')
    # The angle scheduler/deadlines/publication remain; both sensors share the
    # address/register/receive engine without optional AS transactions.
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
    text=text.replace('        lean_i2c_motor_start(reg);','    motor_start:\n        lean_i2c_motor_start(reg);')
    text=text.replace('if (reg == 3) { reg = 4; phase = BUS_FREE; break; }', 'if (reg == 3) { reg = 4; goto motor_start; }')
    text=text.replace('    ++motor.errors;', '    encoder_i2c_arr[0]=0;\n    ++motor.errors;')
    # Advance a completed byte at the same IRQ; STOP/BUSY is retried by the timer.
    text=text.replace('            phase=STOPPED;\n        }\n        break;\n        }\n    case STOPPED:','            phase=STOPPED;\n        }else break;\n        }\n        /* fall through */\n    case STOPPED:')
    # Bound both acquisition instants, not just the interval between publications.
    text=text.replace('latest, max_gap;', 'latest, previous_start;')
    text=text.replace('''    uint32_t gap = now - sensor->latest;
    if (sensor->count && gap > sensor->max_gap) sensor->max_gap = gap;
''','')
    text=text.replace('''            uint32_t interval=now-motor.latest;
            encoder_capture_drive(now,interval);''','''            uint32_t interval=now-motor.latest;
            if(motor.count && now-motor.previous_start>9000){
                lean_motor_gap();
                motor.count=0;
                __asm volatile ("msr primask,%0"::"r"(mask):"memory");
                abandon(now);return 0;
            }
            motor.previous_start=started;
            encoder_capture_drive(now,interval);''')
    text+='''
void lean_sensor_snapshot(struct lean_sensor_snapshot *s)
{
    /* Acquisition and PWM are IRQ-owned; copy their raw fields together. */
    uint32_t mask;asm volatile("mrs %0,primask\\n\\tcpsid i":"=r"(mask)::"memory");
    s->motor_tick=motor.latest;s->output_tick=stock.latest;
    s->motor_count=motor.count;s->output_count=stock.count;
    s->motor_errors=motor.errors;s->output_errors=stock.errors;
    s->motor_unwrapped=(int32_t)total_motor;s->output_unwrapped=(int32_t)total_output;
    s->motor_phase=previous_motor;s->output_raw=paired_output;
    s->valid=(motor.count!=0)|((stock.count!=0)<<1);
    s->pwm_tick=pwm_changed_at;s->pwm_sequence=pwm_sequence;s->physical_pwm=applied_pwm;
    s->now=clock_sample();
    asm volatile("msr primask,%0"::"r"(mask):"memory");
}
'''
    text+='\nextern uint8_t encoder_ctrl_arr[];\nvoid encoder_acquisition_irq(void)\n{\n    if(encoder_bus_tick())encoder_start_read(encoder_ctrl_arr);\n    encoder_read_complete(encoder_ctrl_arr);\n}\n'
    (out/'sensor_bus.c').write_text(text)
    i2c=(src/'i2c.c').read_text()
    names=['i2c_master_reset','i2c_start_reinit']
    header='''#include "servo_types.h"
#include "encoder_bus.h"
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
    output=header+function(encoder,'encoder_start_read')+function(encoder,'encoder_read_complete')
    for line in ['            if (encoder_as_complete(0,0)) return 0;\n',
                 '    if (encoder_as_complete(encoder_i2c_arr[EI2C_REG_ADDR],val)) return 0;\n']:
        assert output.count(line)==1;output=output.replace(line,'')
    (out/'sensor_output.c').write_text(output)
    main=(src/'main.c').read_text()
    motor=(src/'pid_motor.c').read_text()
    hardware='''#include "gd32f1x0.h"
#include "servo_types.h"
#include "encoder_bus.h"
#define DMA_CH3_BASE 0x40020044U
extern uint8_t encoder_i2c_arr[];
'''
    hardware+='\n'.join(function(main,n) for n in ['SystemInit','gpio_config_pin','timer0_hw_init'])
    # 8 kHz acquisition deadlines, while board ISR preserves the 1 kHz ADC cadence.
    hardware=hardware.replace('movs %0, #23','movs %0, #2')
    encoder_init=function(encoder,'encoder_init')
    a=encoder_init.index('    /* Configure NVIC for I2C0 error')
    b=encoder_init.index('    /* Enable I2C0 peripheral */',a)
    encoder_init=encoder_init[:a]+'''    /* This board's vector table uses IRQ23; the generic CMSIS ER enum is32. */
    NVIC_SetPriority((IRQn_Type)23,2);
    NVIC_EnableIRQ((IRQn_Type)23);

'''+encoder_init[b:]
    hardware+=encoder_init
    uart=function(motor,'usart1_dma_init')
    a=uart.index('    /* Look up baud rate */');b=uart.index('    /* Enable USART1 clock */',a)
    uart=uart[:a]+'    (void)baud_idx;\n    const uint32_t baud=1000000;\n\n'+uart[b:]
    hardware+=uart
    hardware+=function(i2c,'i2c_hw_init')
    (out/'hardware_init.c').write_text(hardware)
    # Existing ADC conversion/filter/protection inputs remain in their native
    # raw units. This driver does not invent a current-to-mA conversion.
    shutil.copyfile(src/'adc.c',out/'adc.c')
    result={'inputs':{n:hashlib.sha256((src/n).read_bytes()).hexdigest() for n in ['encoder_bus.c','encoder.c','i2c.c']},'reference_i2c':{n:hashlib.sha256((here/n).read_bytes()).hexdigest() for n in ['reference_i2c.c','reference_i2c.h']},'retained_i2c_functions':names,'changes':['replace old control/profile poll hooks','remove legacy kinematics publication','add atomic unwrapped output snapshot','share address/register/receive engine between MT6701 and AS5600','AS5600 RAW_ANGLE only; optional diagnostics and CONF writes unsupported'],'nonflashable':True}
    (out/'sensor-source-proof.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('firmware',type=Path);p.add_argument('out',type=Path);a=p.parse_args();prepare(a.firmware,a.out)
