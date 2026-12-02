#include "board_control.h"
#include "servo_types.h"
#include "lean_registers.h"
#include "sample_check.h"
#include <math.h>
#include <string.h>

#ifdef __arm__
/* The native planner's operand is nonnegative; retain the same pinned sqrt core without errno. */
extern float __ieee754_sqrtf(float);
#else
#define __ieee754_sqrtf sqrtf
#endif

extern struct sb_state source_bank;
extern uint8_t servo_regs_arr[88],i2c_ctrl_arr[48];
extern volatile uint32_t adc_temperature_sample;
extern void timer0_hw_init(uint8_t *),i2c_hw_init(uint8_t *);
extern uint8_t adc_linearize_temp(uint8_t *,int32_t);
extern int16_t adc_read_current(uint8_t *);
extern uint8_t adc_read_voltage(uint8_t *);

#ifdef BOARD_CONTROL_TEST
#define MMIO(address) (*board_test_register(address))
#define MMIO8(address) (*board_test_register(address))
#define LOCAL
#else
#define MMIO(address) (*(volatile uint32_t *)(uintptr_t)(address))
#define MMIO8(address) (*(volatile uint8_t *)(uintptr_t)(address))
#define LOCAL static
#endif

enum { SENSOR_AGE=18000, CURRENT_AGE=18000, VOLTAGE_AGE=120000,
       TEMPERATURE_AGE=2400000, PWM_TIMER=0x40012c00u, ADC=0x40012400u,
       GPIO=0x48000000u };
static const struct sp_profile *profile;
static struct lean_sensor_snapshot frame;
static uint32_t generation,loop_tick,next_tick,applied_tick,applied_sequence;
static uint32_t pending_tick,pending_sequence;
static uint32_t micro_tick,micro_total,micro_remainder;
static volatile uint32_t faults,current_tick,voltage_tick,temperature_tick;
static volatile uint32_t temperature_observation;
static volatile int16_t current_native;
static volatile int16_t current_delta;
static volatile uint8_t current_valid,voltage_valid,temperature_samples,native_enabled;
static uint16_t adc_counter;
static uint16_t older_temperature,previous_temperature;
static uint16_t temperature_filter;
static uint8_t bound;
static float native_position,native_velocity,native_goal;
static uint32_t native_due;
static int32_t native_goal_count;
/* Declared by the source core adapter; no former PID/planner is linked. */
extern bool sp_cpp_healthy(void);
extern void sp_cpp_unbind(void);
extern void sp_cpp_native_reference(float,float,int,unsigned,bool);
extern void sp_cpp_native_state(float *,float *,int *);
extern uint32_t sp_cpp_reference_version(void);

uint32_t board_lock(void *unused)
{
    (void)unused;
    uint32_t key=0;
#ifndef BOARD_CONTROL_TEST
    __asm volatile("mrs %0,primask\ncpsid i":"=r"(key)::"memory");
#endif
    return key;
}
void board_unlock(void *unused,uint32_t key)
{
    (void)unused;
#ifndef BOARD_CONTROL_TEST
    __asm volatile("msr primask,%0"::"r"(key):"memory");
#else
    (void)key;
#endif
}
uint32_t board_ticks(void *unused){(void)unused;return encoder_ticks();}
uint32_t board_micros(void *unused)
{
    (void)unused;
    uint32_t key=board_lock(0),now=encoder_ticks();
    uint32_t elapsed=now-micro_tick;
    micro_tick=now;
    micro_total+=elapsed/6;
    micro_remainder+=elapsed%6;
    micro_total+=micro_remainder/6;
    micro_remainder%=6;
    uint32_t result=micro_total;
    board_unlock(0,key);
    return result;
}

float board_output_position(const struct sp_profile *p,int32_t unwrapped)
{
    unsigned raw=(uint32_t)unwrapped&4095u;
    uint16_t sensor=(uint16_t)(raw*16u);
    float scale=p->output_scaling;
    if(scale<0)sensor=65535u-sensor;
    int t=((sensor/16)*1025+32)/64,i=t/64;
    if(i>1023)i=1023;
    t-=i*64;
    int correction=p->output[i]*(64-t)+p->output[i+1]*t;
    correction=(correction+(correction<0?-2:2))/4;
    float magnitude=scale<0 ? -scale:scale;
    return (sensor-correction)*magnitude+(unwrapped-(int32_t)raw)*(16.0f*scale);
}
struct sp_cpp_frame board_frame(const struct sp_profile *p,const struct lean_sensor_snapshot *s,bool reversed)
{
    float main=s->motor_unwrapped*(4.0f*p->output_scaling/BOARD_GEAR_RATIO);
    return (struct sp_cpp_frame){reversed ? -main:main,
        board_output_position(p,s->output_unwrapped),(uint16_t)(s->motor_phase/4)};
}
unsigned board_pwm_value(const uint16_t table[256],unsigned nominal)
{
    unsigned t=nominal*255,i=t/1023;
    if(i>254)i=254;
    t-=i*1023;
    unsigned value=(table[i]*(1023-t)+table[i+1]*t+511)/1023;
    return (value*BOARD_PWM_PERIOD+511)/1023;
}
int board_pwm_limit(const uint16_t table[256],int nominal,unsigned cap)
{
    if(nominal>1023)nominal=1023;
    if(nominal<-1023)nominal=-1023;
    unsigned magnitude=nominal<0 ? -nominal:nominal;
    if(board_pwm_value(table,magnitude)>cap){
        unsigned low=0,high=magnitude;
        while(low<high){
            unsigned mid=(low+high+1)/2;
            if(board_pwm_value(table,mid)<=cap)low=mid;else high=mid-1;
        }
        magnitude=low;
    }
    return nominal<0 ? -(int)magnitude:(int)magnitude;
}

static unsigned word(unsigned address)
{return servo_regs_arr[address]|(unsigned)servo_regs_arr[address+1]<<8;}
static unsigned read_word(const uint8_t *p){return p[0]|(unsigned)p[1]<<8;}
__attribute__((noipa)) static int signed_word(unsigned value,unsigned sign){return value&sign ? -(int)(value&~sign):(int)value;}
__attribute__((noipa)) static bool native_count(float value,int32_t *out)
{
    if(!(value>=-2147483648.0f && value<2147483648.0f))return false;
    *out=(int32_t)value;return true;
}
__attribute__((noipa)) static int status_count(float value,int offset)
{
    if(value>32766+offset)return 32766;
    if(value<-32766+offset)return -32766;
    return (int)value-offset;
}
static int native_speed(float value,unsigned deadzone)
{
    unsigned divisor=servo_regs_arr[82];
    int speed=status_count(value/(divisor ? divisor:1),0);
    if((unsigned)(speed<0 ? -speed:speed)<deadzone)return 0;
    if(speed>655)return 32766;
    if(speed<-655)return -32766;
    return speed*50; /* Config 0x0c: integer sample/planner delta, then x50. */
}
static void write_word(uint8_t *p,int value,unsigned sign)
{
    unsigned encoded=value<0 ? (unsigned)-value|sign:(unsigned)value;
    p[0]=(uint8_t)encoded;p[1]=(uint8_t)(encoded>>8);
}
bool board_released(void)
{return !native_enabled && !(MMIO(GPIO+0x14)&64u);}
__attribute__((noipa)) void board_release(void *unused,uint32_t reason)
{
    (void)unused;
    uint32_t key=board_lock(0);
    MMIO(GPIO+0x28)=64;
    MMIO(PWM_TIMER+0x34)=MMIO(PWM_TIMER+0x3c)=0;
    faults|=reason;
    native_enabled=0;
    servo_regs_arr[SR_TORQUE_ENABLE]=0;
    board_unlock(0,key);
}
struct board_async_snapshot {
    uint32_t now,current_tick,voltage_tick,temperature_tick,faults,temperature_observation;
    int16_t current;
    uint8_t current_valid,voltage_valid,temperature_samples,alarms,released;
};
static void async_snapshot(struct board_async_snapshot *s)
{
    uint32_t key=board_lock(0);
    s->current_tick=current_tick;s->current=current_native;s->current_valid=current_valid;
    s->voltage_tick=voltage_tick;s->voltage_valid=voltage_valid;
    s->temperature_tick=temperature_tick;s->temperature_samples=temperature_samples;
    s->temperature_observation=temperature_observation;
    s->alarms=servo_regs_arr[SR_ERROR_FLAGS];s->faults=faults;s->released=board_released();
    s->now=encoder_ticks(); /* No captured ADC tick may lie after this time. */
    board_unlock(0,key);
}
static bool adc_alarm(const struct board_async_snapshot *s)
{
    return !s->voltage_valid || s->temperature_samples<3 ||
        s->now-s->voltage_tick>VOLTAGE_AGE || s->now-s->temperature_tick>TEMPERATURE_AGE || s->alarms;
}
static uint32_t health(const struct lean_sensor_snapshot *s)
{
    struct board_async_snapshot a;async_snapshot(&a);
    uint32_t now=a.now;
    uint32_t result=0;
    if(!sample_fresh(now,s->motor_tick,SENSOR_AGE,s->motor_count) ||
       !sample_fresh(now,s->output_tick,SENSOR_AGE,s->output_count))result|=SB_F_SENSOR;
    unsigned current_limit=word(SR_MAX_CURRENT_LO);
    if(!sample_fresh(now,a.current_tick,CURRENT_AGE,a.current_valid) || !current_limit ||
       sample_magnitude(a.current)>current_limit)result|=SB_F_CURRENT;
    if(adc_alarm(&a))result|=SB_F_ALARM;
    if((servo_regs_arr[SR_CONFIG]&0x60)!=0)result|=SB_F_PROFILE;
    return result;
}

LOCAL int board_output(void *unused,int nominal,bool damping,bool brake)
{
    (void)unused;
    /* Electrical active damping is not established for this board. Preserve
     * ordinary drive; a source brake request releases the physical gate. */
    (void)damping;
    if(!bound || faults || brake){board_release(0,0);return 0;}
    unsigned cap;
    if(source_bank.ready && source_bank.leased)cap=sb_output_cap_now(&source_bank);
    else cap=native_enabled ? word(SR_MAX_OUTPUT_LO):0;
    unsigned saved=word(SR_MAX_TORQUE_LO);
    if(saved<cap)cap=saved;
    if(cap>BOARD_PWM_MAX)cap=BOARD_PWM_MAX;
    if(!cap){board_release(0,0);return 0;}
    /* Immutable table math must not delay UART/ADC IRQs. Recheck after it. */
    int limited=board_pwm_limit(profile->pwm,nominal,cap);
    unsigned duty=board_pwm_value(profile->pwm,limited<0 ? -limited:limited);
    if(duty>cap){board_release(0,SB_F_PWM);return 0;}
    int direction=limited;
    if(profile->flags&SP_PWM_INVERTED)direction=-direction;
    if(!(servo_regs_arr[SR_CONFIG]&1))direction=-direction;
    struct lean_sensor_snapshot live;
    lean_sensor_snapshot(&live);
    uint32_t reason=health(&live);
    uint32_t key=board_lock(0);
    /* ADC/deadline IRQs latch faults; voltage/temperature IRQs update alarms. */
    if(servo_regs_arr[SR_ERROR_FLAGS])reason|=SB_F_ALARM;
    if(reason || faults){board_release(0,reason);board_unlock(0,key);return 0;}
    if(!(MMIO(GPIO+0x14)&64u)){
        /* Retain the proven symmetric bootstrap charge before enabling drive. */
        MMIO(PWM_TIMER+0x34)=MMIO(PWM_TIMER+0x3c)=BOARD_PWM_MAX;
        MMIO(PWM_TIMER+0x14)=1;
        limited=0;
    }else{
        MMIO(PWM_TIMER+0x34)=direction<0 ? duty:0;
        MMIO(PWM_TIMER+0x3c)=direction<0 ? 0:duty;
    }
    MMIO(GPIO+0x18)=64;
    board_unlock(0,key);
    return limited;
}
static void core_fault(void *unused){board_release(unused,SB_F_CLOCK);}

void board_snapshot(void *unused,struct sb_snapshot *s)
{
    (void)unused;
    struct lean_sensor_snapshot live;
    lean_sensor_snapshot(&live);
    struct board_async_snapshot a;async_snapshot(&a);
    /* Every member is assigned below; clearing padding needlessly masks UART. */
    s->loop_number=bound ? sp_cpp_loop_count():0;
    s->loop_tick=loop_tick;s->cycle_tick=a.now;
    /* Bank10/rawMainPos belongs to this executed frame, never newer I2C data. */
    s->motor_tick=frame.motor_tick;s->output_tick=frame.output_tick;
    s->motor_unwrapped=frame.motor_unwrapped;s->output_unwrapped=frame.output_unwrapped;
    s->motor_count=frame.motor_count;s->output_count=frame.output_count;
    s->motor_phase=frame.motor_phase;s->output_raw=frame.output_raw;
    s->motor_errors=live.motor_errors;s->output_errors=live.output_errors;
    s->flags=(frame.motor_count ? 1:0)|(frame.output_count ? 2:0)|(s->loop_number ? 4:0);
    s->pwm_tick=live.pwm_tick;s->pwm_sequence=live.pwm_sequence;s->physical_pwm=live.physical_pwm;
    s->generation=generation;s->applied_tick=applied_tick;s->applied_sequence=applied_sequence;
    s->current_tick=a.current_tick;s->current_native=a.current;s->current_valid=a.current_valid;
    s->alarms=a.alarms;if(adc_alarm(&a))s->alarms|=128;
    s->released=a.released;s->board_faults=a.faults|(!bound ? SB_F_RELEASE:0);
    s->temperature_observation=a.temperature_observation;
}
void board_capture_bank(void *unused,uint16_t ints[16],uint8_t chars[16],bool cycle)
{sp_cpp_capture_bank(unused,ints,chars,cycle);}
void board_receive_bank(void *unused,const uint16_t ints[16],const uint8_t chars[16],uint16_t im,uint16_t cm)
{
    uint32_t version=sp_cpp_reference_version();
    sp_cpp_receive_bank(unused,ints,chars,im,cm);
    if(version!=sp_cpp_reference_version()){
        pending_sequence=source_bank.sequence;
        pending_tick=encoder_ticks();
    }
}
void board_idle(void *unused){if(bound)sp_cpp_idle(unused);}
void board_unbind(void)
{
    board_release(0,0);
    board_idle(0);
    sp_cpp_unbind();bound=0;profile=0;
}
bool board_bind(const struct sp_profile *p,uint32_t epoch)
{
    board_unbind();
    faults=0; /* Later acquisition/ADC IRQ faults must survive this rebind. */
    lean_sensor_snapshot(&frame);
    if(!p || health(&frame))return false;
    profile=p;generation=epoch;loop_tick=0;
    applied_tick=applied_sequence=pending_tick=pending_sequence=0;
    struct sp_cpp_frame first=board_frame(p,&frame,(servo_regs_arr[SR_CONFIG]&128)!=0);
    int32_t initial;
    if(!native_count(first.output_position/(fabsf(p->output_scaling)*16),&initial)){
        profile=0;board_release(0,SB_F_PROFILE);return false;
    }
    sp_cpp_init(p,&first,(struct sp_cpp_io){board_micros,board_output,core_fault,0,
        65536.0f*fabsf(p->output_scaling)/BOARD_GEAR_RATIO});
    if(!sp_cpp_healthy()){profile=0;return false;}
    bound=1;
    next_tick=encoder_ticks()+sp_cpp_cycle_us()*6;
    return true;
}
bool board_native_enable(bool enable)
{
    if(!enable){board_release(0,0);board_idle(0);return true;}
    struct lean_sensor_snapshot live;
    lean_sensor_snapshot(&live);
    if(!bound || source_bank.leased || (source_bank.ready && !source_bank.stopped) || health(&live))return false;
    if(!native_enabled){
        /* Faults stop observer updates; restart released from current sensors. */
        if(!board_bind(profile,generation))return false;
    }
    source_bank.ready=0;
    native_enabled=1;servo_regs_arr[SR_TORQUE_ENABLE]=1;
    return true;
}

__attribute__((noipa)) static float native_scale(void){return fabsf(profile->output_scaling)*16;}
bool board_calculate_offset(int desired,uint16_t *encoded)
{
    struct lean_sensor_snapshot live;
    lean_sensor_snapshot(&live);
    if(!encoded || !board_released() || desired<-4095 || desired>4095 ||
       !live.output_count || live.now-live.output_tick>SENSOR_AGE)return false;
    int32_t current=live.output_raw;
    if(bound && !native_count(board_output_position(profile,live.output_unwrapped)/native_scale(),&current))return false;
    int delta=((uint32_t)current-(uint32_t)desired+2048u)&4095u;
    delta-=2048;
    if(delta==-2048)return false; /* Bit11 is the sign; its magnitude has only11 bits. */
    *encoded=(uint16_t)(delta<0 ? -delta|0x800:delta);
    return true;
}
bool board_native_snapshot(void *unused,uint8_t status[22],uint8_t *torque)
{
    (void)unused;
    struct lean_sensor_snapshot live;
    lean_sensor_snapshot(&live);
    float pos=0,velocity=0,scale=bound ? native_scale():1;
    int32_t count=live.output_unwrapped;
    int pwm=0;
    if(bound){
        sp_cpp_native_state(&pos,&velocity,&pwm);
        if(!native_count(pos/scale,&count))return false;
        velocity/=scale;
    }
    int offset=signed_word(word(SR_GOAL_OFFSET_LO),0x800);
    float target=native_position/scale,target_velocity=native_velocity/scale;
    if(!isfinite(velocity)||!isfinite(target)||!isfinite(target_velocity))return false;
    int64_t position=(int64_t)count-offset;
    unsigned mode=servo_regs_arr[SR_OPERATING_MODE];
    if(mode==3)position=native_enabled ? (int64_t)native_goal_count-count:0;
    else position=(unsigned)position&4095;
    if(position>32766)position=32766;
    if(position<-32766)position=-32766;
    write_word(servo_regs_arr+56,(int)position,0x8000);
    /* Native STS: 58 speed, 60 load/PWM, 69 baseline-relative current.
     * The legacy SR_* names for these offsets do not describe their values. */
    int speed=native_speed(velocity,servo_regs_arr[80]);
    write_word(servo_regs_arr+58,speed,0x8000);
    write_word(servo_regs_arr+60,live.physical_pwm,0x400);
    servo_regs_arr[66]=(uint8_t)(speed!=0 || (native_enabled && (mode==0 || mode==3) &&
        (native_velocity!=0 || native_goal!=native_position)));
    write_word(servo_regs_arr+67,status_count(target,offset),0x8000);
    write_word(servo_regs_arr+69,current_delta,0x8000);
    write_word(servo_regs_arr+71,native_speed(target_velocity,0),0x8000);
    write_word(servo_regs_arr+73,current_native,0x8000);
    memcpy(status,servo_regs_arr+56,22);
    *torque=(uint8_t)(native_enabled || (source_bank.leased && !board_released()));
    return true;
}
bool board_native_validate(void *unused,const uint8_t p[88],unsigned address,unsigned count,unsigned kind)
{
    (void)unused;(void)address;(void)count;
    /* The tested board has a current shunt and 345:1 geometry. No pretend
     * support for the other PCB, current-mode PI, or alternate count scales. */
    if(p[40] && ((p[18]&~0x81u)!=0x0c || p[33]>3 || !read_word(p+28) ||
       p[15]>=p[14] || !p[13]))return false;
    if((kind&LR_CONTROL) && p[40] && p[33]==0 &&
       (read_word(p+42)<read_word(p+9) || read_word(p+42)>read_word(p+11)))return false;
    if(p[33]==2 && (read_word(p+44)&~0x400u)>1000)return false;
    if(p[40]){
        struct lean_sensor_snapshot live;
        lean_sensor_snapshot(&live);
        if(!bound || (source_bank.ready && !source_bank.stopped) || health(&live))return false;
    }
    return true;
}
static void native_reference(uint32_t now)
{
    if(!native_enabled || (int32_t)(now-native_due)<0)return;
    native_due=now+108000; /* Original reference load interval: 18 ms. */
    unsigned mode=servo_regs_arr[33];
    float scale=native_scale(),speed=signed_word(word(46),0x8000)*scale;
    float maximum=profile->maximum_velocity;
    if(speed>maximum)speed=maximum;
    if(speed<-maximum)speed=-maximum;
    float desired=speed;
    if(mode==0 || mode==3){
        float remaining=native_goal-native_position;
        float magnitude=fabsf(speed);
        if(!magnitude)magnitude=maximum;
        desired=remaining<0 ? -magnitude:magnitude;
        /* Native acceleration byte is 100 output counts/s^2 per unit. */
        float accel=servo_regs_arr[41]*100.0f*scale;
        if(accel && desired*desired>2*accel*fabsf(remaining))desired=copysignf(__ieee754_sqrtf(2*accel*fabsf(remaining)),remaining);
    }
    float delta=servo_regs_arr[41]*100.0f*scale*0.018f;
    if(!delta)native_velocity=desired;
    else if(desired>native_velocity)native_velocity=fminf(desired,native_velocity+delta);
    else native_velocity=fmaxf(desired,native_velocity-delta);
    float next=native_position+native_velocity*0.018f;
    if((mode==0 || mode==3) && (native_goal-native_position)*(native_goal-next)<=0){next=native_goal;native_velocity=0;}
    native_position=next;
    int effort=mode==2 ? signed_word(word(44),0x400)*1023/1000:0;
    sp_cpp_native_reference(native_position,native_velocity,effort,mode==2 ? 2:0,true);
}
void board_native_apply(void *unused,const uint8_t p[88],unsigned address,unsigned count,unsigned kind)
{
    (void)unused;
    bool was=native_enabled;
    memcpy(servo_regs_arr+address,p+address,count);
    if(kind&LR_CONFIG)return;
    if(!p[40]){board_native_enable(false);return;}
    if(!board_native_enable(true)){servo_regs_arr[40]=0;return;}
    float scale=native_scale();
    if(!was){
        float velocity;int pwm;
        sp_cpp_native_state(&native_position,&velocity,&pwm);
        native_goal=native_position;
        native_velocity=0;
        sp_cpp_native_reference(native_position,0,0,0,true);
        native_due=encoder_ticks()+108000;
    }
    int64_t goal=signed_word(word(42),0x8000);
    if(p[33]==3){
        if(!was && !native_count(native_position/scale,&native_goal_count)){board_release(0,SB_F_PROFILE);return;}
        /* Only an accepted write overlapping R42 consumes another relative step. */
        if(address>=44 || address+count<=42)return;
        goal+=native_goal_count;
        if(goal<-8388607)goal=-8388607;
        if(goal>8388607)goal=8388607;
        native_goal_count=(int32_t)goal;
    }
    else {
        goal+=signed_word(word(31),0x800);
        int32_t current;
        if(!native_count(native_position/scale,&current)){board_release(0,SB_F_PROFILE);return;}
        goal+=(int64_t)current-((uint32_t)current&4095);
        if(word(9)==0 && word(11)==4095){
            if(goal-current>2048)goal-=4096;
            if(goal-current<-2048)goal+=4096;
        }
    }
    native_goal=goal*scale;
}
void board_poll(void)
{
    if(!bound || (int32_t)(encoder_ticks()-next_tick)<0)return;
    struct lean_sensor_snapshot next;
    lean_sensor_snapshot(&next);
    uint32_t period=sp_cpp_cycle_us()*6,reason=0;
    if(next.now-next_tick>=period){
        next_tick=next.now+period;
        reason=SB_F_CLOCK;
    }else next_tick+=period;
    reason|=health(&next);
    if(!(native_enabled || source_bank.leased))reason=0;
    if(reason)board_release(0,reason);
    /* Inspect the latest complete IRQ acquisition frame once per control period. */
    frame=next;
    if(source_bank.ready && !sb_check(&source_bank))return;
    if(reason)board_idle(0);
    if(faults)return;
    struct sp_cpp_frame f=board_frame(profile,&frame,(servo_regs_arr[SR_CONFIG]&128)!=0);
    loop_tick=next.now;
    native_reference(next.now);
    sp_cpp_step(&f);
    applied_tick=pending_tick;applied_sequence=pending_sequence;
}

LOCAL void board_adc_sample(unsigned channel,uint16_t raw,uint32_t tick)
{
    unsigned slot=channel==1 ? 0:channel==3 ? 1:2;
    memcpy(i2c_ctrl_arr+I2C_DMA_BUF+slot*2,&raw,2);
    if(channel==1){
        uint16_t low=older_temperature<previous_temperature ? older_temperature:previous_temperature;
        uint16_t high=older_temperature>previous_temperature ? older_temperature:previous_temperature;
        older_temperature=previous_temperature;previous_temperature=raw;
        if(temperature_samples<3)++temperature_samples;
        if(temperature_samples<3)return;
        unsigned median=raw<low ? low:raw>high ? high:raw;
        unsigned value=median>>2;
        /* Existing descending LUT only interpolates indices 0..30. */
        if(value>592)value=592;
        if(value<15)value=15;
        unsigned temperature=adc_linearize_temp(i2c_ctrl_arr+I2C_TEMP_FILTER,(int32_t)value);
        if(temperature_samples==3){
            temperature_filter=temperature<<8;temperature_samples=4;
        }else temperature_filter=(7u*temperature_filter+(temperature<<8))/8;
        temperature=(temperature_filter+128u)>>8;
        temperature_observation=median|((uint32_t)raw<<12)|(temperature<<24);
        servo_regs_arr[SR_TEMPERATURE]=(uint8_t)temperature;
        temperature_tick=tick;
        if(temperature>servo_regs_arr[SR_MAX_TEMP] || !median || median==4095)
            servo_regs_arr[SR_ERROR_FLAGS]|=4;
        else if(temperature+5<servo_regs_arr[SR_MAX_TEMP])servo_regs_arr[SR_ERROR_FLAGS]&=~4u;
    }else if(channel==4){
        voltage_tick=tick;voltage_valid=1;
        unsigned value=adc_read_voltage(i2c_ctrl_arr);
        servo_regs_arr[SR_VOLTAGE]=(uint8_t)value;
        if(value<servo_regs_arr[SR_MIN_VOLTAGE] || value>servo_regs_arr[SR_MAX_VOLTAGE])
            servo_regs_arr[SR_ERROR_FLAGS]|=1;
        else servo_regs_arr[SR_ERROR_FLAGS]&=~1u;
    }else{
        bool warming=i2c_ctrl_arr[I2C_WARMUP_CTR]!=0;
        current_delta=adc_read_current(i2c_ctrl_arr);current_native=raw;
        current_tick=tick;current_valid=!warming;
        unsigned magnitude=current_native<0 ? -current_native:current_native;
        if(current_valid && (raw==4095 || (word(SR_MAX_CURRENT_LO) && magnitude>word(SR_MAX_CURRENT_LO)))){
            servo_regs_arr[SR_ERROR_FLAGS]|=32;
            board_release(0,SB_F_CURRENT);
        }else if(board_released())servo_regs_arr[SR_ERROR_FLAGS]&=~32u;
    }
}
void TIMER0_BRK_UP_TRG_COM_IRQHandler(void)
{
    MMIO(PWM_TIMER+0x10)=~1u;
    if(MMIO(0x4002200cu)&1u)return;
    unsigned count=adc_counter++;
    if(!(count&7u)){
        encoder_pwm_update();
        count>>=3;
        if(MMIO(ADC)&2u){(void)MMIO(ADC+0x4c);MMIO(ADC)&=~2u;}
        unsigned channel=(count&255)==0 ? 1:(count&7)==0 ? 4:3;
        MMIO(ADC+0x2c)=0;MMIO(ADC+0x34)=channel;
        MMIO(0x42248158u)=1;
        for(unsigned wait=0;wait<200;++wait)if(MMIO(ADC)&2u)break;
        if(MMIO(ADC)&2u){
            uint16_t raw=MMIO(ADC+0x4c)&4095u;
            MMIO(ADC)&=~2u;
            board_adc_sample(channel,raw,encoder_ticks());
        }
    }
    encoder_acquisition_irq();
}
void board_init(void)
{
    board_release(0,0);
    MMIO(GPIO)=(MMIO(GPIO)&~0x3000u)|0x1000u;
    uint8_t timer[8]={0,0,0,0,0xe8,3,0,0};
    timer0_hw_init(timer);
    memset(i2c_ctrl_arr,0,48);
    memset(i2c_ctrl_arr+28,1,8); /* Retained board ADC sampling-time defaults. */
    i2c_ctrl_arr[I2C_ADC_PA1]=i2c_ctrl_arr[I2C_ADC_PA3]=i2c_ctrl_arr[I2C_ADC_PA4]=1;
    i2c_ctrl_arr[I2C_ADC_PA1+7]=7; /* NTC settles longer; current/voltage timing stays unchanged. */
    i2c_ctrl_arr[I2C_TEMP_FILTER]=5;i2c_ctrl_arr[I2C_VOLT_CH]=2;
    i2c_ctrl_arr[I2C_CURR_CH]=1;i2c_ctrl_arr[I2C_WARMUP_CTR]=16;
    i2c_hw_init(i2c_ctrl_arr);
    MMIO(PWM_TIMER+0x0c)|=1;
    MMIO8(0xe000e400u+13)=2u<<4; /* UART byte IRQ28 at priority1 may preempt ADC waits. */
}
