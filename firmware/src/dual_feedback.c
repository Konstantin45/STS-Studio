/* Position cascade for the measured STS3215 with the 345:1 transmission.
 * Runtime overrides are volatile. Mode 0 selects the existing PID;
 * mode 1 selects the cascade for the ordinary position mode only. */
#include "dual_feedback.h"
#include "as5600.h"
#include "cal_motion.h"
#include "encoder_bus.h"
#include "profile.h"
#include "servo_types.h"
#include <string.h>

extern uint8_t servo_regs_arr[], timer_ctrl_arr[], pwm_ctrl_arr[],pid_state_arr[];
extern uint8_t supply_in_range_since_reset;
extern void pwm_apply_output(uint8_t *, int32_t, uint32_t, uint32_t);

enum { CLOCK_HZ=6000000, MAX_GAP=CLOCK_HZ*3/2000, WARM_SAMPLES=16 };
/* mode, position gain (1/s), velocity P (1/8), velocity I (1/s),
 * cap in tens of PWM units */
static uint8_t config[5]={0,6,12,5,12};
static uint8_t map_percent,boot_percent;
static const int8_t *rotor_map;
static int8_t map_pwm;
static uint8_t warm, fault, alarm_at_trip, have_output, regulating;
static uint32_t motor_at, output_at, previous_control;
static int32_t velocity16, target16, integral256, candidate;
/* Relative motor position in MT6701 ticks, anchored to the native output frame. */
enum { TICKS_PER_OUTPUT_COUNT=4*345 };
static const uint8_t *options;
static uint8_t features,saturated;
static int8_t velocity_feedforward;
static uint32_t motor_controls;
static int32_t rotor_gap,output_anchor,reference_error,reference_speed,bias_time,bias_rate256;
static int velocity_effort(int error16,uint32_t elapsed);
extern int dual_current_ceiling(void);
static int limit(int32_t x, int32_t cap)
{
    if (x>cap) return cap;
    if (x < -cap) return -cap;
    return x;
}

static void reset_loop(void)
{
    regulating=0;
    rotor_gap=reference_error=reference_speed=bias_time=bias_rate256=saturated=velocity_feedforward=0;
    integral256=0;
    candidate=0;
    map_pwm=0;
    target16=0;
}

static void trip(uint8_t reason)
{
    if (!fault) {
        fault=reason;
        alarm_at_trip=servo_regs_arr[SR_ERROR_FLAGS];
    }
    servo_regs_arr[SR_TORQUE_ENABLE]=0;
    pwm_apply_output(timer_ctrl_arr,0,0,0);
    reset_loop();
}

void dual_motor_sample(uint32_t now, int delta, uint32_t interval)
{
    motor_at=now;
    if (interval<500 || interval>MAX_GAP || delta<=-7800 || delta>=7800) {
        velocity16=0;
        warm=0;
        if (config[0] && servo_regs_arr[SR_OPERATING_MODE]==0 &&
            servo_regs_arr[SR_TORQUE_ENABLE]==1) trip(1);
        return;
    }
    /* 16 * (4096 / 16384) * 6 MHz / 345 = 69565.2.
     * One eighth per motor sample gives about 4 ms of smoothing at 2 kHz. */
    int32_t instant=delta*69565/(int32_t)interval;
    velocity16+=(instant-velocity16)/8;
    if (warm<WARM_SAMPLES) ++warm;
    if (!regulating || !(features&1)) return;
    if (!dual_active() || servo_regs_arr[SR_TORQUE_ENABLE]!=1) { reset_loop(); return; }
    if (servo_regs_arr[SR_ERROR_FLAGS] || servo_regs_arr[SR_CONFIG]!=0x0c ||
        now-previous_control>MAX_GAP || now-output_at>MAX_GAP) { trip(4); return; }
    rotor_gap+=delta;
    if (rotor_gap<-128*TICKS_PER_OUTPUT_COUNT || rotor_gap>128*TICKS_PER_OUTPUT_COUNT) { trip(4); return; }
    int error16=16*reference_error-16*rotor_gap/TICKS_PER_OUTPUT_COUNT+bias_time/(CLOCK_HZ/16);
    int effort=velocity_effort(error16,interval);
    ++motor_controls;
    *(int16_t *)(pwm_ctrl_arr+PWM_OUTPUT)=effort;
    pwm_apply_output(timer_ctrl_arr,effort,servo_regs_arr[SR_TORQUE_ENABLE],0);
}

void __attribute__((noinline)) dual_output_sample(uint32_t now)
{
    output_at=now;
    have_output=1;
}

void __attribute__((noinline)) dual_watch(uint32_t now)
{
    if (now-motor_at>MAX_GAP) warm=0;
    if (now-output_at>MAX_GAP) have_output=0;
    if (servo_regs_arr[SR_TORQUE_ENABLE]!=1 || servo_regs_arr[SR_OPERATING_MODE]!=0) {
        if (regulating) reset_loop();
        return;
    }
    if (!config[0]) return;
    if (fault || warm<WARM_SAMPLES || now-motor_at>MAX_GAP) trip(1);
    else if (!have_output || now-output_at>MAX_GAP) trip(2);
    else if (servo_regs_arr[SR_ERROR_FLAGS]) trip(3);
}

int dual_configure(const uint8_t *d, unsigned len)
{
    if ((len!=7 && len!=8) || (len==8 && d[7]>100) || d[0]!='D' || d[1]!=1 || d[2]>1 ||
        !d[3] || d[3]>64 || !d[4] || d[4]>64 || d[5]>120 ||
        !d[6] || d[6]>100 || servo_regs_arr[SR_TORQUE_ENABLE]!=0) return -1;
    if (d[2] && (servo_regs_arr[SR_OPERATING_MODE]!=0 || warm<WARM_SAMPLES ||
        !have_output || servo_regs_arr[SR_ERROR_FLAGS])) return -1;
    memcpy(config,d+2,sizeof config);
    /* The original seven-byte profile selects the original unmapped cascade. */
    map_percent=len==8 ? d[7] : 0;
    fault=0;
    alarm_at_trip=0;
    reset_loop();
    return len;
}

int dual_active(void) { return config[0] && servo_regs_arr[SR_OPERATING_MODE]==0; }
int dual_faulted(void) { return fault!=0; }

int dual_prepare_loaded_sweep(void)
{
    /* ARM has verified released torque. Anchor the new move with zero bias. */
    if (!dual_active() || !(features&MOTOR_POSITION) || warm<WARM_SAMPLES || !have_output) return 0;
    reset_loop();
    return 1;
}

/* A validated, committed page remains immutable until a different page is active. */
void dual_load_profile(const uint8_t *profile)
{
    memcpy(config,profile+1,sizeof config);
    boot_percent=map_percent=profile[6];
    rotor_map=(const int8_t *)(profile+8);
    features=profile[0]>=2 ? profile[7] : 0;
    options=profile+PROFILE_BYTES;
    as_profile_hyst=profile[0]>=2 && options[5];
    reset_loop();
}
void dual_settings(uint8_t bytes[6],int restore)
{
    if(restore){memcpy(config,bytes,5);map_percent=bytes[5];reset_loop();}
    else {memcpy(bytes,config,5);bytes[5]=map_percent;}
}

/* Map coordinates are the absolute MT6701 phase and positive rotor effort.
 * Neighbouring phase knots are 128 counts apart, including across phase zero. */
static int rotor_effort(uint16_t angle, int direction)
{
    unsigned index=angle>>7, fraction=angle&127u;
    if (!rotor_map) return 0;
    const int8_t *a=rotor_map+2*index, *b=rotor_map+2*((index+1u)&127u);
    int left=a[0]+direction*a[1], right=b[0]+direction*b[1];
    int scaled=(left*128+(right-left)*(int)fraction)*map_percent;
    return (scaled+(scaled<0 ? -6400 : 6400))/12800;
}

/* Phase refers to the physical AS5600 register. The extended controls require
 * the board's 0x0c frame. Raw registers and acquisition history stay physical. */
static int output_error16(void)
{
    if (!(features & OUTPUT_MAP)) return 0;
    const int8_t *knots=(const int8_t *)options+8;
    unsigned phase=encoder_as_raw, i=phase>>5;
    int left=knots[i], right=knots[(i+1)&127];
    return left*4+(right-left)*(int)(phase&31)/8;  /* Q2 knots to Q4 counts */
}

/* Invert the identified velocity-dependent current model followed by the
 * measured PWM curve. The correction fades to identity at its tested bounds.
 * Validation limits |k*v| to 1/4, including under a direction reversal. */
static int model_effort(int effort,int velocity)
{
    if (!(features & DRIVE_MODEL)) return effort;
    const uint8_t *model=options+(400-PROFILE_BYTES);
    int sign=effort<0?-1:1, u=sign*effort;
    int lo=model[22], hi=model[17], span=hi-lo;
    int max_v=model[20]+256*model[21], abs_v=velocity<0?-velocity:velocity;
    if (u<=lo || u>=hi || abs_v>=max_v) return effort;
    int k=model[18]+256*model[19], r=k*velocity*sign;
    int from_edge=u-lo < hi-u ? u-lo : hi-u;
    int fade_u=limit(from_edge*2048/span,256);
    int fade_v=limit((max_v-abs_v)*2048/max_v,256);
    int adjustment=(u*r)/((1<<20)-r);
    int x=u+adjustment*fade_u*fade_v/65536;
    int position=(x-lo)*16;
    if (position>0 && position<16*span) {
        const int8_t *residual=(const int8_t *)model;
        int i=position/span, fraction=position%span;
        x+=residual[i]+(residual[i+1]-residual[i])*fraction/span;
    }
    return sign*x;
}

int dual_position_output(int32_t actual, int32_t goal)
{
    if (servo_regs_arr[SR_OPERATING_MODE]!=0 || servo_regs_arr[SR_TORQUE_ENABLE]!=1 ||
        warm<WARM_SAMPLES || !have_output || fault) {
        reset_loop();
        return 0;
    }
    uint32_t elapsed=output_at-previous_control;
    previous_control=output_at;
    if (features && (servo_regs_arr[SR_CONFIG]!=0x0c || servo_regs_arr[SR_ERROR_FLAGS])) { trip(4); return 0; }
    if (features&2) {
        /* The native planner adds speed in 1/10000 count per control iteration. */
        int planned=*(int32_t *)(pid_state_arr+12);
        reference_speed=(regulating && elapsed && elapsed<=MAX_GAP) ?
            limit(planned,4095*15)*600/(int)elapsed : 0;
    }
    int error=limit(goal-actual,8191);
    int correction=output_error16(), corrected_error=error*16+correction;
    if (features&1) {
        if (regulating) {
            int change=actual-output_anchor;
            if (change < -32 || change > 32 || elapsed>MAX_GAP) { trip(4); return 0; }
            rotor_gap-=change*TICKS_PER_OUTPUT_COUNT;
            /* The output loop acts on a one-second time scale. A 32 ms filter limits
             * bias-rate transients. Freeze the bias when the effort is saturated. */
            if (saturated || motion_bias_paused() || !corrected_error || *(int32_t *)(pid_state_arr+12)!=0) {
                bias_rate256=0;
            } else {
                int requested=limit(corrected_error,16*options[1])*16;
                bias_rate256+=(requested-bias_rate256)*(int32_t)elapsed/(CLOCK_HZ/32);
                bias_time=limit(bias_time+bias_rate256*(int32_t)elapsed/256,options[0]*CLOCK_HZ);
            }
        } else rotor_gap=-correction*TICKS_PER_OUTPUT_COUNT/16;
        reference_error=error;
        output_anchor=actual;
        regulating=1;
        return candidate;
    }
    if (!regulating || elapsed>MAX_GAP) elapsed=0;
    regulating=1;
    return velocity_effort(corrected_error,elapsed);
}

static int effort_cap(void)
{
    int cap=servo_regs_arr[48] | (servo_regs_arr[49]<<8);
    if (cap>10*config[4]) cap=10*config[4];
    if (features) {
        int native=servo_regs_arr[16] | (servo_regs_arr[17]<<8);
        if(cap>native)cap=native;
        int current=dual_current_ceiling();
        if(cap>current)cap=current;
    }
    return cap;
}

/* Re-read limits after ordinary stall/ADC processing and before the timer write. */
int dual_protected_effort(int effort)
{
    if(!features || !dual_active())return effort;
    /* The native undervoltage flag is visible while the supply rises with torque
     * released. Once supply is qualified, a native shutdown can drop torque
     * before this call and the original alarm must still be latched. */
    if (!supply_in_range_since_reset && servo_regs_arr[SR_TORQUE_ENABLE]==0 &&
        servo_regs_arr[SR_CONFIG]==0x0c && servo_regs_arr[SR_ERROR_FLAGS]==1 &&
        servo_regs_arr[SR_VOLTAGE]<servo_regs_arr[SR_MIN_VOLTAGE]) return 0;
    if(servo_regs_arr[SR_ERROR_FLAGS] || servo_regs_arr[SR_CONFIG]!=0x0c) {trip(4);return 0;}
    if(servo_regs_arr[SR_TORQUE_ENABLE]!=1)return 0;
    return limit(effort,effort_cap());
}

static int velocity_effort(int error16,uint32_t elapsed)
{
    uint32_t speed=(servo_regs_arr[46] | (servo_regs_arr[47]<<8)) & 0x7fff;
    if (!(servo_regs_arr[SR_CONFIG]&4)) speed*=50;
    if (!speed || speed>4095) speed=4095;
    target16=limit(error16*config[1],(int32_t)speed*16);
    int polarity=servo_regs_arr[SR_CONFIG]&128 ? -1 : 1;
    int v=polarity*velocity16;
    int speed_error=target16-v;
    int cap=effort_cap();
    /* Positive mechanical motion uses negative PWM in the stock position PID.
     * Integrate using measured time, with conditional anti-windup. */
    int proportional=speed_error*config[2]/128;
    int feedforward=0;
    if (map_percent) {
        /* Match the requested and observed direction. The velocity estimator's
         * residual at rest is below one output count/s. */
        int direction=0;
        if (target16>0 && v>=-16) direction=polarity;
        if (target16<0 && v<=16) direction=-polarity;
        feedforward=polarity*rotor_effort(encoder_motor_angle(),direction);
    }
    map_pwm=(int8_t)-feedforward;
    if(features&2) {
        int speed_request=limit(reference_speed,4095);
        int gain=speed_request<0 ? options[3] : options[2];
        velocity_feedforward=limit(speed_request*gain/64,options[4]);
        proportional+=velocity_feedforward;
    }
    /* Rotor compensation was measured in physical PWM, after linearization. */
    int u=model_effort(proportional+integral256/256,v/16)+feedforward;
    if ((u<cap || speed_error<0) && (u>-cap || speed_error>0)) {
        int32_t di=scaled_divide((int64_t)speed_error*config[3]*elapsed,375000);
        integral256=limit(integral256+di,cap*256);
    }
    int effort=model_effort(proportional+integral256/256,v/16)+feedforward;
    saturated=effort>=cap || effort<=-cap;
    candidate=-limit(effort,cap);
    return candidate;
}

int dual_precision_status(uint8_t *out,unsigned len)
{
    if(len!=24)return -1;
    memcpy(out,"MP\1",4);out[4]=features;out[5]=regulating?features:0;
    out[6]=saturated;out[7]=(uint8_t)velocity_feedforward;
    int32_t fields[]={rotor_gap,bias_time/(CLOCK_HZ/16),reference_error};
    memcpy(out+8,fields,12);memcpy(out+20,&motor_controls,4);return len;
}

int dual_status(uint8_t *out, unsigned size)
{
    if (size!=32 && size!=36 && size!=40) return -1;
    memcpy(out,"DF\1",4);
    out[3]=alarm_at_trip;
    memcpy(out+4,config,5);
    out[9]=fault;
    out[10]=warm;
    out[11]=regulating;
    int32_t fields[]={velocity16,target16,candidate,*(int16_t *)(pwm_ctrl_arr+PWM_OUTPUT),integral256};
    memcpy(out+12,fields,sizeof fields);
    if (size>=36) {uint32_t error=encoder_output_error;memcpy(out+32,&error,4);}
    if (size==40) {
        out[36]=map_percent; out[37]=(uint8_t)map_pwm;
        out[38]=1; out[39]=boot_percent;
    }
    return size;
}
