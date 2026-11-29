/* Position cascade for the measured STS3215 with the 345:1 transmission.
 * Runtime overrides are volatile. Mode 0 selects the existing PID;
 * mode 1 selects the cascade for the ordinary position mode only. */
#include "dual_feedback.h"
#include "encoder_bus.h"
#include "profile.h"
#include "servo_types.h"
#include <string.h>

extern uint8_t servo_regs_arr[], timer_ctrl_arr[], pwm_ctrl_arr[];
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
static int limit(int32_t x, int32_t cap)
{
    if (x>cap) return cap;
    if (x < -cap) return -cap;
    return x;
}

static void reset_loop(void)
{
    regulating=0;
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
}

void dual_output_sample(uint32_t now)
{
    output_at=now;
    have_output=1;
}

void dual_watch(uint32_t now)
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

/* A validated, committed page remains immutable until a different page is active. */
void dual_load_profile(const uint8_t *profile)
{
    memcpy(config,profile+1,sizeof config);
    boot_percent=map_percent=profile[6];
    rotor_map=(const int8_t *)(profile+8);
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

int dual_position_output(int32_t actual, int32_t goal)
{
    if (servo_regs_arr[SR_OPERATING_MODE]!=0 || servo_regs_arr[SR_TORQUE_ENABLE]!=1 ||
        warm<WARM_SAMPLES || !have_output || fault) {
        reset_loop();
        return 0;
    }
    uint32_t elapsed=output_at-previous_control;
    previous_control=output_at;
    if (!regulating || elapsed>MAX_GAP) elapsed=0;
    regulating=1;
    uint32_t speed=(servo_regs_arr[46] | (servo_regs_arr[47]<<8)) & 0x7fff;
    if (!(servo_regs_arr[SR_CONFIG]&4)) speed*=50;
    if (!speed || speed>4095) speed=4095;
    int error=limit(goal-actual,8191);
    target16=limit(error*config[1],(int32_t)speed)*16;
    int polarity=servo_regs_arr[SR_CONFIG]&128 ? -1 : 1;
    int v=polarity*velocity16;
    int speed_error=target16-v;
    int cap=servo_regs_arr[48] | (servo_regs_arr[49]<<8);
    if (cap>10*config[4]) cap=10*config[4];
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
    proportional+=feedforward;
    int u=proportional+integral256/256;
    if ((u<cap || speed_error<0) && (u>-cap || speed_error>0)) {
        int32_t di=(int32_t)((int64_t)speed_error*config[3]*elapsed/375000);
        integral256=limit(integral256+di,cap*256);
    }
    candidate=-limit(proportional+integral256/256,cap);
    return candidate;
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
