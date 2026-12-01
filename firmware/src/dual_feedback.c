/* Position cascade for the measured STS3215 with the 345:1 transmission.
 * Runtime overrides are volatile. Mode 0 selects the existing PID;
 * mode 1 selects the cascade for the ordinary position mode only. */
#include "dual_feedback.h"
#include "as5600.h"
#include "cal_motion.h"
#include "encoder_bus.h"
#include "profile.h"
#include "servo_types.h"
#include "critical.h"
#include <string.h>

extern uint8_t servo_regs_arr[], timer_ctrl_arr[], pwm_ctrl_arr[],pid_state_arr[];
extern uint8_t supply_in_range_since_reset;
extern void pwm_apply_output(uint8_t *, int32_t, uint32_t, uint32_t);
extern void pid_output_apply(uint8_t *);

enum { CLOCK_HZ=6000000, MAX_GAP=CLOCK_HZ*3/2000, WARM_SAMPLES=16 };
/* mode, position gain (1/s), velocity P (1/8), velocity I (1/s),
 * cap in tens of PWM units */
static __attribute__((section(".data.dual_config"))) uint8_t config[5]={0,6,12,5,12};
static __attribute__((section(".bss.dual_state"))) uint8_t map_percent,boot_percent;
static __attribute__((section(".bss.dual_state"))) uint32_t planner_at;
static __attribute__((section(".bss.dual_state"))) int planner_speed16, planner_fraction; /* Native goal's fractional position, Q16 counts. */
static __attribute__((section(".bss.dual_state"))) int16_t map_pwm;
static __attribute__((section(".bss.dual_state"))) uint8_t warm, fault, alarm_at_trip, have_output, regulating;
static __attribute__((section(".bss.dual_state"))) uint32_t motor_at, output_at, previous_control;
static __attribute__((section(".bss.dual_state"))) int32_t velocity16, velocity_remainder, target16, integral256, integral_remainder, candidate;
/* Relative motor position in MT6701 ticks, anchored to the native output frame. */
enum { TICKS_PER_OUTPUT_COUNT=4*345 };
static __attribute__((section(".bss.dual_state"))) const uint8_t *options;
static __attribute__((section(".bss.dual_state"))) uint8_t features,saturated;
static __attribute__((section(".bss.dual_state"))) int8_t velocity_feedforward;
static __attribute__((section(".bss.dual_state"))) uint32_t motor_controls;
static __attribute__((section(".bss.dual_state"))) int32_t rotor_gap,output_anchor,reference_error,reference_speed,bias_time,bias_rate256;
static __attribute__((section(".bss.dual_state"))) int32_t bias_rate_remainder;
/* Complementary principle: ServoProject DCServo/ComplementaryFilter at
 * 7a80c914be54e71f6d608ed3854188e269883d7c (github.com/adamb314/ServoProject).
 * This implementation uses measured intervals, signed carry and relative Q16,
 * not upstream's fixed-period Q9 arithmetic. Ordinary release preserves it. */
static __attribute__((section(".bss.dual_state"))) struct {
    int32_t offset16, filter_remainder, anchor;
    uint32_t at;
    int16_t motor_remainder;
    uint8_t valid;
} output_estimate;
static __attribute__((section(".bss.dual_state"))) const struct observer_parameters *plant;
static __attribute__((section(".bss.dual_state"))) struct {
    int32_t x, v, d, offset, side_time, takeup_rate;
    int request_ff, applied_ff, takeup16;
    int8_t first_side, sign;
    uint8_t flags, seeded, domain;
} observer;  /* Position Q16 counts, velocity Q8 counts/s, disturbance Q8 counts/s². */
struct observer_snapshot {
    uint8_t tag[3],flags;
    int32_t position,velocity,disturbance,ff,takeup;
    uint32_t tick;
    int16_t pwm;
    uint8_t domain,saturated;
};
static __attribute__((section(".bss.dual_state"))) struct observer_snapshot snapshots[2];
static __attribute__((section(".bss.dual_state"))) volatile uint8_t published;
static __attribute__((section(".bss.dual_state"))) volatile uint32_t profile_epoch, published_epoch;
_Static_assert(sizeof(struct observer_snapshot)==32,"observer diagnostic layout");
static int velocity_effort(int position_speed16,uint32_t elapsed);
extern int dual_current_ceiling(void);
static __attribute__((noinline)) int limit(int32_t x, int32_t cap)
{
    if (x>cap) return cap;
    if (x < -cap) return -cap;
    return x;
}
static int timed(int rate, uint32_t ticks, unsigned divisor)
{
    return scaled_divide((int64_t)rate*ticks,divisor);
}
void dual_output_reset(void) { output_estimate.valid=0; }

/* The continuous output-map center is exact in Q7; the inner controller's
 * older Q4 map expression is left unchanged. */
static int output_center128(void)
{
    if(!(features&OUTPUT_MAP))return 0;
    const int8_t *knots=(const int8_t *)options+8;
    unsigned phase=encoder_as_raw, i=phase>>5;
    return knots[i]*32+(knots[(i+1)&127]-knots[i])*(int)(phase&31);
}

/* Called once for each native publication, even while torque is released.
 * MT motion feeds through immediately; only the AS reconciliation has the
 * same one-second scale as the existing slow output correction. */
void dual_output_position(int32_t actual)
{
    uint32_t mask=disable_irq(), now=encoder_ticks();
    unsigned frame=servo_regs_arr[SR_CONFIG]+256u*servo_regs_arr[SR_PUNCH_DIVISOR];
    if(!dual_active() || !(features&MOTOR_POSITION) || frame!=0x10c ||
       warm<WARM_SAMPLES || servo_regs_arr[SR_ERROR_FLAGS] ||
       now-motor_at>MAX_GAP || now-output_at>MAX_GAP) {
        output_estimate.valid=0;
    } else {
        uint32_t elapsed=output_at-output_estimate.at;
        int change=(int32_t)((uint32_t)actual-(uint32_t)output_estimate.anchor);
        int center=-output_center128()*512;
        if(!output_estimate.valid ||
           elapsed>MAX_GAP || (!elapsed && change) || change < -32 || change>32) {
            output_estimate.offset16=center;
            output_estimate.motor_remainder=output_estimate.filter_remainder=0;
            output_estimate.valid=1;
        } else if(elapsed) {
            output_estimate.offset16-=change*65536;
            int64_t numerator=(int64_t)(center-output_estimate.offset16)*elapsed+
                              output_estimate.filter_remainder;
            int step=scaled_divide(numerator,CLOCK_HZ);
            /* As for the inner PI, the signed remainder is smaller than its
             * divisor; low-word subtraction preserves that exact result. */
            output_estimate.filter_remainder=(int32_t)((uint32_t)numerator-(uint32_t)step*CLOCK_HZ);
            output_estimate.offset16+=step;
        }
        output_estimate.anchor=actual;
        output_estimate.at=output_at;
        if(__builtin_abs(output_estimate.offset16)>128*65536)output_estimate.valid=0;
    }
    restore_irq(mask);
}
/* The planner advances in 1/10000 native output count. Its final
 * fractional step can be nonzero while its internal speed is already zero. */
void dual_planner_increment(int32_t increment, int32_t fraction)
{
    if (!(features&PLANNER_VELOCITY)) return;
    uint32_t now=encoder_ticks(), elapsed=now-planner_at;
    planner_at=now;
    if (regulating && elapsed>=CLOCK_HZ/4000 && elapsed<=MAX_GAP) {
        planner_speed16=limit(increment,100000)*9600/(int)elapsed;
        planner_fraction=fraction*65536/10000;
    } else planner_speed16=planner_fraction=0;
}
static int qualified_sample(void)
{
    int low=motor_drive.low,high=motor_drive.high;
    return ((low>=plant->low_pwm && high<=plant->high_pwm) ||
            (low>=-(int)plant->high_pwm && high<=-(int)plant->low_pwm)) &&
           __builtin_abs(velocity16)<=plant->max_speed*16 && !saturated;
}
static void observe_motor(uint32_t elapsed,int u,int measured)
{
    int b=plant->gain16;
    observer.domain=qualified_sample();
    observer.x+=timed(observer.v*2,elapsed,46875);
    if(!observer.seeded || __builtin_abs(measured-observer.x)>65536) {
        observer.x=measured;
        observer.v=limit(velocity16,4095*16)*16;
        observer.d=0;
        observer.seeded=1;
        observer.domain=0;
    } else {
        if(observer.domain) {
            int a16=b*u-plant->damping16*(observer.v/16)/16+observer.d/16;
            observer.v+=timed(a16,elapsed,CLOCK_HZ/16);
            if(__builtin_abs(velocity16)>16)observer.flags|=velocity16>0?1:2;
        } else observer.d=0;
        int innovation=limit(measured-observer.x,65536);
        /* Steady-state K is identified at 2 kHz. The prediction uses the
         * actual interval. State and gain scales cancel as shown by their units. */
        observer.x+=innovation*plant->k_position32768/32768;
        observer.v=limit(observer.v+(int)((int64_t)innovation*plant->k_velocity256/65536),4095*256);
        if(observer.domain)
            observer.d=limit(observer.d+(int)((int64_t)innovation*plant->k_disturbance2/512),b*plant->high_pwm*16);
    }
    observer.takeup16=0;
    if(!(features&BACKLASH))return;
    /* A persistent opposing model residual and applied effort identify a flank.
     * First contact only anchors the frame. Reversals may traverse one measured gap. */
    int threshold=b*plant->threshold*16, side=0;
    if(observer.domain && !motion_bias_paused()) {
        if(observer.d>=threshold && u<=-(int)plant->threshold)side=-1;
        if(observer.d<=-threshold && u>=plant->threshold)side=1;
    }
    if(!side || side!=observer.sign)observer.side_time=0;
    observer.sign=side;
    if(!side || observer.side_time<CLOCK_HZ/50) {
        if(side)observer.side_time+=(int)elapsed;
        observer.takeup_rate=0;
        return;
    }
    if(!observer.first_side)observer.first_side=side;
    int goal=(side-observer.first_side)*plant->slack256*128;
    int remaining=goal-observer.offset;
    int rate_limit=plant->takeup_speed*65536;
    int desired=limit(remaining*32,rate_limit);
    observer.takeup_rate+=limit(desired-observer.takeup_rate,timed(rate_limit*32,elapsed,CLOCK_HZ));
    int step=timed(observer.takeup_rate,elapsed,CLOCK_HZ);
    if((step<0)!=(remaining<0))step=0;
    step=limit(step,__builtin_abs(remaining));
    observer.offset+=step;
    if(step) {
        observer.takeup16=step*1465/(int)elapsed;  /* 6 MHz / 4096 */
        observer.flags|=step>0?16:32;
    }
}
static int qualified_ff(int base,int cap)
{
    int total=__builtin_abs(base+observer.request_ff);
    return total>=plant->low_pwm && total<=plant->high_pwm && total<=cap &&
           __builtin_abs(velocity16)<=plant->max_speed*16 ? observer.request_ff:0;
}
static int preview_ff(uint32_t elapsed)
{
    /* Advance a copy through the native acceleration, braking and endpoint rules. */
    int32_t clone[11] __attribute__((aligned(8)));
    memcpy(clone,pid_state_arr,sizeof clone);
    int now=clone[3];
    uint32_t before=clone[6];
    position_planner_step(clone);
    /* Each native step is bounded, including across a low-word wrap. */
    int next=limit((int32_t)((uint32_t)clone[6]-before),40950);
    int next16=next*9600/(int)elapsed;
    if(__builtin_abs(next16)>plant->max_speed*16)return 0;
    int delta16=(next-limit(now,40950))*9600/(int)elapsed;
    int accel=scaled_divide((int64_t)delta16*(CLOCK_HZ/16),elapsed);
    return limit((16*accel+plant->damping16*next16/16)/plant->gain16,plant->ff_limit);
}

static void reset_loop(void)
{
    regulating=0;
    planner_speed16=planner_fraction=0;
    rotor_gap=reference_error=reference_speed=bias_time=bias_rate256=saturated=velocity_feedforward=0;
    bias_rate_remainder=0;
    integral256=integral_remainder=0;
    candidate=0;
    map_pwm=0;
    target16=0;
}

static void trip(uint8_t reason)
{
    output_estimate.valid=0;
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
    uint32_t epoch=profile_epoch;
    motor_at=now;
    if (interval<500 || interval>MAX_GAP || delta<=-7800 || delta>=7800) {
        output_estimate.valid=0;
        velocity16=velocity_remainder=0;
        warm=0;
        if (config[0] && servo_regs_arr[SR_OPERATING_MODE]==0 &&
            servo_regs_arr[SR_TORQUE_ENABLE]==1) trip(1);
        return;
    }
    /* 16 * (4096 / 16384) * 6 MHz / 345 = 69565.2.
     * One eighth per motor sample gives about 4 ms of smoothing at 2 kHz. */
    int32_t instant=delta*69565/(int32_t)interval;
    int filtered=instant-velocity16+velocity_remainder;
    velocity16+=filtered/8;
    velocity_remainder=filtered%8;
    if (warm<WARM_SAMPLES) ++warm;
    /* The first MT callback after a new AS epoch establishes its baseline;
     * its crossing interval is not treated as entirely post-seed motion. */
    uint32_t mask=disable_irq();
    if(output_estimate.valid==1)output_estimate.valid=2;
    else if(output_estimate.valid) {
        int area=delta*65536+output_estimate.motor_remainder;
        output_estimate.offset16+=area/TICKS_PER_OUTPUT_COUNT;
        output_estimate.motor_remainder=area%TICKS_PER_OUTPUT_COUNT;
        if(now-output_at>MAX_GAP || !dual_active() ||
           servo_regs_arr[SR_CONFIG]!=0x0c ||
           __builtin_abs(output_estimate.offset16)>128*65536)output_estimate.valid=0;
    }
    restore_irq(mask);
    if (!regulating || !(features&1)) return;
    if (!dual_active() || servo_regs_arr[SR_TORQUE_ENABLE]!=1) { reset_loop(); return; }
    if (servo_regs_arr[SR_ERROR_FLAGS] || servo_regs_arr[SR_CONFIG]!=0x0c ||
        now-previous_control>MAX_GAP || now-output_at>MAX_GAP) { trip(4); return; }
    rotor_gap+=delta;
    if (rotor_gap<-128*TICKS_PER_OUTPUT_COUNT || rotor_gap>128*TICKS_PER_OUTPUT_COUNT) { trip(4); return; }
    int u=motor_drive.mean;
    if(now-planner_at>MAX_GAP)planner_speed16=planner_fraction=0;
    int motor_position=scaled_divide((int64_t)rotor_gap*65536,TICKS_PER_OUTPUT_COUNT);
    if(features&OBSERVER) {
        observe_motor(interval,u,motor_position);
        motor_position=observer.x-observer.offset;
    } else if(features&MODEL_FF) {
        observer.x=motor_position;
        observer.v=velocity16*16;
        observer.domain=qualified_sample();
    }
    int error65536=reference_error*65536-motor_position;
    if(features&PLANNER_VELOCITY)error65536+=planner_fraction;
    /* Combine the motor reference and time-scaled bias before position gain
     * and the final Q4 velocity quantization. 6000000/65536=46875/512;
     * separate Q4 truncations can turn a near-zero sum into a full gain step. */
    int64_t error=(int64_t)error65536*46875+(int64_t)bias_time*512;
    int position_speed16=scaled_divide(error*config[1],192000000);
    int effort=velocity_effort(position_speed16,interval);
    ++motor_controls;
    *(int16_t *)(pwm_ctrl_arr+PWM_OUTPUT)=effort;
    pwm_apply_output(timer_ctrl_arr,effort,servo_regs_arr[SR_TORQUE_ENABLE],0);
    if(features&(OBSERVER|MODEL_FF)) {
        unsigned next=1u-published;
        snapshots[next]=(struct observer_snapshot){{'O','B',1},observer.flags,observer.x,observer.v,
            observer.d/256,observer.applied_ff,observer.takeup16,now,u,observer.domain,saturated};
        __asm volatile("":::"memory");
        published=next;
        published_epoch=epoch;
    }
}

void __attribute__((noinline)) dual_output_sample(uint32_t now)
{
    output_at=now;
    have_output=1;
}

void __attribute__((noinline)) dual_watch(uint32_t now)
{
    if (now-motor_at>MAX_GAP) { warm=0;output_estimate.valid=0; }
    if (now-output_at>MAX_GAP) { have_output=0;output_estimate.valid=0; }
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
    if(config[0]!=d[2])output_estimate.valid=0;
    memcpy(config,d+2,sizeof config);
    /* The original seven-byte profile selects the original unmapped cascade. */
    map_percent=len==8 ? d[7] : 0;
    fault=0;
    alarm_at_trip=0;
    reset_loop();
    pid_output_apply(pwm_ctrl_arr);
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
    unsigned next=profile[0]>=2 ? profile[7] : 0;
    if(!options || config[0]!=profile[1] ||
       ((features^next)&(MOTOR_POSITION|OUTPUT_MAP)) ||
       ((next&OUTPUT_MAP) && memcmp(options+8,profile+PRECISION_BYTES,128)))
        output_estimate.valid=0;
    memcpy(config,profile+1,sizeof config);
    boot_percent=map_percent=profile[6];
    features=profile[0]>=2 ? profile[7] : 0;
    if(features&(OBSERVER|MODEL_FF))plant=(const void *)(profile+MODEL_BYTES);
    ++profile_epoch;
    options=profile+PROFILE_BYTES;
    as_profile_hyst=profile[0]>=2 && options[5];
    reset_loop();
    pid_output_apply(pwm_ctrl_arr);
}
void dual_settings(uint8_t bytes[6],int restore)
{
    if(restore){if(config[0]!=bytes[0])output_estimate.valid=0;memcpy(config,bytes,5);map_percent=bytes[5];reset_loop();pid_output_apply(pwm_ctrl_arr);}
    else {memcpy(bytes,config,5);bytes[5]=map_percent;}
}

/* Map coordinates are the absolute MT6701 phase and positive rotor effort.
 * Neighbouring phase knots are 128 counts apart, including across phase zero. */
static int rotor_effort(uint16_t angle, int direction)
{
    unsigned index=angle>>7, fraction=angle&127u;
    if (!options) return 0;
    const int8_t *rotor_map=(const int8_t *)(options-(PROFILE_BYTES-8));
    const int8_t *a=rotor_map+2*index, *b=rotor_map+2*((index+1u)&127u);
    int left=a[0]+direction*a[1], right=b[0]+direction*b[1];
    int scaled=(left*128+(right-left)*(int)fraction)*map_percent;
    return (scaled+(scaled<0 ? -6400 : 6400))/12800;
}

/* Phase refers to the physical AS5600 register. The extended controls require
 * the board's 0x0c frame. Raw registers and acquisition history stay physical. */
static int output_reference(int error)
{
    if (!(features & OUTPUT_MAP)) return 0;
    const int8_t *knots=(const int8_t *)options+8;
    unsigned phase=encoder_as_raw, i=phase>>5, fraction=phase&31;
    int left=knots[i], right=knots[(i+1)&127];
    int dr=right-left, dl=fraction ? dr : left-knots[(i-1)&127];
    int product=dr*(int)fraction;
    /* Transform both half-code edges by the continuous map. At a knot the
     * left edge uses the preceding slope, including across raw phase zero.
     * Profile validation makes both corrected slopes strictly positive. */
    int center=2*(error*128+left*32+product);
    int inside=(unsigned)(center+128-dl)<=(unsigned)(256-dl-dr);
    /* Pack the exact bin decision below the unchanged signed Q4 correction. */
    return (left*4+product/8)*2+inside;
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
    /* Profile activation can precede the next AS publication. A still-fresh
     * accepted pair may seed the new frame, never an old control anchor. */
    if(!output_estimate.valid)dual_output_position(actual);
    if (servo_regs_arr[SR_OPERATING_MODE]!=0 || servo_regs_arr[SR_TORQUE_ENABLE]!=1 ||
        warm<WARM_SAMPLES || !have_output || fault) {
        reset_loop();
        return 0;
    }
    uint32_t elapsed=output_at-previous_control;
    previous_control=output_at;
    if(!regulating)memset(&observer,0,sizeof observer);
    if (features && (servo_regs_arr[SR_CONFIG]!=0x0c || servo_regs_arr[SR_ERROR_FLAGS])) { trip(4); return 0; }
    if (features&2) {
        /* The native planner adds speed in 1/10000 count per control iteration. */
        int planned=*(int32_t *)(pid_state_arr+12);
        reference_speed=(regulating && elapsed && elapsed<=MAX_GAP) ?
            limit(planned,4095*15)*600/(int)elapsed : 0;
    }
    int error=limit(goal-actual,8191);
    int reference=output_reference(error);
    int correction=reference>>1, corrected_error=error*16+correction;
    if (features&1) {
        /* A new observation epoch must establish its MT baseline before a
         * powered anchor can consume a wholly post-epoch motor interval. */
        if(output_estimate.valid==1) { reset_loop();return 0; }
        if (regulating) {
            int change=actual-output_anchor;
            if (change < -32 || change > 32 || elapsed>MAX_GAP) { trip(4); return 0; }
            rotor_gap-=change*TICKS_PER_OUTPUT_COUNT;
            if(features&OBSERVER)observer.x-=change*65536;
            /* The output loop acts on a one-second time scale. A 32 ms filter limits
             * bias-rate transients. Freeze the bias when the effort is saturated. */
            int planned=*(int32_t *)(pid_state_arr+12);
            int estimated_error=output_estimate.valid ?
                (error*65536-output_estimate.offset16)/4096 : corrected_error;
            int bias_error=(reference&1) ? 0 : estimated_error, weight=256;
            if(planned) {
                bias_error=0;
                if((features&BACKLASH) && observer.domain && elapsed) {
                    int speed=limit(planned,40950)*600/(int)elapsed;
                    int difference=16*rotor_gap/TICKS_PER_OUTPUT_COUNT+correction;
                    if(__builtin_abs(speed)<=plant->max_speed && ((difference<0)==(estimated_error<0))) {
                        bias_error=limit(estimated_error,__builtin_abs(difference));
                        weight-=224*__builtin_abs(speed)/plant->max_speed;
                    }
                }
            }
            if (saturated || motion_bias_paused() || !bias_error) {
                bias_rate256=bias_rate_remainder=0;
            } else {
                int requested=limit(bias_error,16*options[1])*weight/16;
                /* Retain signed sub-Q8 rate updates instead of a forced step.
                 * |diff|<=4096, elapsed<=9000, |remainder|<187500:
                 * the numerator is bounded by 37051499 in signed int32. */
                int diff=requested-bias_rate256;
                int numerator=diff*(int32_t)elapsed+bias_rate_remainder;
                int change=numerator/(CLOCK_HZ/32);
                bias_rate_remainder=numerator%(CLOCK_HZ/32);
                bias_rate256+=change;
                bias_time=limit(bias_time+bias_rate256*(int32_t)elapsed/256,options[0]*CLOCK_HZ);
            }
        } else rotor_gap=output_estimate.valid ?
            scaled_divide((int64_t)output_estimate.offset16*TICKS_PER_OUTPUT_COUNT,65536) :
            -correction*TICKS_PER_OUTPUT_COUNT/16;
        reference_error=error;
        output_anchor=actual;
        if(features&MODEL_FF)
            observer.request_ff=regulating && elapsed>=CLOCK_HZ/4000 && elapsed<=MAX_GAP ? preview_ff(elapsed):0;
        regulating=1;
        return candidate;
    }
    if (!regulating || elapsed>MAX_GAP) elapsed=0;
    regulating=1;
    return velocity_effort(corrected_error*config[1],elapsed);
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

static int velocity_effort(int position_speed16,uint32_t elapsed)
{
    uint32_t speed=(servo_regs_arr[46] | (servo_regs_arr[47]<<8)) & 0x7fff;
    if (!(servo_regs_arr[SR_CONFIG]&4)) speed*=50;
    if (!speed || speed>4095) speed=4095;
    target16=limit(position_speed16+observer.takeup16+planner_speed16,(int32_t)speed*16);
    int polarity=servo_regs_arr[SR_CONFIG]&128 ? -1 : 1;
    int v=polarity*((features&OBSERVER)?observer.v/16:velocity16);
    int speed_error=target16-v;
    int cap=effort_cap();
    /* Positive mechanical motion uses negative PWM in the stock position PID.
     * Integrate using measured time, with conditional anti-windup. */
    int proportional=speed_error*config[2]/128;
    int feedforward=0;
    if (map_percent) {
        /* Match the requested and observed direction. The velocity estimator's
         * residual at rest is below one output count/s. */
        /* Follow the trajectory sign even without velocity feedforward.
         * Holding-position corrections must not switch full Coulomb friction. */
        int direction=0, planned=*(int32_t *)(pid_state_arr+12);
        if (planned>0 && v>=-16) direction=polarity;
        if (planned<0 && v<=16) direction=-polarity;
        feedforward=polarity*rotor_effort(encoder_motor_angle(),direction);
    }
    map_pwm=-feedforward;
    if(features&2) {
        int speed_request=limit(reference_speed,4095);
        int gain=speed_request<0 ? options[3] : options[2];
        velocity_feedforward=limit(speed_request*gain/64,options[4]);
        proportional+=velocity_feedforward;
    }
    /* Rotor compensation was measured in physical PWM, after linearization. */
    int u=model_effort(proportional+integral256/256,v/16)+feedforward;
    if(features&MODEL_FF)u+=qualified_ff(u,cap);
    if ((u<cap || speed_error<0) && (u>-cap || speed_error>0)) {
        /* Accumulate fractions below one Q8 PWM step in either direction. */
        int64_t area=(int64_t)speed_error*config[3]*elapsed+integral_remainder;
        int32_t di=scaled_divide(area,375000);
        integral256=limit(integral256+di,cap*256);
        /* The signed remainder always fits; the low-word subtraction also
         * works when the numerator spans multiple words. */
        integral_remainder=(int32_t)((uint32_t)area-(uint32_t)di*375000u);
        if ((integral256==cap*256 && integral_remainder>0) ||
            (integral256==-cap*256 && integral_remainder<0)) integral_remainder=0;
    } else integral_remainder=0;
    int effort=model_effort(proportional+integral256/256,v/16)+feedforward;
    if(features&MODEL_FF) {
        int base=limit(effort,cap);
        effort+=qualified_ff(effort,cap);
        observer.applied_ff=limit(effort,cap)-base;
        if(observer.applied_ff)observer.flags|=observer.applied_ff>0?4:8;
    }
    saturated=effort>=cap || effort<=-cap;
    candidate=-limit(effort,cap);
    return candidate;
}
int dual_observer_status(uint8_t *out,unsigned len)
{
    if(len!=24 && len!=32)return -1;
    if(published_epoch==profile_epoch)memcpy(out,&snapshots[published],len);
    else memset(out,0,len);
    memcpy(out,"OB\1",3);
    return len;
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
    if (size!=32 && size!=36 && (size&~2u)!=40) return -1;
    memcpy(out,"DF\1",4);
    out[3]=alarm_at_trip;
    memcpy(out+4,config,5);
    out[9]=fault;
    out[10]=warm;
    out[11]=regulating;
    int32_t fields[]={velocity16,target16,candidate,*(int16_t *)(pwm_ctrl_arr+PWM_OUTPUT),integral256};
    memcpy(out+12,fields,sizeof fields);
    if (size>=36) {uint32_t error=encoder_output_error;memcpy(out+32,&error,4);}
    if (size>=40) {
        out[36]=map_percent; out[37]=(uint8_t)map_pwm;
        out[38]=1; out[39]=boot_percent;
    }
    if (size==42) memcpy(out+40,&map_pwm,2);
    return size;
}
