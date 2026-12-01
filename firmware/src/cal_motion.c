// SPDX-License-Identifier: Apache-2.0
#include "cal_motion.h"
#include "encoder_bus.h"
#include "dual_feedback.h"
#include "profile.h"
#include "servo_types.h"
#include "critical.h"
#include <string.h>

extern uint8_t servo_regs_arr[],pid_state_arr[],timer_ctrl_arr[];
extern void pwm_apply_output(uint8_t *,int32_t,uint32_t,uint32_t);
extern void position_pid(int32_t *);
extern void pid_update_speed(uint8_t *);
enum { IDLE, ARMED, MOVING, PULSING, FINISHED };
enum { OFF, EXPLICIT, EXPIRED, STALE_SENSOR, TRAVEL, ALARM, CHANGED, LIMIT };
enum { OK, INVALID, WRONG_UNIT, BUSY, WRONG_STATE, OUT_OF_RANGE, UNHEALTHY, SEQUENCE };
enum { MS=6000 };
static __attribute__((section(".bss.motion_state"))) volatile uint8_t state,reason,cleanup;
static __attribute__((section(".bss.motion_state"))) volatile uint8_t loaded_sweep;
static __attribute__((section(".bss.motion_state"))) volatile uint32_t deadline,health_due,stop_tick;
static __attribute__((section(".bss.motion_state"))) uint32_t token,hard_end,pulse_end;
static __attribute__((section(".bss.motion_state"))) uint16_t seq,low,high,origin,raw_origin,raw_last;
static __attribute__((section(".bss.motion_state"))) uint8_t cap,saved[9],result;
static __attribute__((section(".bss.motion_state"))) uint32_t motor_errors,output_errors;
static uint16_t u16(const uint8_t *p){uint16_t n;memcpy(&n,p,2);return n;}
static uint32_t u32(const uint8_t *p){uint32_t n;memcpy(&n,p,4);return n;}
static void set16(uint8_t *p,uint16_t n){memcpy(p,&n,2);}
static int due(uint32_t now,uint32_t end){return (int32_t)(now-end)>=0;}
int motion_exclusive(void){return (state>=ARMED && state<=PULSING) || cleanup;}
int motion_gate_off(void){return cleanup || state==ARMED;}
int motion_bias_paused(void){return loaded_sweep && state==MOVING && servo_regs_arr[40]==1;}
/* A5 commands explicit output counts/s. The native floor belongs to ordinary STS motion. */
int32_t motion_position_rate_floor(int32_t configured){return state==MOVING ? 0 : configured;}

/* GPIOA6 is the board gate. This path does not wait for foreground UART or I2C. */
static void trip(uint8_t cause,uint32_t now)
{
    servo_regs_arr[40]=0;
    loaded_sweep=0;
    *(volatile uint32_t *)(GPIOA_BASE+0x28)=1u<<6;
    cleanup=1;reason=cause;stop_tick=now;state=FINISHED;
}
void motion_deadline_irq(uint32_t now)
{
    if(state<ARMED || state>PULSING)return;
    if(due(now,deadline) || due(now,hard_end))trip(EXPIRED,now);
    else if(due(now,health_due))trip(STALE_SENSOR,now);
}
static int current(void){return (int)origin+(((int)raw_last-raw_origin+6144)%4096-2048);}
/* Position-mode rate and acceleration are cached separately from the STS registers.
 * These two native handlers only configure the planner; neither enables torque. */
static void load_motion_rates(void)
{
    position_pid((int32_t *)pid_state_arr);
    pid_update_speed(pid_state_arr);
}
static void restore(void)
{
    /* Caller holds the motion lock until all old-lease writes have finished. */
    if(!cleanup)return;
    servo_regs_arr[40]=0;
    pwm_apply_output(timer_ctrl_arr,0,0,0);
    servo_regs_arr[33]=0;
    memcpy(servo_regs_arr+41,saved,sizeof saved);
    int position=current();
    if(position>=0 && position<=4095)set16(servo_regs_arr+42,(uint16_t)position);
    /* Suppress any pending goal/PWM update that would re-enable torque. */
    memset(pid_state_arr,0,4);
    load_motion_rates();
    servo_regs_arr[41]=saved[0]; /* Preserve the native register even when its effective acceleration was capped. */
    servo_regs_arr[40]=0;
    profile_end_trial();
    cleanup=0;
}
void motion_stop(void)
{
    uint32_t mask=disable_irq();
    if(state>=ARMED && state<=PULSING)trip(EXPLICIT,encoder_ticks());
    restore();
    profile_end_trial();
    restore_irq(mask);
}
void motion_poll(void)
{
    /* UART can ARM, MOVE or STOP at any foreground instruction. The health
     * tuple, lease frame, state/torque comparison and cleanup are one bounded
     * transaction. Resample time inside it: the caller may have been delayed. */
    uint32_t mask=disable_irq(),now=encoder_ticks();
    if(!cleanup && state>=ARMED && state<=PULSING){
    uint32_t m,o,oldest;uint16_t raw;
    int healthy=encoder_health(now,&raw,&m,&o,&oldest);
    uint8_t why=0;
    raw_last=raw;
    if(!healthy || m!=motor_errors || o!=output_errors)why=STALE_SENSOR;
    else if(servo_regs_arr[65] || dual_faulted())why=ALARM;
    else if(current()<low || current()>high)why=TRAVEL;
    else if(servo_regs_arr[33]!=(state==PULSING?2:0) || servo_regs_arr[40]!=(state==ARMED?0:1))why=CHANGED;
    if(why)trip(why,now);
    else health_due=oldest+2*MS;
    }
    restore();
    restore_irq(mask);
}
static int arm(const uint8_t *p,unsigned len,uint32_t now)
{
    if(len!=22 || !u32(p+1) || u32(p+1)==token)return INVALID;
    if(motion_exclusive() || servo_regs_arr[40] || servo_regs_arr[33] || servo_regs_arr[64])return BUSY;
    for(unsigned i=0;i<3;i++)if(u32(p+5+4*i)!=((volatile const uint32_t *)0x1ffff7ac)[i])return WRONG_UNIT;
    uint16_t l=u16(p+17),h=u16(p+19),pos=u16(servo_regs_arr+56);
    if(l>=h || h>4095 || h-l>256 || pos<l || pos>h || !p[21] || p[21]>120 ||
       l<u16(servo_regs_arr+9) || h>u16(servo_regs_arr+11) || !u16(servo_regs_arr+48) ||
       p[21]>u16(servo_regs_arr+48) || p[21]>u16(servo_regs_arr+16))return OUT_OF_RANGE;
    uint32_t oldest;
    /* The qualified native coordinates and speed units use this board phase. */
    if(servo_regs_arr[65] || dual_faulted() || servo_regs_arr[18]!=0x0c || !servo_regs_arr[55] ||
       u32(pid_state_arr) ||
       !encoder_health(now,&raw_origin,&motor_errors,&output_errors,&oldest))return UNHEALTHY;
    if(p[0]==6 && !dual_prepare_loaded_sweep())return UNHEALTHY;
    memcpy(saved,servo_regs_arr+41,sizeof saved);
    raw_last=raw_origin;origin=pos;low=l;high=h;cap=p[21];
    token=u32(p+1);seq=0;reason=OFF;
    loaded_sweep=p[0]==6;
    deadline=now+250*MS;hard_end=now+12000*MS;health_due=oldest+2*MS;
    state=ARMED;return OK;
}
static int act(const uint8_t *p,unsigned len)
{
    if(!len)return INVALID;
    if(p[0]==5){
        if(len!=5)return INVALID;
        motion_stop();return OK;
    }
    motion_poll();
    if(p[0]==1 || p[0]==6)return arm(p,len,encoder_ticks());
    if(len<7 || !motion_exclusive() || cleanup || u32(p+1)!=token)return WRONG_STATE;
    if(u16(p+5)!=seq+1u)return SEQUENCE;
    if(p[0]<2 || p[0]>4 || (p[0]==4?len!=7:len!=11))return INVALID;
    int value=0,rate=0;
    if(p[0]!=4){value=(int16_t)u16(p+7);rate=u16(p+9);}
    if(p[0]==2 && ((state!=ARMED && state!=MOVING) || origin+value<low ||
        origin+value>high || rate<1 || rate>80))return OUT_OF_RANGE;
    if(p[0]==3 && (loaded_sweep || (state!=ARMED && state!=PULSING) || value < -60 || value>60 ||
        value<-(int)cap || value>cap || rate<1 || rate>60))return OUT_OF_RANGE;
    if(p[0]==4 && state!=MOVING)return WRONG_STATE;
    uint32_t now=encoder_ticks();
    motion_deadline_irq(now);
    if(state==FINISHED)return WRONG_STATE;
    if(p[0]==2){
        servo_regs_arr[41]=5;set16(servo_regs_arr+46,rate);
        set16(servo_regs_arr+48,cap);set16(servo_regs_arr+42,origin+value);
        state=MOVING;
        load_motion_rates();
        pid_state_arr[0]=1;
    }else if(p[0]==3){
        if(state==ARMED)pulse_end=now+1800*MS;
        if(due(now+rate*MS,pulse_end+1)){trip(LIMIT,now);return OUT_OF_RANGE;}
        set16(servo_regs_arr+48,cap);set16(servo_regs_arr+44,value<0 ? 1024-value : value);
        servo_regs_arr[33]=2;state=PULSING;
    }
    deadline=now+(p[0]==3?rate:250)*MS;
    servo_regs_arr[40]=1;++seq;
    return OK;
}
int motion_command(const uint8_t *p,unsigned len)
{
    /* ARM snapshots native/raw position, encoder counters and a fresh clock
     * under the same lock as publication. All other A5 transitions share it. */
    uint32_t mask=disable_irq();
    result=act(p,len);
    restore_irq(mask);
    return result==OK?(int)len:-1;
}
int motion_status(uint8_t *out,unsigned len)
{
    if(len!=32 && len!=33)return -1;
    uint32_t mask=disable_irq(),now=encoder_ticks();
    memcpy(out,"SM\1",3);out[3]=result;memcpy(out+4,&token,4);set16(out+8,seq);
    out[10]=state;out[11]=reason;memcpy(out+12,&now,4);
    uint32_t d=deadline,t=stop_tick;memcpy(out+16,&d,4);
    set16(out+20,origin);set16(out+22,raw_origin);memcpy(out+24,&t,4);
    set16(out+28,low);set16(out+30,high);
    if(len==33)out[32]=state==ARMED ? loaded_sweep : motion_bias_paused();
    restore_irq(mask);return len;
}
