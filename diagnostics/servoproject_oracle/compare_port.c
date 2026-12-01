/* Comparison seam for the separately owned, provisional C runtime.
 * No controller equations are substituted in the supplied runtime.c.
 * This test exposes the same fields as the original-source ARM oracle.
 */
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "runtime.h"
#include "coefficients.h"
static struct sp_state state;
static struct sp_config config;
static struct sp_plant plant;
static struct sp_result result;
static int16_t forces[512],frictions[512],output_map[1025];
static uint16_t pwm_map[256];
static int enabled;

void oracle_init(void)
{
    memcpy(plant.a,coeff_a,sizeof plant.a);memcpy(plant.b,coeff_b,sizeof plant.b);
    memcpy(plant.a_inverse,coeff_ai,sizeof plant.a_inverse);memcpy(plant.poly_k,coeff_k,sizeof plant.poly_k);
    memset(&config,0,sizeof config);
    config.force512=forces;config.friction512=frictions;config.output1025=output_map;config.pwm256=pwm_map;
    config.max_velocity=20000;config.load_us=18000;config.pwm_divisor=1;
    config.stall512=(int)(coeff_current[0]*512);
    config.emf262144=(int)(coeff_current[1]*512*512);
    for(int i=0;i<256;i++)pwm_map[i]=(i*1023+127)/255;
    struct sp_gains gain={.inertia=1,.position_speed=20,.velocity_speed=80,.filter_speed=320,.outer_speed=10};
    sp_select(&state,&config,&plant,&gain);
    sp_init(&state,&config,0,0);
    /* Original Kalman constructor selects speed320 directly, before any
     * controller enable/minimum-speed adjustment. Source initial L and aFixed
     * are zero under our explicitly zero-initialized fixture. */
    float speed=320,s2=speed*speed,s3=s2*speed,s4=s3*speed,s5=s4*speed,s6=s5*speed,k[3];
    for(int i=0;i<3;i++){const float*q=plant.poly_k+7*i;k[i]=q[0]*s6+q[1]*s5+q[2]*s4+q[3]*s3+q[4]*s2+q[5]*speed+q[6];}
    for(int i=0;i<3;i++){const float*q=plant.a_inverse+3*i;config.a_inverse_k[i]=q[0]*k[0]+(q[1]*k[1]+q[2]*k[2]);}
    memset(config.l,0,sizeof config.l);config.complementary_a512=0;state.backlash_gain=0;enabled=0;
}
void oracle_step(const float*p,float*out)
{
    struct sp_gains gain={.inertia=p[18],.velocity_speed=p[16],.filter_speed=p[17],.position_speed=p[15],.outer_speed=p[19],.outer_velocity_gain=p[20],.backlash_size=p[21]};
    if(!enabled&&p[4])sp_select(&state,&config,&plant,&gain);
    enabled=p[4]!=0;config.internal_ff=p[8]!=0;
    if(p[13]&&enabled)sp_timing(&state.ref,(uint16_t)(uint32_t)p[0]);
    if(p[9])sp_load(&state.ref,p[10],p[11],(int16_t)p[12]);
    float previous_i=state.integral,previous_vref=state.control_velocity,previous_v=state.x[1];
    int previous_pwm=state.pwm,previous_limited=state.model_limited?state.model_current:state.model_reference;
    float ref_p=state.ref.inter_pos,ref_v=state.ref.inter_vel;int ref_ff=state.ref.inter_feed;
    struct sp_input input={.main_position=p[1],.output_position=p[2],.motor_phase4096=p[3],.micros=(uint16_t)(uint32_t)p[0],.enabled=enabled,.open_loop=p[5]!=0,.pwm_open_loop=p[6]!=0,.only_main=p[7]!=0,.has_output=true};
    sp_step(&state,&config,&input,&result);
    int n=0;out[n++]=previous_i;out[n++]=state.integral;out[n++]=previous_vref;out[n++]=previous_v;out[n++]=previous_pwm;out[n++]=previous_limited;
    for(int i=0;i<3;i++)out[n++]=state.x[i];for(int i=0;i<3;i++)out[n++]=state.xhat[i];
    out[n++]=state.control_velocity;out[n++]=state.pwm;out[n++]=state.kalman_u;out[n++]=state.position_error;
    out[n++]=state.raw_output;out[n++]=state.offset;out[n++]=state.filter_output;out[n++]=state.filter_high;out[n++]=state.filter_wrap;
    out[n++]=NAN; /* C prototype has no stored diagnostic pre-limit u. */
    out[n++]=state.model_current;out[n++]=state.model_limited?state.model_current:state.model_reference;out[n++]=result.damping;
    out[n++]=ref_p;out[n++]=ref_v;out[n++]=ref_ff;out[n++]=state.ref.inter_pos;out[n++]=state.ref.inter_vel;out[n++]=state.ref.inter_feed;
    for(int i=0;i<7;i++)out[n++]=config.l[i];for(int i=0;i<3;i++)out[n++]=config.a_inverse_k[i];
    out[n++]=state.model_velocity;out[n++]=state.pending_integral;out[n++]=result.channels.limited;out[n++]=state.ref.midpoint;out[n++]=state.ref.load_us;
}
void oracle_seed(const float*p)
{state.integral=p[0];state.control_velocity=p[1];state.x[1]=p[2];state.pwm=p[3];state.model_reference=p[4];state.model_limited=false;state.pending_integral=p[5]!=0;for(int i=0;i<3;i++)state.xhat[i]=p[6+i];}
void oracle_force(int index,int force,int friction){forces[index]=force;frictions[index]=friction;}
