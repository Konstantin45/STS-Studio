/* Research translation for CODE-SIZE measurement, not equivalence-certified.
 * ServoProject by Adam Backstrom, CC BY3.0 United States, pinned7a80c914.
 * The sequence follows DCServo.cpp216-377. No hardware/register writes.
 */
#include "runtime.h"
#include <math.h>
#include <string.h>

/* Retained by the offline linker to include genuine runtime RAM in its map. */
struct sp_state sp_runtime_state;
const uint32_t sp_layout_sizes[]={sizeof(struct sp_config),sizeof(struct sp_state),sizeof(struct sp_reference),sizeof(struct sp_plant),sizeof(struct sp_gains)};

static float bounded(float x,float lo,float hi) { return fminf(fmaxf(x,lo),hi); }
static int16_t clamp16(float x) { return (int16_t)bounded(x,-32768,32767); }
static int iabs(int x) { return x<0?-x:x; }
static int wrap(int x,int n) { int y=x%n;return y<0?y+n:y; }

/* DCServo::calculateAndUpdateLVector, preserving its mixed double/float
 * arithmetic. Publication/IRQ ownership belongs to the future adapter. */
void sp_select(struct sp_state *state,struct sp_config *c,const struct sp_plant *p,const struct sp_gains *g)
{
    float dt=p->a[1],a=p->a[4],b=p->b[1],m=g->inertia;
    float pos_pole=exp(-dt*g->position_speed);
    float vel_pole=exp(-1.0f*dt*g->velocity_speed);
    c->l[0]=(1.0f-pos_pole)/dt;
    vel_pole=fminf(fminf(vel_pole,a),1.0f);
    float l1=m*(a-2.0f*vel_pole+1.0f)+2.0f*sqrt(m*(m-1.0f)*(1.0f-vel_pole)*(a-vel_pole));
    float l2=(l1*l1/m+(a-1.0f)*(m*(a-1.0f)-2.0f*l1))/4.0f;
    c->l[1]=l1/b;c->l[2]=l2/b;c->l[3]=fminf(10*c->l[2],0.1f);
    float continuous=(1.0f-a)/dt;
    float cycle=continuous<=0.01f?dt:-log(a)/continuous;
    float outer_pole=g->outer_speed*cycle;
    c->l[4]=outer_pole/100.0f/100.0f;
    c->l[5]=g->outer_velocity_gain*(1.0f/255)*(1.0f/10)*100.0f;
    c->l[6]=g->backlash_size;c->backlash_size=g->backlash_size;
    float marginal_pole=0.5f*(a-b*c->l[1]/m+1.0f);
    uint16_t minimum=round(-log(marginal_pole)/dt*g->filter_speed/g->velocity_speed);
    float speed=g->filter_speed>minimum?g->filter_speed:minimum;
    float s2=speed*speed,s3=s2*speed,s4=s3*speed,s5=s4*speed,s6=s5*speed,k[3];
    for(int i=0;i<3;i++) {
        const float *q=p->poly_k+7*i;
        k[i]=q[0]*s6+q[1]*s5+q[2]*s4+q[3]*s3+q[4]*s2+q[5]*speed+q[6];
    }
    for(int i=0;i<3;i++) {
        const float *q=p->a_inverse+3*i;
        /* Eigen's 3-term product reduction is right-recursive. The other
         * association differs by one float32 ULP for valid inertia settings. */
        c->a_inverse_k[i]=q[0]*k[0]+(q[1]*k[1]+q[2]*k[2]);
    }
    state->backlash_gain=c->l[4]*100*100;
    float af=outer_pole!=0.0f?1.0f-outer_pole:0.0f;
    c->complementary_a512=(int32_t)(af*512);
    if(c->complementary_a512<0)c->complementary_a512=0;
    if(c->complementary_a512>511)c->complementary_a512=511;
    c->a01=dt;c->a11=a;c->b0=p->b[0];c->b1=b;c->b1_inverse=1.0f/b;
    float rounded=round(cycle/0.0002f)*0.0002f;
    c->cycle_us=(uint32_t)(rounded*1000000ul);
}

/* ReferenceInterpolator.cpp: preserve the operation order and narrowing. */
static void next(struct sp_reference *r)
{
    if(r->ref_invalid) {
        r->inter_pos=r->pos[2];r->inter_vel=r->vel[2];r->inter_feed=r->feed[2];return;
    }
    if(r->midpoint<2*r->load_us)r->midpoint+=r->get_us;
    float t=bounded(r->midpoint*r->inverse_load,-1.0f,1.2f);
    int i=1;
    if(t<0) {
        t+=1;
        float s=fmaxf(r->midpoint*r->inverse_get+1,0);
        r->inter_feed=r->feed[0]*(1-s)+r->feed[1]*s;i=0;
    } else r->inter_feed=r->feed[1];
    float dv=r->vel[i+1]-r->vel[i];
    r->inter_vel=r->vel[i]+t*dv;
    r->inter_pos=r->pos[i]+t*(r->pos[i+1]-r->pos[i]+r->dt_half*(t*dv-dv));
}
static void reset_reference(struct sp_reference *r)
{ r->timing_invalid=r->ref_invalid=true;next(r); }
void sp_load(struct sp_reference *r,float p,float v,int32_t u)
{
    if(r->ref_invalid) {
        if(!r->timing_invalid)r->ref_invalid=false;
        for(int i=0;i<3;i++){r->pos[i]=p;r->vel[i]=v;r->feed[i]=u;}
    } else {
        if(r->midpoint>-(int)r->load_us)r->midpoint-=r->load_us;
        for(int i=0;i<2;i++){r->pos[i]=r->pos[i+1];r->vel[i]=r->vel[i+1];r->feed[i]=r->feed[i+1];}
        r->pos[2]=p;r->vel[2]=v;r->feed[2]=u;
    }
}
void sp_timing(struct sp_reference *r,uint16_t us)
{
    if(r->timing_invalid){r->midpoint=2*r->get_us;r->timing_invalid=false;}
    else {
        uint16_t period=us-r->last_update,since=us-r->last_get;
        int16_t error=2*r->get_us-(r->midpoint+since),period_error=period-r->load_us;
        r->midpoint+=error/8;r->load_us+=period_error/16;
        r->dt_half=r->load_us*0.000001f*0.5f;r->inverse_load=1.0f/r->load_us;
    }
    r->last_update=us;
}
void sp_init(struct sp_state *s,const struct sp_config *c,float main,float output)
{
    memset(s,0,sizeof *s);
    s->x[0]=s->xhat[0]=main;s->raw_output=output;
    s->offset=s->initial_offset=output-main;
    s->filter_output=output*512;
    /* Explicit baseline: upstream leaves this field uninitialized. It is a
     * documented unresolved equivalence/startup contract, not hidden parity. */
    s->filter_high=main*512;
    s->ref.get_us=c->cycle_us;s->ref.load_us=c->load_us;
    s->ref.inverse_get=1.0f/c->cycle_us;s->ref.inverse_load=1.0f/c->load_us;
    s->ref.dt_half=c->load_us*0.000001f*0.5f;
    reset_reference(&s->ref);sp_load(&s->ref,output,0,0);
}

/* ResistiveEncoderHandler.cpp; sensor domain is the original 16-bit summed
 * ADC input. AS5600 conversion into that domain is not implemented here. */
float sp_output_map(const int16_t *map,uint16_t sensor,float scaling)
{
    if(scaling<0)sensor=65535-sensor;
    int t=((sensor/16)*1025+32)/64,i=t/64;if(i>1023)i=1023;t-=i*64;
    int comp=map[i]*(64-t)+map[i+1]*t;
    comp=(comp+(comp<0?-2:2))/4;
    return (sensor-comp)*fabsf(scaling);
}
struct sp_channels sp_pwm_channels(const struct sp_config *c,int output,bool damping,bool brake)
{
    int period=c->pwm_divisor*1024-1;
    struct sp_channels r={period,period,0};
    if(brake)return r;
    if(c->pwm_invert)output=-output;
    if(output>1023)output=1023;else if(output<-1023)output=-1023;
    int magnitude=iabs(output),t=magnitude*255,i=t/1023;if(i>254)i=254;t-=i*1023;
    int value=(c->pwm256[i]*(1023-t)+c->pwm256[i+1]*t+511)/1023;
    if(damping)value=magnitude;
    value=c->pwm_divisor*value+((c->pwm_divisor-1)*value+512)/1024;
    r.first=output<0?value:0;r.second=output<0?0:value;
    if(damping){int temp=period-r.first;r.first=period-r.second;r.second=temp;}
    r.limited=c->pwm_invert?-output:output;return r;
}
static int limited_reference(const struct sp_state *s)
{return s->model_limited?s->model_current:s->model_reference;}
static void apply_model(struct sp_state *s,const struct sp_config *c,int reference,bool override,bool brake,bool damping,struct sp_result *out)
{
    int emf=(c->emf262144*s->model_velocity)/512,u=reference;
    if(!override) {
        s->model_reference=reference;
        int inverse=512*512/(reference>=0?c->stall512+emf:c->stall512-emf);
        u=reference*inverse/512;
    }
    out->brake=brake;out->damping=damping;
    out->channels=sp_pwm_channels(c,u,damping,brake);
    int limited=out->channels.limited;
    s->model_current=(c->stall512*limited+emf*iabs(limited))/512;
    s->model_pwm=limited;
    if(!override)s->model_limited=u!=limited;
}
static int force(const struct sp_config *c,int u,unsigned phase,float vel_ref,float vel,bool *brake)
{
    int direction=vel_ref>0?(vel>=0):vel_ref<0?-(vel<=0):0;
    unsigned i=phase*512/4096;
    *brake=fabsf(vel)<=1 || vel_ref==0;
    return u+c->force512[i]+c->friction512[i]*direction;
}
static void add(struct sp_average *s,int value)
{
    if(s->read){s->read=false;s->sum=s->half=s->n=0;}
    if(s->n>=32){s->sum=s->half;s->half=0;s->n=16;}
    if(s->n>=16)s->half+=value;
    ++s->n;s->sum+=value;
}
void sp_step(struct sp_state *s,const struct sp_config *c,const struct sp_input *in,struct sp_result *out)
{
    float position=0,velocity=0,next_velocity=0;int feed=0,control=0;
    if(in->enabled) {
        if(s->pending_integral) {
            float limited_diff=s->pwm-limited_reference(s);
            s->integral+=c->l[2]*(s->control_velocity-s->x[1]);
            s->integral-=c->l[3]*limited_diff;
        }
        position=s->ref.inter_pos;velocity=s->ref.inter_vel;feed=s->ref.inter_feed;
        s->position_timing=in->open_loop?0:s->ref.inter_pos-s->ref.pos[1];
        s->ref.last_get=in->micros;next(&s->ref);next_velocity=s->ref.inter_vel;
    }
    s->pending_integral=false;
    float error=in->main_position-s->xhat[0];
    for(int i=0;i<3;i++){s->xhat[i]+=c->a_inverse_k[i]*error;s->x[i]=s->xhat[i];}
    if(in->enabled && !in->open_loop) {
        s->position_error=position-s->offset-s->x[0];
        s->control_velocity=bounded(c->l[0]*s->position_error+velocity,-c->max_velocity,c->max_velocity);
        control=clamp16(c->l[1]*(s->control_velocity-s->x[1])+s->integral);
        if(c->internal_ff)control+=clamp16(c->b1_inverse*(next_velocity-c->a11*velocity));
        s->kalman_u=control;control+=feed;
        bool damping;
        s->pwm=force(c,control,in->motor_phase4096,velocity,s->control_velocity,&damping);
        damping|=fabsf(s->x[1])<=1;
        s->model_velocity=s->x[1];apply_model(s,c,s->pwm,false,false,damping,out);
        s->pending_integral=true;
    } else if(in->enabled) {
        s->integral=0;s->offset=s->raw_output-in->main_position;s->backlash_delay=0;
        if(in->pwm_open_loop){s->kalman_u=0;apply_model(s,c,feed,true,false,false,out);}
        else {
            control=feed;s->kalman_u=control;bool ignored;
            s->pwm=force(c,control,in->motor_phase4096,0,s->x[1],&ignored);
            apply_model(s,c,s->pwm,false,false,false,out);
        }
    } else {
        reset_reference(&s->ref);sp_load(&s->ref,s->raw_output,0,0);
        s->integral=0;s->offset=s->raw_output-in->main_position;s->backlash_delay=0;s->kalman_u=0;
        apply_model(s,c,0,true,true,false,out);
    }
    int u_comp=s->xhat[2]+s->kalman_u;
    s->xhat[0]+=c->a01*s->xhat[1]+c->b0*u_comp;
    s->xhat[1]=c->a11*s->xhat[1]+c->b1*u_comp;
    add(&s->control_average,limited_reference(s)-s->pwm+control);add(&s->current_average,s->model_current);
    if(in->has_output) {
        int low=(in->output_position-s->filter_wrap)*512,high=in->main_position*512;
        int delta=wrap(high-s->filter_high+1048576,2097152)-1048576;
        s->filter_output=(c->complementary_a512*(s->filter_output+delta)+(512-c->complementary_a512)*low)/512;
        s->filter_high=high;int wrapped=wrap(s->filter_output,2097152);
        s->filter_wrap+=(s->filter_output-wrapped)/2097152*4096;s->filter_output=wrapped;
        s->raw_output=s->filter_output*(1.0f/512)+s->filter_wrap;
    } else s->raw_output=in->main_position;
    if(in->enabled && !in->open_loop && !in->only_main) {
        if(!s->backlash_delay) {
            s->backlash_delay=8;
            int n=100-(int32_t)c->l[5]*iabs((int32_t)velocity);if(n<0)n=0;
            s->backlash_gain=c->l[4]*(1000+90*n);
            int direction=feed>1?1:feed<-1?-1:s->force_direction;
            if(direction!=s->force_direction)s->offset-=direction*c->backlash_size;
            s->force_direction=direction;
        }
        --s->backlash_delay;
        s->offset-=s->backlash_gain*(position-s->raw_output);
    }
}
