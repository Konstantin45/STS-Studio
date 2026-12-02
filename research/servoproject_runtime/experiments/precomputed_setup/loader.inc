/* Generated experiment only: no profile or wire-format change. */
#include "setup_values.h"
static void trip();
static struct {
    SetupValues values;
    sp_gains gains;
    const sp_profile *profile;
    uint32_t crc;
    bool valid;
} setup_cache;
static const sp_profile *setup_active_profile;

static sp_gains setup_gains(const DCServo *s)
{
    return {s->inertiaMarg,s->velControlSpeed,s->filterSpeed,s->controlSpeed,
            s->backlashControlSpeed,s->backlashControlSpeedVelGain,s->backlashSize};
}
extern "C" bool sp_setup_prepare(const sp_profile *p,const sp_gains *g,const SetupValues *v,uint32_t profile_crc)
{
    setup_cache.valid=false;
    if(!p||!g||!v||!sp_profile_validate(p)||!std::isfinite(g->inertia)||g->inertia<1||
       !g->velocity_speed||!g->filter_speed||v->cycle_us<200||v->cycle_us>16000||
       v->complementary_a<0||v->complementary_a>511)return false;
    for(auto value:v->l)if(!std::isfinite(value))return false;
    for(auto value:v->a_inverse_k)if(!std::isfinite(value))return false;
    if(v->l[0]<0||v->l[1]<0||v->l[2]<0||v->l[3]<0||v->l[3]>.1f||
       v->l[4]<0||v->l[5]<0||v->l[5]>10||v->l[6]!=g->backlash_size)return false;
    if(profile_crc!=sp_store_crc(p,sizeof(*p)))return false;
    setup_cache.values=*v;setup_cache.gains=*g;setup_cache.profile=p;
    setup_cache.crc=profile_crc;setup_cache.valid=true;
    return true;
}
static bool setup_matches(const sp_gains& g)
{
    return setup_cache.valid&&setup_cache.profile==setup_active_profile&&
        std::memcmp(&g,&setup_cache.gains,sizeof(g))==0;
}
static bool setup_bind(const sp_profile *p)
{
    setup_active_profile=p;
    if(!setup_matches(p->initial_gains)||setup_cache.crc!=sp_store_crc(p,sizeof(*p))){
        setup_cache.valid=false;return false;
    }
    return true;
}
uint32_t sp_setup_cycle(){return setup_cache.values.cycle_us;}
bool sp_setup_apply(DCServo *s)
{
    if(!setup_matches(setup_gains(s))||s->cycleTime!=setup_cache.values.cycle_us){
        setup_cache.valid=false;trip();return false;
    }
    ThreadInterruptBlocker blocker;
    for(unsigned i=0;i<7;i++)s->L[i]=setup_cache.values.l[i];
    for(unsigned i=0;i<3;i++)s->kalmanFilter->AInvXK[i]=setup_cache.values.a_inverse_k[i];
    s->backlashControlGain=s->L[4]*100*100;
    s->outputEncoderFilter.aFixed=setup_cache.values.complementary_a;
    return true;
}
