/* SP4 owns the immutable setup; coefficient changes require a new profile. */
#include "setup_values.h"
static void trip();
static const sp_profile *setup_profile;

static sp_gains setup_gains(const DCServo *s)
{
    return {s->inertiaMarg,s->velControlSpeed,s->filterSpeed,s->controlSpeed,
            s->backlashControlSpeed,s->backlashControlSpeedVelGain,s->backlashSize};
}
static bool setup_matches(const sp_gains& g)
{
    return setup_profile&&std::memcmp(&g,&setup_profile->initial_gains,sizeof(g))==0;
}
static bool setup_bind(const sp_profile *p)
{
    setup_profile=nullptr;
    const auto& g=p->initial_gains;
    const auto& v=p->initial_setup;
    // The caller validates the profile; SP4 validates its CRC before binding.
    if(!std::isfinite(g.inertia)||g.inertia<1||!g.velocity_speed||!g.filter_speed||
       v.cycle_us<200||v.cycle_us>16000||v.complementary_a<0||v.complementary_a>511)return false;
    for(auto value:v.l)if(!std::isfinite(value))return false;
    for(auto value:v.a_inverse_k)if(!std::isfinite(value))return false;
    if(v.l[0]<0||v.l[1]<0||v.l[2]<0||v.l[3]<0||v.l[3]>.1f||
       v.l[4]<0||v.l[5]<0||v.l[5]>10||v.l[6]!=g.backlash_size)return false;
    setup_profile=p;
    return true;
}
uint32_t sp_setup_cycle(){return setup_profile->initial_setup.cycle_us;}
bool sp_setup_apply(DCServo *s)
{
    if(!setup_matches(setup_gains(s))||s->cycleTime!=sp_setup_cycle()){
        setup_profile=nullptr;trip();return false;
    }
    const auto& v=setup_profile->initial_setup;
    ThreadInterruptBlocker blocker;
    for(unsigned i=0;i<7;i++)s->L[i]=v.l[i];
    for(unsigned i=0;i<3;i++)s->kalmanFilter->AInvXK[i]=v.a_inverse_k[i];
    s->backlashControlGain=s->L[4]*100*100;
    s->outputEncoderFilter.aFixed=v.complementary_a;
    return true;
}
