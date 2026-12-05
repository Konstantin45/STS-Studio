#include <cassert>
#include <cstdio>
#include <cfloat>
#include <vector>
#include <random>
#include "Arduino.h"
#include <memory>
#define private public
#include "ReferenceInterpolator.h"
#undef private
#include "native_trajectory.h"
uint32_t review_time;
static unsigned pairs,interpolations;
static float worst_residual,worst_derivative,worst_overshoot;
namespace native_fixture {
static uint8_t servo_regs_arr[88];
static uint8_t native_enabled;
static uint32_t native_due;
static float native_position,native_velocity,native_goal;
static struct {float maximum_velocity;} configuration={3250};
static const decltype(configuration)*profile=&configuration;
static unsigned writes;
static unsigned word(unsigned i){return servo_regs_arr[i]|unsigned(servo_regs_arr[i+1])<<8;}
static int signed_word(unsigned n,unsigned sign){return n&sign ? -int(n&~sign):int(n);}
static float native_scale(){return 1;}
static void sp_cpp_native_reference(float p,float v,int,unsigned,bool){assert(p==native_position && v==native_velocity);++writes;}
#undef NATIVE_SQRT
#include "native_reference_extracted.inc"
static void reset(unsigned acceleration){
    std::fill(servo_regs_arr,servo_regs_arr+88,0);
    servo_regs_arr[41]=acceleration;servo_regs_arr[85]=50;servo_regs_arr[86]=1;
    servo_regs_arr[46]=3250&255;servo_regs_arr[47]=3250>>8;
    native_enabled=1;native_due=108000;native_position=1200;native_goal=2400;native_velocity=0;writes=0;
}
static void fallback_and_cadence(){
    std::vector<std::pair<float,float>> explicit_accel;
    reset(50);
    for(unsigned i=1;i<=120;++i){native_reference(i*108000);explicit_accel.push_back({native_position,native_velocity});}
    reset(0);
    for(unsigned i=1;i<=120;++i){native_reference(i*108000);assert(explicit_accel[i-1]==std::make_pair(native_position,native_velocity));}
    assert(native_position==native_goal && native_velocity==0);
    reset(0);servo_regs_arr[85]=25;servo_regs_arr[86]=2;
    native_reference(108000);assert(explicit_accel[0]==std::make_pair(native_position,native_velocity));
    reset(0);servo_regs_arr[85]=servo_regs_arr[86]=255;
    native_reference(108000);assert(native_velocity==3250 && native_position==1229.25f);
    reset(50);native_due=0xffff0000u;
    native_reference(0xffff0000u);assert(writes==1 && native_due==uint32_t(0xffff0000u+108000u));
    native_reference(native_due);assert(writes==2 && native_due==uint32_t(0xffff0000u+216000u));
    reset(0);
    ReferenceInterpolator r;r.setLoadTimeInterval(18000);r.setGetTimeInterval(600);
    review_time=0;r.updateTiming();r.loadNew(native_position,0,0);
    std::mt19937 rng(14);unsigned old_due=108000,old_count=0,first=0,last=0;
    for(unsigned i=1;i<=30000;++i){
        unsigned now=i*3600+rng()%3600,before=writes;
        review_time=now/6;
        native_reference(now);
        if(writes!=before){
            assert(native_due==(writes+1)*108000);
            assert(now-writes*108000<3600);
            if(!first)first=now;
            last=now;
            r.updateTiming();r.loadNew(native_position,native_velocity,0);
        }
        if(now>=old_due){old_due=now+108000;++old_count;}
        r.calculateNext();
    }
    assert(writes==1000 && old_count<writes);
    assert(std::abs(int(r.loadTimeInterval)-18000)<=100);
    std::printf("PASS explicit R41=50 equals R41=0/R85=50/R86=1; scheduled jitter: new=%u old=%u writes; mean new interval=%g us; original interpolator learned=%u us\n",writes,old_count,(last-first)/6.0/(writes-1),r.loadTimeInterval);
}
}
static void check_pair(float p0,float v0,float p1,float v1)
{
    float tolerance=8*FLT_EPSILON*std::max(1.0f,std::max(std::abs(p0),std::abs(p1)));
    float residual=(p1-p0)-.009f*(v0+v1);
    worst_residual=std::max(worst_residual,std::abs(residual));
    assert(std::abs(residual)<=tolerance);
    ReferenceInterpolator r;
    r.setLoadTimeInterval(18000);r.setGetTimeInterval(600);
    r.timingInvalid=false;r.refInvalid=false;
    r.pos[0]=p0;r.vel[0]=v0;r.pos[1]=p1;r.vel[1]=v1;
    r.pos[2]=p1;r.vel[2]=v1;
    for(int branch=0;branch<2;++branch){
        if(branch){r.pos[1]=p0;r.vel[1]=v0;r.pos[2]=p1;r.vel[2]=v1;}
        for(int i=0;i<=30;++i){
            int offset=(branch?0:-18000)+i*600;
            r.midPointTimeOffset=offset-600;r.stepAndUpdateInter();
            float p,v;int32_t effort;std::tie(p,v,effort)=r.get();
            float t=i/30.0f;
            float expected=p0+.018f*(v0*t+.5f*(v1-v0)*t*t);
            assert(std::abs(p-expected)<=tolerance*2);
            assert(std::abs(v-(v0+(v1-v0)*t))<=.002f);
            float derivative=(p1-p0)/.018f+(t-.5f)*(v1-v0);
            worst_derivative=std::max(worst_derivative,std::abs(derivative-v));
            assert(std::abs(derivative-v)<=tolerance/.018f+.004f);
            ++interpolations;
        }
    }
    ++pairs;
}
static void run(float start,float goal,float speed,float acceleration)
{
    float p=start,v=0;
    unsigned step;
    for(step=0;step<10000;++step){
        float oldp=p,oldv=v;
        native_plan(&p,&v,goal,speed,acceleration,true);
        check_pair(oldp,oldv,p,v);
        assert(std::abs(v)<=speed+.002f);
        float tolerance=8*FLT_EPSILON*std::max(1.0f,std::abs(p));
        if(acceleration)assert(std::abs(v-oldv)<=acceleration*.018f+tolerance/.018f);
        worst_overshoot=std::max(worst_overshoot,goal>=start?p-goal:goal-p);
        if((goal>=start?p-goal:goal-p)>std::max(.05f,tolerance*4)){std::fprintf(stderr,"overshoot start=%g goal=%g a=%g step=%u oldp=%g oldv=%g p=%g v=%g tol=%g\n",start,goal,acceleration,step,oldp,oldv,p,v,tolerance);assert(false);}
        if(p==goal && v==0)break;
    }
    assert(step<10000);
    if(!acceleration)assert(step<4+std::abs(goal-start)/(speed*.018f));
}
int main()
{
    native_fixture::fallback_and_cadence();
    for(float a:{0.0f,100.0f,5000.0f,25500.0f,6502500.0f})
        for(float start:{0.0f,1200.0f,-4096.0f,16384.0f})
            for(float distance:{.01f,.1f,1.0f,29.25f,58.5f,100.0f,300.0f,1000.0f,8380.0f})
                for(float sign:{-1.0f,1.0f})run(start,start+sign*distance,3250,a);
    std::mt19937 rng(71);std::uniform_real_distribution<float> target(-3000,3000);
    for(float a:{0.0f,100.0f,5000.0f,25500.0f}){
        float p=1200,v=3250,goal=0;
        for(unsigned i=0;i<10000;++i){
            if(i%137==0)goal=target(rng);
            float oldp=p,oldv=v;
            native_plan(&p,&v,goal,3250,a,true);check_pair(oldp,oldv,p,v);
            assert(std::abs(v)<=3250.002f);
            if(a)assert(std::abs(v-oldv)<=a*.018f+.02f);
        }
    }
    float p=0,v=0;
    for(int i=0;i<100;++i){float oldp=p,oldv=v;native_plan(&p,&v,0,-3250,5000,false);check_pair(oldp,oldv,p,v);}
    assert(v==-3250);
    std::printf("PASS 360 float32 start/stop cases; 40000 retarget steps; 100 speed-mode steps; %u pairs, %u original interpolator samples; max residual=%g, max derivative error=%g; max float32 overshoot=%g\n",pairs,interpolations,worst_residual,worst_derivative,worst_overshoot);
}
