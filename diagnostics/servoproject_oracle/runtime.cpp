// Test seams only; all controller/observer/filter equations are compiled from
// SHA-checked, original ServoProject sources. This ELF is not device firmware.
#include <Arduino.h>
#include <Eigen/Dense>
#include <memory>
#include <cstring>
#include <new>
#include <cstdlib>
#define private public
#define protected public
#include "Control/DCServo.h"
#undef private
#undef protected
#include "coefficients.h"

static_assert(sizeof(long)==4 && sizeof(float)==4 && sizeof(int)==4,"ARM source representation required");
uint32_t oracle_time=0;
alignas(8) static unsigned char servo_storage[sizeof(DCServo)];
static DCServo* servo;
static EncoderHandlerInterface* motor;
static EncoderHandlerInterface* output;
static CurrentControlModel* actuator;
static PwmHandler* bridge;

extern "C" void oracle_init()
{
    // Deliberately explicit initial storage: upstream does not initialize the
    // complementary filter's lastHighFrqInFixed member in its constructor.
    memset(servo_storage,0,sizeof(servo_storage));
    Eigen::Matrix3f a,ai;Eigen::Vector3f b;Eigen::Matrix<float,3,7> poly;
    for(int i=0;i<3;i++){b[i]=coeff_b[i];for(int j=0;j<3;j++){a(i,j)=coeff_a[i*3+j];ai(i,j)=coeff_ai[i*3+j];}for(int j=0;j<7;j++)poly(i,j)=coeff_k[i*7+j];}
    motor=new EncoderHandlerInterface;output=new EncoderHandlerInterface;bridge=new PwmHandler;
    actuator=new CurrentControlModel(coeff_current[0],coeff_current[1],std::unique_ptr<PwmHandler>(bridge));
    std::array<int16_t,512> force{},friction{};
    auto config=std::unique_ptr<ControlConfigurationInterface>(new DefaultControlConfiguration(a,b,20000.0f,0,force,friction,motor));
    servo=new(servo_storage) DCServo(std::unique_ptr<CurrentController>(actuator),std::unique_ptr<EncoderHandlerInterface>(motor),std::unique_ptr<EncoderHandlerInterface>(output),std::unique_ptr<KalmanFilter>(new KalmanFilter(a,b,ai,poly)),std::move(config));
    // Explicit test precondition; this is not a silent change to the original
    // constructor or a claim about its unspecified initial high-frequency input.
    servo->outputEncoderFilter.lastHighFrqInFixed=0;
}

// Input: [time_us,main_position,output_position,raw_phase12,enabled,open_loop,
// pwm_mode,only_main,internal_ff,new_reference,ref_position,ref_velocity,ref_ff,
// timing_event,duty_cap,control_speed,velocity_speed,filter_speed,inertia,
// outer_speed,outer_velocity_gain,backlash_size]. All flags are 0/1.
extern "C" void oracle_step(const float* p,float* result)
{
    oracle_time=(uint32_t)p[0];motor->value=p[1];output->value=p[2];motor->raw=(uint16_t)p[3];bridge->cap=(int)p[14];
    servo->setControlSpeed((uint8_t)p[15],(uint16_t)p[16],(uint16_t)p[17],p[18]);
    servo->setBacklashControlSpeed((uint8_t)p[19],(uint8_t)p[20],(uint8_t)p[21]);
    servo->enable(p[4]!=0);servo->openLoopMode(p[5]!=0,p[6]!=0);servo->onlyUseMainEncoder(p[7]!=0);servo->enableInternalFeedForward(p[8]!=0);
    if(p[13])servo->triggerReferenceTiming();
    if(p[9])servo->loadNewReference(p[10],p[11],(int16_t)p[12]);
    const float before_i=servo->Ivel,previous_vref=servo->vControlRef,previous_v=servo->x[1];
    const int previous_pwm=servo->pwm,previous_limited=actuator->getLimitedRef();
    auto before_ref=servo->refInterpolator.get();
    servo->controlLoop();
    int n=0;
    result[n++]=before_i;result[n++]=servo->Ivel;result[n++]=previous_vref;result[n++]=previous_v;
    result[n++]=previous_pwm;result[n++]=previous_limited;
    for(int i=0;i<3;i++)result[n++]=servo->x[i];
    for(int i=0;i<3;i++)result[n++]=servo->kalmanFilter->xhat[i];
    result[n++]=servo->vControlRef;result[n++]=servo->pwm;result[n++]=servo->kalmanControlSignal;result[n++]=servo->posDiff;
    result[n++]=servo->rawOutputPos;result[n++]=servo->outputPosOffset;
    result[n++]=servo->outputEncoderFilter.outFixed;result[n++]=servo->outputEncoderFilter.lastHighFrqInFixed;result[n++]=servo->outputEncoderFilter.outWrapAround;
    result[n++]=actuator->u;result[n++]=actuator->y;result[n++]=actuator->getLimitedRef();result[n++]=bridge->damping;
    result[n++]=std::get<0>(before_ref);result[n++]=std::get<1>(before_ref);result[n++]=std::get<2>(before_ref);
    auto after_ref=servo->refInterpolator.get();result[n++]=std::get<0>(after_ref);result[n++]=std::get<1>(after_ref);result[n++]=std::get<2>(after_ref);
    for(int i=0;i<7;i++)result[n++]=servo->L[i];
    for(int i=0;i<3;i++)result[n++]=servo->kalmanFilter->AInvXK[i];
    result[n++]=actuator->vel;result[n++]=servo->pendingIntegralCalc;result[n++]=bridge->limited;
    result[n++]=servo->refInterpolator.midPointTimeOffset;result[n++]=servo->refInterpolator.loadTimeInterval;
}

// Direct, traceable state fixtures for discriminating call-order tests.
extern "C" void oracle_seed(const float* p)
{
    servo->Ivel=p[0];servo->vControlRef=p[1];servo->x[1]=p[2];servo->pwm=(int)p[3];
    actuator->ref=(int)p[4];actuator->lastULimited=false;servo->pendingIntegralCalc=p[5]!=0;
    for(int i=0;i<3;i++)servo->kalmanFilter->xhat[i]=p[6+i];
}
extern "C" void oracle_state(float* p){p[0]=sizeof(DCServo);p[1]=sizeof(KalmanFilter);p[2]=sizeof(ReferenceInterpolator);p[3]=sizeof(ComplementaryFilter);}
extern "C" void oracle_force(int index,int force,int friction)
{
    auto*c=static_cast<DefaultControlConfiguration*>(servo->controlConfig.get());
    c->posDepForceCompVec[index]=force;c->posDepFrictionCompVec[index]=friction;
}

extern "C" void* _sbrk(int n){extern char end;static char*p=&end;char*old=p;p+=n;return old;}
extern "C" void _exit(int){for(;;){}}
extern "C" void __cxa_pure_virtual(){__builtin_trap();}
void* __dso_handle;
void* operator new(std::size_t n){return malloc(n);}
void operator delete(void*p) noexcept {free(p);}
namespace std {
void __throw_bad_alloc(){__builtin_trap();}
void __throw_length_error(const char*){__builtin_trap();}
void __throw_bad_array_new_length(){__builtin_trap();}
}
