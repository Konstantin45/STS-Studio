/* Hardware/ownership seam only. Control and communication method bodies
 * compile from the pinned ServoProject source, with their source hashes saved.
 * Nonflashable until the board safety/acquisition/transaction path is complete.
 */
#include <Arduino.h>
#include <Eigen/Dense>
#include <new>
#include <cstring>
#define private public
#define protected public
#include "Control/DCServo.h"
#include "Communication/CommunicationHandlers.h"
#undef protected
#undef private
#include "cpp_core.h"
extern "C" {
#include "profile_store.h"
#include "profile_validate.h"
}

sp_cpp_io sp_cpp_board;
uint32_t sp_cpp_step_started;
static DCServo *servo;
static DCServoCommunicationHandler *communication;
static EncoderHandlerInterface *motor,*output;
static CurrentControlModel *actuator;
static bool healthy;
static float velocity_bound;
static uint32_t reference_version;

static void trip()
{
    healthy=false;if(servo)servo->controlEnabled=false;
    sp_cpp_board.fault(sp_cpp_board.context);
}
static bool frame_ok(const sp_cpp_frame *f)
{
    return std::isfinite(f->main_position)&&std::isfinite(f->output_position)&&
        std::abs(f->main_position)<4194303.0f&&std::abs(f->output_position)<4194303.0f&&f->motor_phase4096<4096;
}
static bool filter_frame_ok(const sp_cpp_frame *frame)
{
    const auto& f=servo->outputEncoderFilter;
    float low=(frame->output_position-f.outWrapAround)*f.fixedPoint;
    if(!std::isfinite(low)||low<-2147483648.0f||low>=2147483648.0f)return false;
    int32_t high=frame->main_position*f.fixedPoint;
    int64_t difference=static_cast<int64_t>(high)-f.lastHighFrqInFixed;
    if(difference<INT32_MIN||difference>INT32_MAX)return false;
    int32_t delta=adam_std::wrapAroundDist<f.wrapAroundSize*f.fixedPoint>(static_cast<int32_t>(difference));
    int64_t left=static_cast<int64_t>(f.aFixed)*(f.outFixed+delta);
    int64_t right=static_cast<int64_t>(f.fixedPoint-f.aFixed)*static_cast<int32_t>(low);
    return left>=INT32_MIN&&left<=INT32_MAX&&right>=INT32_MIN&&right<=INT32_MAX&&
        left+right>=INT32_MIN&&left+right<=INT32_MAX;
}
class CheckedCurrentModel:public CurrentControlModel {
public:
    using CurrentControlModel::CurrentControlModel;
    void updateVelocity(float v) override {
        if(!std::isfinite(v)){trip();v=0;}
        CurrentControlModel::updateVelocity(v);
    }
    void applyChanges() override {
        // maxVel limits the source command, not measured velocity or overshoot.
        float emf_float=(backEmfCurrentFF*vel)/fixedPoint;
        if(!std::isfinite(emf_float)||std::abs(emf_float)>=2147483648.0f)trip();
        int32_t emf=healthy?static_cast<int32_t>(emf_float):0;
        uint32_t emf_magnitude=emf<0?0u-static_cast<uint32_t>(emf):static_cast<uint32_t>(emf);
        // Source back-calculation adds two signed products at physical duty <=1023.
        if(static_cast<uint32_t>(pwmToStallCurrentF)+emf_magnitude>0x7fffffffu/1023u)trip();
        if(healthy&&!pwmOverride){
            int32_t denominator=pwmToStallCurrentF+(ref>=0?emf:-emf);
            uint32_t magnitude=ref<0?0u-static_cast<uint32_t>(ref):static_cast<uint32_t>(ref);
            if(denominator<=0){trip();}
            else{
                uint32_t reciprocal=(fixedPoint*fixedPoint)/denominator;
                if(reciprocal&&magnitude>0x7fffffffu/reciprocal)trip();
            }
        }
        if(!healthy){CurrentControlModel::updateVelocity(0);CurrentControlModel::activateBrake();}
        CurrentControlModel::applyChanges();
    }
};
class CheckedObserver:public KalmanFilter {
public:
    using KalmanFilter::KalmanFilter;
    Eigen::Vector3f update(float y) override {
        auto result=KalmanFilter::update(y);
        if(!result.allFinite()||!std::isfinite(servo->Ivel)||std::abs(result[0])>=4194303.0f||
            std::abs(result[2])>2000000000.0f){
            trip();result<<y,0,0;reset(result);
        }
        return result;
    }
};
static bool qualify(unsigned position,unsigned velocity,unsigned filter,float inertia,
                    unsigned outer,unsigned outer_velocity,unsigned backlash)
{
    const auto& a=servo->controlConfig->getA();float dt=a(0,1);
    if(!velocity||!filter||!std::isfinite(inertia)||inertia<1)return false;
    // Check the domain before the original uint16 filter-rate conversion.
    float pole=std::min(a(1,1),expf(-dt*velocity));
    float l1=inertia*(a(1,1)-2*pole+1)+2*sqrtf(inertia*(inertia-1)*(1-pole)*(a(1,1)-pole));
    // Preserve the original /b then *b rounding before its uint16 conversion.
    l1=l1/servo->controlConfig->getB()[1];
    float at_margin=0.5f*(a(1,1)-servo->controlConfig->getB()[1]*l1/inertia+1);
    float requested=roundf(-logf(at_margin)/dt*filter/velocity);
    if(!(at_margin>0)||!std::isfinite(requested)||requested<0||requested>65535)return false;
    servo->setControlSpeed(position,velocity,filter,inertia);
    servo->setBacklashControlSpeed(outer,outer_velocity,backlash);
    servo->calculateAndUpdateLVector();
    return servo->L.allFinite()&&servo->kalmanFilter->AInvXK.allFinite();
}

template<class T,int Tag=0,class... A> static T* placed(A&&... a){
    alignas(T) static unsigned char storage[sizeof(T)];
    return new(storage) T(std::forward<A>(a)...);
}

extern "C" void sp_cpp_init(const sp_profile *p,const sp_cpp_frame *frame,sp_cpp_io io)
{
    sp_cpp_board=io;
    sp_cpp_unbind();velocity_bound=p?p->maximum_velocity:0;
    if(!sp_profile_validate(p)||!frame_ok(frame)||!std::isfinite(io.motor_units_per_rev)||
       io.motor_units_per_rev<=0){trip();return;}
    float stall=p->stall_current*512.0f,emf=p->back_emf*262144.0f;
    // These source constructor conversions must be defined before activation.
    if(!(p->plant.a[1]>0&&p->plant.a[4]>0&&p->plant.b[1]>0&&p->maximum_velocity>0&&
         std::isfinite(1.0f/p->plant.b[1])&&stall>=1&&stall<2147483648.0f&&
         emf>-2147483648.0f&&emf<2147483648.0f)){trip();return;}
    Eigen::Matrix3f a,ai;Eigen::Vector3f b;Eigen::Matrix<float,3,7> poly;
    for(int i=0;i<3;i++){
        b[i]=p->plant.b[i];
        for(int j=0;j<3;j++){a(i,j)=p->plant.a[i*3+j];ai(i,j)=p->plant.a_inverse[i*3+j];}
        for(int j=0;j<7;j++)poly(i,j)=p->plant.poly_k[i*7+j];
    }
    motor=placed<EncoderHandlerInterface,0>(io.motor_units_per_rev);output=placed<EncoderHandlerInterface,1>();
    motor->value=frame->main_position;motor->raw=frame->motor_phase4096;output->value=frame->output_position;
    auto bridge=placed<PwmHandler>();
    actuator=placed<CheckedCurrentModel>(p->stall_current,p->back_emf,std::unique_ptr<PwmHandler>(bridge));
    const auto& force=*reinterpret_cast<const std::array<int16_t,512>*>(p->force);
    const auto& friction=*reinterpret_cast<const std::array<int16_t,512>*>(p->friction);
    auto config=placed<DefaultControlConfiguration>(a,b,p->maximum_velocity,0.0f,force,friction,motor);
    // Positive roundf bins 1..80 yield 200..16000 us; bound its input before
    // the source uint32 conversion and signed int16 double-period storage.
    float period_steps=config->getCycleTime()/0.0002f;
    if(!(period_steps>=0.5f&&period_steps<80.5f)){trip();return;}
    servo=placed<DCServo>(std::unique_ptr<CurrentController>(actuator),std::unique_ptr<EncoderHandlerInterface>(motor),
        std::unique_ptr<EncoderHandlerInterface>(output),std::unique_ptr<KalmanFilter>(placed<CheckedObserver>(a,b,ai,poly)),
        std::unique_ptr<ControlConfigurationInterface>(config));
    // Original constructor leaves this high-frequency baseline unspecified.
    // The adapter initializes it to the same accepted motor frame as DCServo.
    servo->outputEncoderFilter.lastHighFrqInFixed=(int32_t)(frame->main_position*512);
    // Start in the same wrapped Q9 representation maintained by update().
    // An unwrapped initial value otherwise overflows on its next *512 at 8192.
    auto& output_filter=servo->outputEncoderFilter;
    int32_t turns=output_filter.outFixed/(output_filter.wrapAroundSize*output_filter.fixedPoint);
    output_filter.outFixed%=output_filter.wrapAroundSize*output_filter.fixedPoint;
    if(output_filter.outFixed<0){output_filter.outFixed+=output_filter.wrapAroundSize*output_filter.fixedPoint;--turns;}
    output_filter.outWrapAround=turns*output_filter.wrapAroundSize;
    const auto& g=p->initial_gains;
    healthy=qualify(g.position_speed,g.velocity_speed,g.filter_speed,g.inertia,
                    g.outer_speed,g.outer_velocity_gain,g.backlash_size);
    if(!healthy){trip();return;}
    servo->enableInternalFeedForward(p->flags&SP_INTERNAL_FEEDFORWARD);
    communication=placed<DCServoCommunicationHandler>(1,std::unique_ptr<DCServo>(servo));
}

extern "C" void sp_cpp_step(const sp_cpp_frame *frame)
{
    if(!healthy)return;
    if(!frame_ok(frame)||!filter_frame_ok(frame)){trip();return;}
    sp_cpp_step_started=micros();
    motor->value=frame->main_position;motor->raw=frame->motor_phase4096;output->value=frame->output_position;
    // Invoke the original createThread lambda, including loop accounting and
    // its execution-time failsafe. No control math runs inside an IRQ mask.
    servo->threads.value->run();
}
extern "C" void sp_cpp_capture_bank(void *,uint16_t ints[16],uint8_t chars[16],bool cycle)
{
    if(!healthy){std::memset(ints,0,32);std::memset(chars,0,16);return;}
    if(cycle)communication->onComCycleEvent();
    for(unsigned i=0;i<16;i++){ints[i]=(uint16_t)communication->intArray[i];chars[i]=(uint8_t)communication->charArray[i];}
}
extern "C" void sp_cpp_receive_bank(void *,const uint16_t ints[16],const uint8_t chars[16],uint16_t im,uint16_t cm)
{
    if(!healthy)return;
    for(unsigned i=0;i<16;i++){
        // Communication.cpp copies the previous Changed arrays at packet
        // start and sets newly written fields true. The source handler alone
        // consumes selected flags; unmasked fields are deliberately sticky.
        if((im>>i)&1){communication->intArray[i]=(int16_t)ints[i];communication->intArrayChanged[i]=true;}
        if((cm>>i)&1){communication->charArray[i]=(char)chars[i];communication->charArrayChanged[i]=true;}
    }
    auto& c=communication->charArray;auto& changed=communication->charArrayChanged;
    bool loads=communication->intArrayChanged[0]||communication->intArrayChanged[2];
    // Original gains change on disabled -> enabled only. Do not recalculate
    // a running controller merely because a bank contains new settings.
    if(loads&&!servo->isEnabled()){
        bool control=changed[3]||changed[4]||changed[5]||changed[10];
        bool backlash=changed[6]||changed[7]||changed[8];
        unsigned velocity=control?static_cast<uint8_t>(changed[4]||changed[5]?c[4]:c[3])*4u:servo->velControlSpeed;
        unsigned filter=control?static_cast<uint8_t>(changed[4]||changed[5]?c[5]:c[3])*32u:servo->filterSpeed;
        if(!qualify(control?static_cast<uint8_t>(c[3]):servo->controlSpeed,velocity,filter,
                    control?1.0f+static_cast<uint8_t>(c[10])/128.0f:servo->inertiaMarg,
                    backlash?static_cast<uint8_t>(c[6]):servo->backlashControlSpeed,
                    backlash?static_cast<uint8_t>(c[7]):servo->backlashControlSpeedVelGain,
                    backlash?static_cast<uint8_t>(c[8]):servo->backlashSize)){trip();return;}
    }
    if(loads)reference_version++;
    communication->onReceiveCompleteEvent();
}
extern "C" void sp_cpp_idle(void *){if(communication)communication->onComIdleEvent();}
extern "C" uint32_t sp_cpp_cycle_us(void){return servo?servo->cycleTime:0;}
extern "C" uint32_t sp_cpp_loop_count(void){return servo?servo->loopNr:0;}
extern "C" bool sp_cpp_healthy(void){return healthy;}
extern "C" uint32_t sp_cpp_reference_version(void){return reference_version;}
extern "C" void sp_cpp_unbind(void){healthy=false;reference_version=0;servo=nullptr;communication=nullptr;motor=output=nullptr;actuator=nullptr;}
extern "C" void sp_cpp_native_reference(float position,float velocity,int effort,unsigned mode,bool enabled)
{
    if(!healthy)return;
    if(!std::isfinite(position)||std::abs(position)>=4194303.0f||!std::isfinite(velocity)||
       std::abs(velocity)>velocity_bound||effort<-32768||effort>32767||mode>3){trip();return;}
    if(enabled&&!servo->isEnabled()&&!qualify(servo->controlSpeed,servo->velControlSpeed,servo->filterSpeed,
       servo->inertiaMarg,servo->backlashControlSpeed,servo->backlashControlSpeedVelGain,servo->backlashSize)){trip();return;}
    servo->onlyUseMainEncoder(false);servo->enable(enabled);
    if(enabled){servo->triggerReferenceTiming();servo->openLoopMode(mode==2,mode==2);servo->loadNewReference(position,velocity,effort);}
}
extern "C" void sp_cpp_native_state(float *position,float *velocity,int *pwm)
{
    *position=servo?servo->getPosition():0;*velocity=servo?servo->getVelocity():0;*pwm=servo?servo->getPwmControlSignal():0;
}
extern "C" void __cxa_pure_virtual(){__builtin_trap();}
void *operator new(std::size_t){__builtin_trap();}
void operator delete(void*) noexcept {__builtin_trap();}
namespace std {
void __throw_bad_alloc(){__builtin_trap();}
void __throw_length_error(const char*){__builtin_trap();}
void __throw_bad_array_new_length(){__builtin_trap();}
}
