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
}

sp_cpp_io sp_cpp_board;
uint32_t sp_cpp_step_started;
static DCServo *servo;
static DCServoCommunicationHandler *communication;
static EncoderHandlerInterface *motor,*output;
static CurrentControlModel *actuator;

template<class T,int Tag=0,class... A> static T* placed(A&&... a){
    alignas(T) static unsigned char storage[sizeof(T)];
    return new(storage) T(std::forward<A>(a)...);
}

extern "C" void sp_cpp_init(const sp_profile *p,const sp_cpp_frame *frame,sp_cpp_io io)
{
    sp_cpp_board=io;
    Eigen::Matrix3f a,ai;Eigen::Vector3f b;Eigen::Matrix<float,3,7> poly;
    for(int i=0;i<3;i++){
        b[i]=p->plant.b[i];
        for(int j=0;j<3;j++){a(i,j)=p->plant.a[i*3+j];ai(i,j)=p->plant.a_inverse[i*3+j];}
        for(int j=0;j<7;j++)poly(i,j)=p->plant.poly_k[i*7+j];
    }
    motor=placed<EncoderHandlerInterface,0>();output=placed<EncoderHandlerInterface,1>();
    motor->value=frame->main_position;motor->raw=frame->motor_phase4096;output->value=frame->output_position;
    auto bridge=placed<PwmHandler>();
    actuator=placed<CurrentControlModel>(p->stall_current,p->back_emf,std::unique_ptr<PwmHandler>(bridge));
    const auto& force=*reinterpret_cast<const std::array<int16_t,512>*>(p->force);
    const auto& friction=*reinterpret_cast<const std::array<int16_t,512>*>(p->friction);
    auto config=std::unique_ptr<ControlConfigurationInterface>(placed<DefaultControlConfiguration>(a,b,p->maximum_velocity,0.0f,force,friction,motor));
    servo=placed<DCServo>(std::unique_ptr<CurrentController>(actuator),std::unique_ptr<EncoderHandlerInterface>(motor),
        std::unique_ptr<EncoderHandlerInterface>(output),std::unique_ptr<KalmanFilter>(placed<KalmanFilter>(a,b,ai,poly)),std::move(config));
    // Original constructor leaves this high-frequency baseline unspecified.
    // The adapter initializes it to the same accepted motor frame as DCServo.
    servo->outputEncoderFilter.lastHighFrqInFixed=(int32_t)(frame->main_position*512);
    const auto& g=p->initial_gains;
    servo->setControlSpeed(g.position_speed,g.velocity_speed,g.filter_speed,g.inertia);
    servo->setBacklashControlSpeed(g.outer_speed,g.outer_velocity_gain,g.backlash_size);
    servo->enableInternalFeedForward(p->flags&SP_INTERNAL_FEEDFORWARD);
    communication=placed<DCServoCommunicationHandler>(1,std::unique_ptr<DCServo>(servo));
}

extern "C" void sp_cpp_step(const sp_cpp_frame *frame)
{
    sp_cpp_step_started=micros();
    motor->value=frame->main_position;motor->raw=frame->motor_phase4096;output->value=frame->output_position;
    // Invoke the original createThread lambda, including loop accounting and
    // its execution-time failsafe. No control math runs inside an IRQ mask.
    servo->threads.value->run();
}
extern "C" void sp_cpp_capture_bank(void *,uint16_t ints[16],uint8_t chars[16],bool cycle)
{
    if(cycle)communication->onComCycleEvent();
    for(unsigned i=0;i<16;i++){ints[i]=(uint16_t)communication->intArray[i];chars[i]=(uint8_t)communication->charArray[i];}
}
extern "C" void sp_cpp_receive_bank(void *,const uint16_t ints[16],const uint8_t chars[16],uint16_t im,uint16_t cm)
{
    for(unsigned i=0;i<16;i++){
        // Communication.cpp copies the previous Changed arrays at packet
        // start and sets newly written fields true. The source handler alone
        // consumes selected flags; unmasked fields are deliberately sticky.
        if((im>>i)&1){communication->intArray[i]=(int16_t)ints[i];communication->intArrayChanged[i]=true;}
        if((cm>>i)&1){communication->charArray[i]=(char)chars[i];communication->charArrayChanged[i]=true;}
    }
    communication->onReceiveCompleteEvent();
}
extern "C" void sp_cpp_idle(void *){communication->onComIdleEvent();}
extern "C" uint32_t sp_cpp_cycle_us(void){return servo->cycleTime;}
extern "C" uint32_t sp_cpp_loop_count(void){return servo->loopNr;}
extern "C" void __cxa_pure_virtual(){__builtin_trap();}
void *operator new(std::size_t){__builtin_trap();}
void operator delete(void*) noexcept {__builtin_trap();}
namespace std {
void __throw_bad_alloc(){__builtin_trap();}
void __throw_length_error(const char*){__builtin_trap();}
void __throw_bad_array_new_length(){__builtin_trap();}
}

#ifdef SP_NATIVE_PROTOCOL
#include "cpp_native.inc"
#endif
