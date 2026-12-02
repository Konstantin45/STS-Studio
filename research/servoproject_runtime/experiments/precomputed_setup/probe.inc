/* Read-only ARM experiment probes, omitted from the size-measurement roots. */
#include "setup_values.h"
extern "C" void core_test_clock(uint32_t);
extern "C" void core_test_step(uint32_t,const sp_cpp_frame *);
extern "C" void sp_setup_replay(const float *p)
{
    core_test_clock(static_cast<uint32_t>(p[0]));
    servo->setControlSpeed(static_cast<uint8_t>(p[15]),static_cast<uint16_t>(p[16]),static_cast<uint16_t>(p[17]),p[18]);
    servo->setBacklashControlSpeed(static_cast<uint8_t>(p[19]),static_cast<uint8_t>(p[20]),static_cast<uint8_t>(p[21]));
    servo->enable(p[4]!=0);servo->openLoopMode(p[5]!=0,p[6]!=0);
    servo->onlyUseMainEncoder(p[7]!=0);servo->enableInternalFeedForward(p[8]!=0);
    if(p[13])servo->triggerReferenceTiming();
    if(p[9])servo->loadNewReference(p[10],p[11],static_cast<int16_t>(p[12]));
    sp_cpp_frame frame{p[1],p[2],static_cast<uint16_t>(p[3])};
    core_test_step(static_cast<uint32_t>(p[0]),&frame);
}
extern "C" void sp_setup_seed(const float *p)
{
    servo->Ivel=p[0];servo->vControlRef=p[1];servo->x[1]=p[2];servo->pwm=static_cast<int>(p[3]);
    actuator->ref=static_cast<int>(p[4]);actuator->lastULimited=false;servo->pendingIntegralCalc=p[5]!=0;
    for(unsigned i=0;i<3;i++)servo->kalmanFilter->xhat[i]=p[6+i];
}
extern "C" bool sp_setup_export(SetupValues *out)
{
    if(!healthy||!servo)return false;
    for(unsigned i=0;i<7;i++)out->l[i]=servo->L[i];
    for(unsigned i=0;i<3;i++)out->a_inverse_k[i]=servo->kalmanFilter->AInvXK[i];
    out->cycle_us=servo->cycleTime;out->complementary_a=servo->outputEncoderFilter.aFixed;
    return true;
}
extern "C" bool sp_setup_derive(const sp_gains *g,SetupValues *out)
{
    if(!healthy||!qualify(g->position_speed,g->velocity_speed,g->filter_speed,g->inertia,
        g->outer_speed,g->outer_velocity_gain,g->backlash_size))return false;
    return sp_setup_export(out);
}
extern "C" unsigned sp_setup_snapshot(uint32_t *out)
{
    unsigned n=0;
    auto i=[&](int32_t v){out[n++]=v;};
    auto f=[&](float v){std::memcpy(out+n++,&v,4);};
    i(healthy);i(reference_version);if(!servo)return n;
    i(servo->controlEnabled);i(servo->openLoopControlMode);i(servo->pwmOpenLoopMode);
    i(servo->onlyUseMainEncoderControl);i(servo->internalFeedForwardEnabled);
    i(servo->controlSpeed);i(servo->velControlSpeed);i(servo->filterSpeed);f(servo->inertiaMarg);
    i(servo->backlashControlSpeed);i(servo->backlashControlSpeedVelGain);i(servo->backlashSize);
    for(unsigned j=0;j<7;j++)f(servo->L[j]);
    for(unsigned j=0;j<3;j++){f(servo->x[j]);f(servo->kalmanFilter->xhat[j]);f(servo->kalmanFilter->AInvXK[j]);}
    i(servo->cycleTime);i(servo->loopTime);i(servo->loopNr);i(servo->forceDir);
    f(servo->rawMainPos);f(servo->rawOutputPos);f(servo->outputPosOffset);
    f(servo->initialOutputPosOffset);f(servo->posRefTimingOffset);f(servo->posDiff);
    f(servo->Ivel);f(servo->vControlRef);f(servo->backlashControlGain);
    i(servo->backlashControlGainDelayCounter);i(servo->pwm);i(servo->pendingIntegralCalc);
    i(servo->current);i(servo->pwmControlSignal);i(servo->kalmanControlSignal);
    auto& c=servo->controlSignalAveraging;auto& a=servo->currentAveraging;
    i(c.valueRead);i(c.sum);i(c.halfSampleSum);i(c.n);
    i(a.valueRead);i(a.sum);i(a.halfSampleSum);i(a.n);
    auto& filter=servo->outputEncoderFilter;
    i(filter.aFixed);i(filter.lastHighFrqInFixed);i(filter.outFixed);i(filter.outWrapAround);
    auto& r=servo->refInterpolator;
    for(unsigned j=0;j<3;j++){f(r.pos[j]);f(r.vel[j]);i(r.feed[j]);}
    f(r.interPos);f(r.interVel);i(r.interFeed);i(r.lastUpdateTimingTimestamp);i(r.lastGetTimestamp);
    i(r.timingInvalid);i(r.refInvalid);i(r.loadTimeInterval);i(r.getTimeInterval);i(r.midPointTimeOffset);
    f(r.invertedLoadInterval);f(r.dtDiv2);f(r.invertedGetInterval);f(r.getTStepSize);
    i(actuator->pwmOverride);i(actuator->brake);i(actuator->ref);i(actuator->y);i(actuator->filteredY);
    i(actuator->filteredPwm);i(actuator->u);i(actuator->limitedU);i(actuator->lastULimited);f(actuator->vel);
    auto config=static_cast<DefaultControlConfiguration*>(servo->controlConfig.get());
    i(config->fricCompDir);f(config->maxVel);f(config->b1Inv);
    if(communication){
        for(unsigned j=0;j<16;j++){
            i(communication->intArray[j]);i(communication->charArray[j]);
            i(communication->intArrayChanged[j]);i(communication->charArrayChanged[j]);
        }
        i(communication->intArrayIndex0Upscaler.value);
    }
    return n;
}
