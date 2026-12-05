#ifndef NATIVE_TRAJECTORY_H
#define NATIVE_TRAJECTORY_H
#include <stdbool.h>
#include <math.h>
#ifndef NATIVE_SQRT
#define NATIVE_SQRT sqrtf
#endif

/* Matched position/velocity knots for the original ReferenceInterpolator. */
static void native_plan(float *position,float *velocity,float goal,float speed,
                        float acceleration,bool positioning)
{
    const float dt=0.018f;
    float old=*velocity,desired=speed,delta=acceleration*dt;
    bool terminal=false;
    if(positioning){
        float remaining=goal-*position;
        bool negative=remaining<0;
        float q=fabsf(remaining)/dt-(negative ? -old:old)*0.5f;
        float steps=0,bound=q;
        if(delta){
            if(q<0)bound=0;
            else{
                /* Native-count admission bounds this conversion below 2^32. */
                steps=(unsigned)((NATIVE_SQRT(1+8*q/delta)-1)*0.5f);
                bound=q/(steps+1)+delta*steps*0.5f;
            }
        }
        desired=fmaxf(-fabsf(speed),fminf(fabsf(speed),bound));
        if(negative)desired=-desired;
        terminal=bound==q;
    }
    float next=delta ? fmaxf(old-delta,fminf(old+delta,desired)):desired;
    *position+=(old+next)*(dt*0.5f);
    /* The exact final pair can round its position before its tiny velocity. */
    if(positioning && terminal && next==desired && *position==goal)next=0;
    *velocity=next;
}
#endif
