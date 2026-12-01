#include "profile_validate.h"
#include "profile_store.h"
#include <float.h>
#include <limits.h>
#include <math.h>

static bool finite_vector(const float *p,unsigned count)
{while(count--)if(!isfinite(*p++))return false;return true;}
static uint32_t magnitude(int32_t value)
{return value<0?0u-(uint32_t)value:(uint32_t)value;}

bool sp_profile_validate(const struct sp_profile *p)
{
    if(!p||!finite_vector(p->plant.a,9)||!finite_vector(p->plant.b,3)||
       !finite_vector(p->plant.a_inverse,9)||!finite_vector(p->plant.poly_k,21)||
       !isfinite(p->maximum_velocity)||!isfinite(p->stall_current)||!isfinite(p->back_emf)||
       !isfinite(p->output_scaling)||!isfinite(p->initial_gains.inertia)||
       p->alignment||p->reserved[0]||p->reserved[1]||p->reserved[2]||
       p->provenance.reserved[0]||p->provenance.reserved[1]||(p->flags&~3u))return false;
    float dt=p->plant.a[1],a=p->plant.a[4],b=p->plant.b[1];
    if(!(dt>0&&a>0&&a<=1&&b>0&&p->maximum_velocity>0&&p->output_scaling!=0&&
         p->initial_gains.inertia>=1&&p->initial_gains.velocity_speed&&p->initial_gains.filter_speed))return false;
    /* Original interpolation stores twice the rounded loop period in int16. */
    float damping=(1-a)/dt;
    float period=damping<=0.01f?dt:-logf(a)/damping;
    float micros=roundf(period/0.0002f)*200.0f;
    if(!isfinite(micros)||micros<200||micros>16000||!isfinite(1.0f/b))return false;
    /* Output correction is multiplied by16, then ComplementaryFilter by512. */
    if(fabsf(p->output_scaling)>((float)INT32_MAX/(589824.0f*512.0f)))return false;
    uint32_t force=0,friction=0;
    for(unsigned i=0;i<512;i++){
        uint32_t f=magnitude(p->force[i]),r=magnitude(p->friction[i]);
        if(f>force)force=f;
        if(r>friction)friction=r;
    }
    if(p->pwm[0])return false;
    for(unsigned i=1;i<256;i++)if(p->pwm[i]>1023||p->pwm[i]<p->pwm[i-1])return false;
    float stall=p->stall_current*512.0f,emf=p->back_emf*262144.0f;
    if(!(stall>=1&&stall<2147483648.0f&&emf>-2147483648.0f&&emf<2147483648.0f))return false;
    int32_t stall_fixed=(int32_t)stall,emf_fixed=(int32_t)emf;
    float emf_span=fabsf((float)emf_fixed)*p->maximum_velocity/512.0f;
    if(!isfinite(emf_span)||emf_span>=2147483648.0f)return false;
    uint32_t bound=(uint32_t)ceilf(emf_span);
    if(bound>=(uint32_t)stall_fixed||(uint32_t)stall_fixed+bound>(uint32_t)INT32_MAX/1023u)return false;
    uint32_t minimum=(uint32_t)stall_fixed-bound;
    uint32_t reference=65536u+force+friction+((p->flags&SP_INTERNAL_FEEDFORWARD)?32768u:0u);
    if(262144u/minimum>(uint32_t)INT32_MAX/reference)return false;
    /* Finite input alone does not prevent overflow in the original K polynomial.
     * Bound its six powers over the entire uint16 filter-setting domain. */
    float bounds[3];
    for(unsigned row=0;row<3;row++){
        float bound=0;
        for(unsigned col=0;col<7;col++){bound=bound*65535.0f+fabsf(p->plant.poly_k[row*7+col]);if(!isfinite(bound))return false;}
        bounds[row]=bound;
    }
    for(unsigned row=0;row<3;row++){
        float sum=0;
        for(unsigned col=0;col<3;col++)sum+=bounds[col]*fabsf(p->plant.a_inverse[row*3+col]);
        if(!isfinite(sum))return false;
    }
    return true;
}
