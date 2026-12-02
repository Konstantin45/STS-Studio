#include "profile_validate.h"
#include "profile_store.h"
#include <math.h>

static bool finite_vector(const float *p,unsigned count)
{while(count--)if(!isfinite(*p++))return false;return true;}

bool sp_profile_validate(const struct sp_profile *p)
{
    if(!p||!finite_vector(p->plant.a,9)||!finite_vector(p->plant.b,3)||
       !isfinite(p->maximum_velocity)||!isfinite(p->stall_current)||!isfinite(p->back_emf)||
       !isfinite(p->output_scaling)||!isfinite(p->initial_gains.inertia)||
       p->alignment||p->reserved[0]||p->reserved[1]||p->reserved[2]||
       p->provenance.reserved[0]||p->provenance.reserved[1]||(p->flags&~3u))return false;
    /* Loaded setup uses AInvXK directly; only the original setup uses these matrices. */
    if(SP_BODY_BYTES==4844 &&
       (!finite_vector(p->plant.a_inverse,9)||!finite_vector(p->plant.poly_k,21)))return false;
    /* The board's physical PWM cap searches this table monotonically. */
    if(p->pwm[0])return false;
    for(unsigned i=1;i<256;i++)if(p->pwm[i]>1023||p->pwm[i]<p->pwm[i-1])return false;
    /* Calibration admission belongs to the host. Construction and execution
     * check the arithmetic actually used before enabling physical output. */
    return true;
}
