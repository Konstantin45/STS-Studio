/* Deterministic ARM-only hardware fixture. Not a board implementation. */
#include "cpp_core.h"
static uint32_t clock_us;
static int requested,limited,damping,brake,faults;
static uint32_t now(void *p){(void)p;return clock_us;}
static int drive(void *p,int u,bool d,bool b){
    (void)p;requested=u;damping=d;brake=b;
    limited=b?0:u < -1023?-1023:u>1023?1023:u;
    return limited;
}
static void fail(void *p){(void)p;++faults;}
void core_test_init_units(const struct sp_profile *p,const struct sp_cpp_frame *f,float units){
    clock_us=0;requested=limited=damping=brake=faults=0;
    sp_cpp_init(p,f,(struct sp_cpp_io){now,drive,fail,0,units});
}
void core_test_init(const struct sp_profile *p,const struct sp_cpp_frame *f){core_test_init_units(p,f,4096.0f);}
void core_test_step(uint32_t time,const struct sp_cpp_frame *f){clock_us=time;sp_cpp_step(f);}
void core_test_clock(uint32_t time){clock_us=time;}
void core_test_diagnostics(int32_t *out){
    out[0]=requested;out[1]=limited;out[2]=damping;out[3]=brake;out[4]=faults;
    out[5]=sp_cpp_loop_count();out[6]=sp_cpp_cycle_us();
}
