#include "profile_validate.h"
#include "profile_store.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(int argc,char **argv)
{
    struct sp_profile p,valid;
    assert(argc==2);FILE *f=fopen(argv[1],"rb");assert(f);
    assert(fread(&valid,1,sizeof valid,f)==sizeof valid);fclose(f);
    assert(sp_profile_validate(&valid));
    for(unsigned i=0;i<30;i++)for(unsigned v=0;v<2;v++){
        p=valid;
        if(i<9)p.plant.a_inverse[i]=v?INFINITY:NAN;
        else p.plant.poly_k[i-9]=v?INFINITY:NAN;
        assert(sp_profile_validate(&p)==(SP_BODY_BYTES==4892));
    }
    for(unsigned i=0;i<12;i++){
        p=valid;
        if(i<9)p.plant.a[i]=NAN;
        else p.plant.b[i-9]=NAN;
        assert(!sp_profile_validate(&p));
    }
    /* Storage shape is separate from host admission and actual core enable. */
    p=valid;p.stall_current=0;assert(sp_profile_validate(&p));
    p=valid;p.maximum_velocity=20000;assert(sp_profile_validate(&p));
    p=valid;p.back_emf=-1;p.maximum_velocity=1;assert(sp_profile_validate(&p));
    p=valid;p.stall_current=5000;assert(sp_profile_validate(&p));
    p=valid;p.back_emf=10000;assert(sp_profile_validate(&p));
    p=valid;p.plant.a[1]=0;assert(sp_profile_validate(&p));
    p=valid;p.plant.a[4]=1.1f;assert(sp_profile_validate(&p));
    p=valid;p.plant.b[1]=0;assert(sp_profile_validate(&p));
    p=valid;p.plant.poly_k[0]=1e30f;assert(sp_profile_validate(&p));
    p=valid;p.initial_gains.inertia=NAN;assert(!sp_profile_validate(&p));
    p=valid;p.initial_gains.velocity_speed=0;assert(sp_profile_validate(&p));
    p=valid;p.output_scaling=100;assert(sp_profile_validate(&p));
    p=valid;p.pwm[255]=1025;assert(sp_profile_validate(&p));
    p=valid;for(unsigned i=1;i<256;i++)p.pwm[i]=65535;assert(sp_profile_validate(&p));
    p=valid;p.pwm[8]=1024;assert(!sp_profile_validate(&p));
    p=valid;p.pwm[0]=100;assert(!sp_profile_validate(&p));
    p=valid;p.pwm[8]=0;assert(!sp_profile_validate(&p));
    p=valid;p.reserved[2]=1;assert(!sp_profile_validate(&p));
    p=valid;p.flags=8;assert(!sp_profile_validate(&p));
    puts("PASS finite profile shape, physical PWM table and reserved-field checks; numerical admission deferred to host/core");
}
