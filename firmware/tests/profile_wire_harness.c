#define main existing_store_test_main
#include "../../research/servoproject_runtime/test_profile_store.c"
#undef main
#include "../reference/profile_wire.h"
static void put16(uint8_t *p,unsigned x){p[0]=(uint8_t)x;p[1]=(uint8_t)(x>>8);}
static void put32(uint8_t *p,uint32_t x){put16(p,x);put16(p+2,x>>16);}
int main(void)
{
    memset(flash,255,sizeof flash);boot();
    memset(&a,0,sizeof a);a.provenance.method_revision=0x12345678;
    struct profile_wire wire={.store=&s};
    uint8_t command[74]={'S','P','1',PW_BEGIN},out[120];
    struct sp_store_request r=request(&a,1,99);
    memcpy(command+4,r.uid,12);memcpy(command+16,r.archive_receipt,16);
    put32(command+32,r.prior_generation);put32(command+36,r.prior_record_crc);
    put32(command+40,r.generation);put32(command+44,r.transaction);put32(command+48,r.body_crc);command[52]=0;
    unsigned initial_erases=erases;
    for(unsigned n=0;n<53;n++)assert(!profile_wire_write(&wire,command,n));
    assert(erases==initial_erases);
    assert(profile_wire_write(&wire,command,53));
    command[3]=PW_CHUNK;put32(command+4,99);
    for(unsigned off=0;off<SP_BODY_BYTES;off+=64){
        unsigned n=SP_BODY_BYTES-off;if(n>64)n=64;
        put16(command+8,off);memcpy(command+10,(const uint8_t *)&a+off,n);
        assert(profile_wire_write(&wire,command,n+10));
    }
    command[3]=PW_VERIFY;assert(profile_wire_write(&wire,command,8));
    command[3]=PW_COMMIT;assert(profile_wire_write(&wire,command,8));
    assert(view && !memcmp(view,&a,sizeof a));
    assert(profile_wire_read(&wire,PW_STATUS,out,56)==56);
    assert(!memcmp(out,"SP1\0",4) && out[54]==1 && out[55]==0);
    printf("status ");for(unsigned i=0;i<56;i++)printf("%02x",out[i]);puts("");
    command[3]=PW_WINDOW;put16(command+4,64);command[6]=64;
    assert(profile_wire_write(&wire,command,7));
    assert(profile_wire_read(&wire,PW_DATA,out,64)==64 && !memcmp(out,&a,64));
    put16(command+4,5119);assert(!profile_wire_write(&wire,command,7));
    assert(profile_wire_read(&wire,PW_DATA,out,63)==-1);
    puts("PASS real store via profile wire: bounded commands, full body, commit, readback");
}
