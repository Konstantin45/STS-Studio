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
    uint8_t command[70]={'S','P','2',PW_BEGIN},out[120];
    struct sp_store_request r=request(&a,1);
    memcpy(command+4,r.uid,12);put32(command+16,r.generation);put32(command+20,r.body_crc);
    unsigned initial_erases=erases;
    for(unsigned n=0;n<24;n++)assert(!profile_wire_write(&wire,command,n));
    assert(erases==initial_erases);
    assert(profile_wire_write(&wire,command,24));
    assert(!profile_wire_write(&wire,command,24)); /* Never replays BEGIN. */
    command[3]=PW_CHUNK;
    for(unsigned off=0;off<SP_BODY_BYTES;off+=64){
        unsigned n=SP_BODY_BYTES-off;if(n>64)n=64;
        put16(command+4,off);memcpy(command+6,(const uint8_t *)&a+off,n);
        assert(profile_wire_write(&wire,command,n+6));
    }
    command[3]=3;assert(!profile_wire_write(&wire,command,4)); /* No VERIFY opcode. */
    command[3]=PW_COMMIT;assert(profile_wire_write(&wire,command,4));
    assert(view && !memcmp(view,&a,sizeof a));
    assert(profile_wire_read(&wire,PW_STATUS,out,32)==32);
    assert(!memcmp(out,"SP2\0",4) && out[26]==1 && out[27]==0);
    printf("status ");for(unsigned i=0;i<32;i++)printf("%02x",out[i]);puts("");
    command[3]=PW_WINDOW;put16(command+4,SP_HEADER_BYTES);command[6]=64;
    assert(profile_wire_write(&wire,command,7));
    assert(profile_wire_read(&wire,PW_DATA,out,64)==64 && !memcmp(out,&a,64));
    put16(command+4,5119);assert(!profile_wire_write(&wire,command,7));
    assert(profile_wire_read(&wire,PW_DATA,out,63)==-1);
    puts("PASS real store via profile wire: bounded commands, full body, commit, readback");
}
