#include "../reference/profile_wire.h"
#define main existing_store_test_main
#include "../../research/servoproject_runtime/test_profile_store.c"
#undef main
int main(void)
{
    make_slot();struct profile_wire wire={.store=&s};
    uint8_t command[24]={'S','P','4',PW_WINDOW},out[120];
    assert(profile_wire_read(&wire,PW_STATUS,out,32)==32);
    assert(!memcmp(out,"SP4\0",4)&&out[26]==1&&out[27]==0);
    printf("status ");for(unsigned i=0;i<32;i++)printf("%02x",out[i]);puts("");
    put16(command+4,SP_HEADER_BYTES);command[6]=64;
    for(unsigned n=0;n<7;n++)assert(!profile_wire_write(&wire,command,n));
    assert(profile_wire_write(&wire,command,7));
    assert(profile_wire_read(&wire,PW_DATA,out,64)==64&&!memcmp(out,slot+SP_HEADER_BYTES,64));
    assert(profile_wire_read(&wire,PW_DATA,out,63)==-1);
    assert(profile_wire_read(&wire,PW_STATUS,out,31)==-1);
    for(unsigned op=0;op<6;op++){
        command[3]=(uint8_t)op;
        for(unsigned n=0;n<=sizeof command;n++)assert(!profile_wire_write(&wire,command,n));
    }
    assert(!memcmp(slot,baseline,sizeof baseline));
    command[3]=PW_WINDOW;put16(command+4,SP_SLOT_BYTES-1);command[6]=2;
    assert(!profile_wire_write(&wire,command,7));
    command[6]=1;assert(profile_wire_write(&wire,command,7));
    assert(profile_wire_read(&wire,PW_DATA,out,1)==1&&out[0]==0x5a);
    command[6]=0;assert(!profile_wire_write(&wire,command,7));
    command[6]=121;assert(!profile_wire_write(&wire,command,7));
    command[3]=PW_FLASH_WINDOW;put16(command+4,SP_FLASH_BYTES-1);command[6]=1;
    flash[SP_FLASH_BYTES-1]=0x69;assert(profile_wire_write(&wire,command,7));
    assert(profile_wire_read(&wire,PW_DATA,out,1)==1&&out[0]==0x69);
    put16(command+4,SP_FLASH_BYTES);assert(!profile_wire_write(&wire,command,7));
    put16(command+4,0);assert(profile_wire_write(&wire,command,7));
    assert(profile_wire_read(&wire,PW_DATA,out,1)==1&&out[0]==flash[0]);
    command[2]='2';assert(!profile_wire_write(&wire,command,7));
    assert(!memcmp(slot,baseline,sizeof baseline));
    puts("PASS SP4 wire: read-only slot/application/boot windows, malformed commands and removed writes rejected");
}
