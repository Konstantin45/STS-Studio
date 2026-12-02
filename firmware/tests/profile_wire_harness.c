#include "../reference/profile_wire.h"
#define main existing_store_test_main
#include "../../research/servoproject_runtime/test_profile_store.c"
#undef main
static unsigned releases,writes,erases,finishes;
void profile_write_finish(void){++finishes;}
void profile_write_begin(void){++releases;}
void profile_flash(unsigned offset,const uint8_t *data,unsigned bytes)
{
    assert(releases && offset<=SP_SLOT_BYTES && bytes<=SP_SLOT_BYTES-offset);
    if(data){assert(!(offset&1u) && !(bytes&1u));memcpy(slot+offset,data,bytes);++writes;}
    else {assert(!offset && bytes==SP_SLOT_BYTES);memset(slot,255,bytes);++erases;}
}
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
        if(op>=PW_BEGIN && op<=PW_FINISH)continue;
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
    uint8_t write[70]={'S','P','4',PW_BEGIN};
    assert(!profile_wire_write(&wire,write,5));assert(!erases);
    assert(profile_wire_write(&wire,write,4));assert(erases==1 && !s.valid);
    write[3]=PW_BLOCK;
    for(unsigned offset=0;offset<SP_MARKER_OFFSET;offset+=SP_CHUNK_BYTES){
        unsigned count=SP_MARKER_OFFSET-offset;
        if(count>SP_CHUNK_BYTES)count=SP_CHUNK_BYTES;
        put16(write+4,(uint16_t)offset);memcpy(write+6,baseline+offset,count);
        assert(profile_wire_write(&wire,write,count+6));
        assert(!s.valid && get16(slot+SP_MARKER_OFFSET)==65535);
    }
    assert(writes==80 && !memcmp(slot,baseline,SP_MARKER_OFFSET));
    unsigned before=releases;
    put16(write+4,1);assert(!profile_wire_write(&wire,write,8));
    put16(write+4,SP_MARKER_OFFSET-2);assert(!profile_wire_write(&wire,write,10));
    put16(write+4,0);assert(!profile_wire_write(&wire,write,7));
    assert(!profile_wire_write(&wire,write,6));assert(releases==before);
    write[3]=PW_FINISH;assert(profile_wire_write(&wire,write,4));
    assert(finishes==1 && writes==81 && !s.valid && !memcmp(slot,baseline,SP_SLOT_BYTES));
    sp_store_boot(&s,slot,uid);assert(s.valid);
    puts("PASS SP4 direct write: fixed erase, 80 bounded blocks, last marker, unchanged coldboot load; no save readback/CRC");
}
