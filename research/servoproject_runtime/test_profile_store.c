/* Read-only SP4 boot integrity. Numerical control validation is separate. */
#include "profile_store.h"
#include "byte_io.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
static union { uint32_t align; uint8_t bytes[SP_FLASH_BYTES]; } memory;
#define flash memory.bytes
#define slot (flash+SP_SLOT_OFFSET)
static uint8_t baseline[SP_SLOT_BYTES];
static const uint8_t uid[12]={'o','f','f','l','i','n','e',1,2,3,4,5};
static struct sp_store s;
static void boot(void){sp_store_boot(&s,slot,uid);}
static void make_slot(void)
{
    memset(flash,255,sizeof flash);memcpy(slot,"SP4\0",4);put32(slot+4,1);
    put16(slot+8,SP_BODY_BYTES);put16(slot+10,SP_NATIVE_BYTES);put32(slot+12,0);
    for(unsigned i=0;i<SP_BODY_BYTES;i++)slot[SP_HEADER_BYTES+i]=(uint8_t)(i*149+13);
    for(unsigned i=0;i<SP_NATIVE_BYTES;i++)slot[SP_NATIVE_OFFSET+i]=(uint8_t)(i*53+11);
    memset(slot+SP_NATIVE_OFFSET+SP_NATIVE_BYTES,0,64-SP_NATIVE_BYTES);
    put32(slot+SP_CRC_OFFSET,sp_store_crc(slot,SP_CRC_OFFSET));
    put16(slot+5116,0);put16(slot+SP_MARKER_OFFSET,SP_MARKER);
    memcpy(baseline,slot,sizeof baseline);boot();
}
int main(void)
{
    assert(sp_store_crc("123456789",9)==0xcbf43926);
    memset(flash,255,sizeof flash);boot();assert(!sp_store_active(&s)&&!sp_store_native(&s));
    make_slot();assert(s.valid&&sp_store_generation(&s)==1);
    assert((const uint8_t *)sp_store_active(&s)==slot+SP_HEADER_BYTES);
    assert(sp_store_native(&s)==slot+SP_NATIVE_OFFSET);
    struct sp_store_status status;sp_store_status(&s,&status);
    assert(status.valid&&!status.updating&&!status.received&&status.generation==1);
    assert(!memcmp(status.uid,uid,12));
    assert(status.body_crc==sp_store_crc(slot+SP_HEADER_BYTES,SP_BODY_BYTES));
    uint8_t out[SP_SLOT_BYTES];
    assert(sp_store_read(&s,0,out,sizeof out)==sizeof out&&!memcmp(out,slot,sizeof out));
    assert(sp_store_read(&s,SP_SLOT_BYTES,out,1)==-1);
    assert(sp_store_read(&s,UINT_MAX,out,2)==-1);
    assert(sp_store_read(&s,0,out,UINT_MAX)==-1);
    flash[0]=0x39;flash[SP_FLASH_BYTES-1]=0x95;
    assert(sp_store_read_flash(&s,0,out,1)==1&&out[0]==0x39);
    assert(sp_store_read_flash(&s,SP_FLASH_BYTES-1,out,1)==1&&out[0]==0x95);
    assert(sp_store_read_flash(&s,SP_FLASH_BYTES,out,1)==-1);
    assert(sp_store_read_flash(&s,UINT_MAX,out,1)==-1);
    assert(sp_store_read_flash(&s,0,out,UINT_MAX)==-1);
    for(unsigned i=0;i<SP_SLOT_BYTES;i++){
        memcpy(slot,baseline,sizeof baseline);slot[i]^=1;boot();
        assert(!s.valid&&!sp_store_active(&s)&&!sp_store_native(&s));
        sp_store_status(&s,&status);assert(!status.generation&&!status.body_crc);
    }
    /* Interrupted bulk programming cannot publish a record before its final marker. */
    for(unsigned n=0;n<=SP_MARKER_OFFSET;n+=2){
        memset(slot,255,SP_SLOT_BYTES);memcpy(slot,baseline,n);boot();assert(!s.valid);
    }
    memcpy(slot,baseline,sizeof baseline);boot();assert(s.valid);
    puts("SP4: 5120 corruptions and 2560 partial writes rejected; model/native CRC, marker-last and bounded Flash reads passed");
    return 0;
}
