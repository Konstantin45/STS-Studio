/* Offline actual-store/header oracle; NOT a production numerical validator. */
#include "profile_store.c"
#include <assert.h>
#include <stdio.h>
static union { uint32_t align; uint8_t bytes[SP_SLOT_BYTES]; } memory;
static struct sp_store store;
static struct sp_profile expected;
static bool enter(void *ctx) {(void)ctx;return true;}
static bool erase(void *ctx) {(void)ctx;memset(memory.bytes,255,sizeof memory.bytes);return true;}
static bool fixture_program(void *ctx,unsigned offset,const void *data,unsigned count)
{(void)ctx;memcpy(memory.bytes+offset,data,count);return true;}
static void fixture_finish(void *ctx,const struct sp_profile *p) {(void)ctx;(void)p;}
static bool validate(const struct sp_profile *p) {return !memcmp(p,&expected,sizeof expected);}
int main(int argc,char **argv)
{
    assert(argc==3);
    FILE *file=fopen(argv[1],"rb");assert(file);
    assert(fread(&expected,1,sizeof expected,file)==sizeof expected);fclose(file);
    memset(memory.bytes,255,sizeof memory.bytes);
    const uint8_t uid[12]={0x56,0x4a,0x57,0x4c,0x30,0x34,0x31,0x07,0x48,0x4b,0x37,0x35};
    struct sp_store_io io={enter,enter,erase,fixture_program,fixture_finish,validate,0};
    sp_store_boot(&store,memory.bytes,uid,io);
    struct sp_store_request r={0};memcpy(r.uid,uid,12);memset(r.archive_receipt,0x11,16);
    r.generation=19;r.transaction=7;r.body_crc=sp_store_crc(&expected,sizeof expected);
    r.prior_record_crc=sp_store_crc(memory.bytes,sizeof memory.bytes);
    assert(sp_store_begin(&store,&r)==SP_OK);
    for(unsigned offset=0;offset<SP_BODY_BYTES;offset+=64){
        unsigned count=SP_BODY_BYTES-offset;if(count>64)count=64;
        assert(sp_store_chunk(&store,7,offset,(const uint8_t *)&expected+offset,count)==SP_OK);
    }
    assert(sp_store_verify(&store,7)==SP_OK);assert(sp_store_commit(&store,7)==SP_OK);
    file=fopen(argv[2],"wb");assert(file);
    assert(fwrite(memory.bytes,1,sizeof memory.bytes,file)==sizeof memory.bytes);fclose(file);
    printf("%zu %zu %zu %zu %zu %zu %zu\n",sizeof(struct header),offsetof(struct header,uid),
        offsetof(struct header,generation),offsetof(struct header,body_crc),
        offsetof(struct header,archive_receipt),offsetof(struct header,prior_valid),offsetof(struct header,header_crc));
    return 0;
}
