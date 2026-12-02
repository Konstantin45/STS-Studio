/* Offline SP4 formatting/read-only-store oracle; no device or numerical admission. */
#include "profile_store.c"
#include <assert.h>
#include <stdio.h>
static union { uint32_t align; uint8_t bytes[SP_SLOT_BYTES]; } memory;
static struct sp_profile expected;
static uint8_t native[SP_NATIVE_BYTES];
static const uint8_t uid[12]={0x56,0x4a,0x57,0x4c,0x30,0x34,0x31,0x07,0x48,0x4b,0x37,0x35};

static void load(const char *path,void *out,unsigned count)
{
    FILE *file=fopen(path,"rb");assert(file);
    assert(fread(out,1,count,file)==count && fgetc(file)==EOF);fclose(file);
}
static bool accepted(void)
{
    struct sp_store s;sp_store_boot(&s,memory.bytes,uid);return s.valid;
}
int main(int argc,char **argv)
{
    assert(argc==4);
    load(argv[1],&expected,sizeof expected);load(argv[2],native,sizeof native);
    uint8_t *raw=memory.bytes;memset(raw,255,sizeof memory.bytes);
    memcpy(raw,"SP4\0",4);put32(raw+4,19);put16(raw+8,sizeof expected);
    put16(raw+10,sizeof native);put32(raw+12,0);
    memcpy(raw+SP_HEADER_BYTES,&expected,sizeof expected);
    memcpy(raw+SP_NATIVE_OFFSET,native,sizeof native);
    memset(raw+SP_NATIVE_OFFSET+sizeof native,0,SP_CRC_OFFSET-SP_NATIVE_OFFSET-sizeof native);
    put32(raw+SP_CRC_OFFSET,sp_store_crc(raw,SP_CRC_OFFSET));
    put16(raw+5116,0);put16(raw+SP_MARKER_OFFSET,SP_MARKER);
    struct sp_store s;struct sp_store_status status;
    sp_store_boot(&s,raw,uid);sp_store_status(&s,&status);
    assert(s.valid && sp_store_generation(&s)==19 && status.valid && !status.updating);
    assert(status.body_crc==sp_store_crc(&expected,sizeof expected));
    assert(!memcmp(status.uid,uid,12));
    assert(!memcmp(sp_store_active(&s),&expected,sizeof expected));
    assert(!memcmp(sp_store_native(&s),native,sizeof native));
    FILE *file=fopen(argv[3],"wb");assert(file);
    assert(fwrite(raw,1,sizeof memory.bytes,file)==sizeof memory.bytes);fclose(file);
    const unsigned offsets[]={0,4,8,10,12,SP_HEADER_BYTES,SP_NATIVE_OFFSET,5116,SP_MARKER_OFFSET};
    for(unsigned i=0;i<sizeof offsets/sizeof offsets[0];i++){
        unsigned at=offsets[i];uint32_t crc=get32(raw+SP_CRC_OFFSET);uint8_t old=raw[at];
        raw[at]=at==4?0:(uint8_t)(old^1);
        if(at<SP_HEADER_BYTES)put32(raw+SP_CRC_OFFSET,sp_store_crc(raw,SP_CRC_OFFSET));
        assert(!accepted());raw[at]=old;put32(raw+SP_CRC_OFFSET,crc);
    }
    assert(accepted());
    printf("%u %u %u %u %u %u\n",SP_HEADER_BYTES,SP_BODY_BYTES,SP_NATIVE_OFFSET,
        SP_NATIVE_BYTES,SP_CRC_OFFSET,SP_MARKER_OFFSET);
    return 0;
}
