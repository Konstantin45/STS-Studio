#include "settings_store.h"
#include <string.h>

enum { NS_VALID=0x6e53,NS_FORMAT=1 };
static uint16_t get16(const uint8_t *p){return p[0]|(uint16_t)p[1]<<8;}
static uint32_t get32(const uint8_t *p){return get16(p)|(uint32_t)get16(p+2)<<16;}
static void put16(uint8_t *p,uint16_t n){p[0]=(uint8_t)n;p[1]=(uint8_t)(n>>8);}
static void put32(uint8_t *p,uint32_t n){put16(p,(uint16_t)n);put16(p+2,(uint16_t)(n>>16));}
static uint32_t crc(const uint8_t *p,unsigned count)
{
    uint32_t c=~0u;
    while(count--){c^=*p++;for(unsigned n=0;n<8;n++)c=(c>>1)^((0u-(c&1))&0xedb88320u);}
    return ~c;
}
static bool valid(const struct ns_store *s,const uint8_t *r)
{
    return get16(r)==NS_VALID && get16(r+2)==NS_FORMAT && get32(r+4) &&
        r[57]==255 && r[58]==255 && r[59]==255 && get32(r+60)==crc(r+2,58) &&
        s->io.validate(r+8);
}
static void scan(struct ns_store *s)
{
    s->valid=false;s->generation=0;s->active=0;s->next=0;
    for(unsigned i=0;i<NS_RECORDS;i++){
        const uint8_t *r=s->page+i*NS_RECORD_BYTES;
        for(unsigned n=0;n<NS_RECORD_BYTES;n++)if(r[n]!=255){s->next=(uint8_t)(i+1);break;}
        /* Physical append order, not numeric max generation, handles wrap. */
        if(valid(s,r)){s->valid=true;s->active=(uint8_t)i;s->generation=get32(r+4);}
    }
}
void ns_store_boot(struct ns_store *s,const uint8_t page[1024],struct ns_store_io io)
{
    memset(s,0,sizeof *s);s->page=page;s->io=io;scan(s);
    s->io.finish(s->io.context,s->valid);
}
bool ns_store_read(const struct ns_store *s,uint8_t primary[49])
{
    if(!s->valid || s->busy)return false;
    memcpy(primary,s->page+s->active*NS_RECORD_BYTES+8,NS_PAYLOAD_BYTES);return true;
}
uint32_t ns_store_generation(const struct ns_store *s){return s->valid?s->generation:0;}
static bool done(struct ns_store *s,const uint8_t *wanted,uint32_t generation)
{
    scan(s);
    bool success=s->valid && s->generation==generation &&
        !memcmp(s->page+s->active*NS_RECORD_BYTES+8,wanted,NS_PAYLOAD_BYTES);
    s->io.finish(s->io.context,s->valid);s->busy=false;return success;
}
static bool program(struct ns_store *s,unsigned offset,const void *p,unsigned n)
{return s->io.quiescent(s->io.context)&&s->io.program(s->io.context,offset,p,n);}
bool ns_store_write(struct ns_store *s,const uint8_t primary[49])
{
    if(s->busy || !s->io.validate(primary) || !s->io.enter(s->io.context))return false;
    s->busy=true;
    if(s->valid && !memcmp(s->page+s->active*NS_RECORD_BYTES+8,primary,NS_PAYLOAD_BYTES)){
        s->io.finish(s->io.context,true);s->busy=false;return true;
    }
    uint32_t generation=s->generation+1u;if(!generation)generation=1;
    uint8_t record[NS_RECORD_BYTES];memset(record,255,sizeof record);
    put16(record+2,NS_FORMAT);put32(record+4,generation);memcpy(record+8,primary,NS_PAYLOAD_BYTES);
    put32(record+60,crc(record+2,58));
    unsigned offset=s->next*NS_RECORD_BYTES;
    if(s->next==NS_RECORDS){
        if(!s->io.quiescent(s->io.context)||!s->io.erase(s->io.context))return done(s,primary,generation);
        offset=0;
        for(unsigned i=0;i<NS_PAGE_BYTES;i++)if(s->page[i]!=255)return done(s,primary,generation);
    }
    if(!program(s,offset+2,record+2,NS_RECORD_BYTES-2)||
        memcmp(s->page+offset+2,record+2,NS_RECORD_BYTES-2))return done(s,primary,generation);
    put16(record,NS_VALID);
    /* A lost completion after the final halfword is resolved by exact readback.
     * A partially written append never supersedes the previous valid record. */
    (void)program(s,offset,record,2);
    return done(s,primary,generation);
}
