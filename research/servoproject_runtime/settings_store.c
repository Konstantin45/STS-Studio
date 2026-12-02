#include "settings_store.h"
#include "byte_io.h"
#include <string.h>

enum { NS_VALID=0x6e53,NS_FORMAT=2 };
static bool valid(const struct ns_store *s)
{
    const uint8_t *r=s->page;
    return get16(r)==NS_VALID&&get16(r+2)==NS_FORMAT&&get16(r+4)==49&&!get16(r+6)&&
           r[57]==255&&r[58]==255&&r[59]==255&&get32(r+60)==bytes_crc32(r+2,58);
}
void ns_store_boot(struct ns_store *s,const uint8_t page[1024],struct ns_store_io io)
{
    memset(s,0,sizeof *s);s->page=page;s->io=io;s->valid=valid(s);
    s->io.finish(s->io.context,s->valid);
}
bool ns_store_read(const struct ns_store *s,uint8_t primary[49])
{
    if(!s->valid||s->busy)return false;
    memcpy(primary,s->page+8,NS_PAYLOAD_BYTES);return true;
}
static bool finish(struct ns_store *s,const uint8_t *wanted)
{
    s->valid=valid(s);
    bool success=s->valid&&!memcmp(s->page+8,wanted,NS_PAYLOAD_BYTES);
    s->io.finish(s->io.context,s->valid);s->busy=false;return success;
}
static bool program(struct ns_store *s,unsigned offset,const void *p,unsigned n)
{return s->io.quiescent(s->io.context)&&s->io.program(s->io.context,offset,p,n);}
bool ns_store_write(struct ns_store *s,const uint8_t primary[49])
{
    if(s->busy||!primary||!s->io.enter(s->io.context))return false;
    s->busy=true;
    if(s->valid&&!memcmp(s->page+8,primary,NS_PAYLOAD_BYTES))return finish(s,primary);
    uint8_t record[NS_RECORD_BYTES];memset(record,255,sizeof record);
    put16(record+2,NS_FORMAT);put16(record+4,NS_PAYLOAD_BYTES);put16(record+6,0);
    memcpy(record+8,primary,NS_PAYLOAD_BYTES);put32(record+60,bytes_crc32(record+2,58));
    s->valid=false;
    const uint16_t invalid=0;
    if(!program(s,0,&invalid,2)||!s->io.quiescent(s->io.context)||!s->io.erase(s->io.context)||
       !program(s,2,record+2,NS_RECORD_BYTES-2)||memcmp(s->page+2,record+2,NS_RECORD_BYTES-2))return finish(s,record+8);
    put16(record,NS_VALID);(void)program(s,0,record,2);
    return finish(s,record+8);
}
