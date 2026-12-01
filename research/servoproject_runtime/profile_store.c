/* Single-slot replacement. The host owns archives, retries and recovery.
 * Physical exclusion and marker-last integrity remain on the device. */
#include "profile_store.h"
#include <string.h>

enum { VALID=0x5a3c,FORMAT=2 };
struct header {
    uint16_t marker,format;
    uint32_t generation,body_crc,header_crc;
};
_Static_assert(sizeof(struct header)==SP_HEADER_BYTES,"SP2 header");
static const struct header *head(const struct sp_store *s){return (const struct header *)s->slot;}
static const struct sp_profile *body(const struct sp_store *s){return (const struct sp_profile *)(s->slot+SP_HEADER_BYTES);}
uint32_t sp_store_crc(const void *bytes,unsigned count)
{
    const uint8_t *p=bytes;uint32_t crc=~0u;
    while(count--){crc^=*p++;for(unsigned bit=0;bit<8;bit++)crc=(crc>>1)^((0u-(crc&1))&0xedb88320u);}
    return ~crc;
}
static bool complete(const struct sp_store *s)
{
    const struct header *h=head(s);
    return h->format==FORMAT && h->generation && sp_store_crc(s->slot+2,10)==h->header_crc &&
           sp_store_crc(body(s),SP_BODY_BYTES)==h->body_crc;
}
static bool committed(const struct sp_store *s){return head(s)->marker==VALID && complete(s);}
static void finish(struct sp_store *s,bool valid)
{
    s->valid=valid;s->io.finish(s->io.context,valid?body(s):0);s->updating=false;
}
void sp_store_boot(struct sp_store *s,const uint8_t *slot,const uint8_t uid[12],struct sp_store_io io)
{
    memset(s,0,sizeof *s);s->slot=slot;s->io=io;memcpy(s->uid,uid,12);
    finish(s,committed(s));
}
uint32_t sp_store_generation(const struct sp_store *s){return s->valid?head(s)->generation:0;}
const struct sp_profile *sp_store_active(const struct sp_store *s){return s->valid&&!s->updating?body(s):0;}
void sp_store_status(const struct sp_store *s,struct sp_store_status *out)
{
    memset(out,0,sizeof *out);memcpy(out->uid,s->uid,12);
    out->valid=s->valid;out->updating=s->updating;out->received=s->received;
    if(s->valid||s->updating){out->generation=head(s)->generation;out->body_crc=head(s)->body_crc;}
}
static unsigned writable(const struct sp_store *s)
{
    if(!s->updating)return SP_INACTIVE;
    return s->io.quiescent(s->io.context)?SP_OK:SP_NOT_RELEASED;
}
static unsigned failed(struct sp_store *s){finish(s,false);return SP_FLASH_ERROR;}
static bool program(struct sp_store *s,unsigned offset,const void *data,unsigned count)
{return s->io.quiescent(s->io.context)&&s->io.program(s->io.context,offset,data,count);}
unsigned sp_store_begin(struct sp_store *s,const struct sp_store_request *r)
{
    if(memcmp(r->uid,s->uid,12))return SP_WRONG_UID;
    if(!r->generation)return SP_BAD_COMMAND;
    if(s->updating)return SP_BUSY;
    if(!s->io.enter(s->io.context))return SP_NOT_RELEASED;
    s->valid=false;s->updating=true;s->received=0;
    struct header h={0xffff,FORMAT,r->generation,r->body_crc,0};
    h.header_crc=sp_store_crc((const uint8_t *)&h+2,10);
    const uint16_t invalid=0;
    if(!program(s,0,&invalid,2)||!s->io.quiescent(s->io.context)||!s->io.erase(s->io.context)||
       !program(s,2,(const uint8_t *)&h+2,sizeof h-2))return failed(s);
    return SP_OK;
}
unsigned sp_store_chunk(struct sp_store *s,unsigned offset,const uint8_t *p,unsigned count)
{
    unsigned result=writable(s);if(result)return result;
    if(!p||!count||count>SP_CHUNK_BYTES||((offset|count)&1)||offset!=s->received||
       offset>SP_BODY_BYTES||count>SP_BODY_BYTES-offset)return SP_BAD_CHUNK;
    if(!program(s,SP_HEADER_BYTES+offset,p,count)||memcmp(s->slot+SP_HEADER_BYTES+offset,p,count))return failed(s);
    s->received+=count;return SP_OK;
}
unsigned sp_store_commit(struct sp_store *s)
{
    unsigned result=writable(s);if(result)return result;
    if(s->received!=SP_BODY_BYTES||!complete(s))return SP_BAD_PROFILE;
    const uint16_t marker=VALID;
    (void)program(s,0,&marker,2);
    if(head(s)->marker!=VALID)return failed(s);
    finish(s,true);return SP_OK;
}
unsigned sp_store_abort(struct sp_store *s)
{
    unsigned result=writable(s);if(result)return result;
    finish(s,false);return SP_OK;
}
int sp_store_read(const struct sp_store *s,unsigned offset,uint8_t *out,unsigned count)
{
    if(offset>SP_SLOT_BYTES||count>SP_SLOT_BYTES-offset)return -1;
    memcpy(out,s->slot+offset,count);return (int)count;
}
