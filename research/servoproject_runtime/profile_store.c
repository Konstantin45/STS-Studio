/* Single calibration slot, archive-before-overwrite. No EEPROM addressing.
 * No preview, rollback bank or automatic old-profile fallback exists.
 * Foreground-serialized API; board hooks own physical exclusion and Flash I/O.
 */
#include "profile_store.h"
#include <string.h>

enum { VALID=0x5a3c };
struct header {
    uint16_t marker,format;
    uint8_t magic[4],uid[12];
    uint32_t generation,transaction,body_crc,prior_generation,prior_record_crc;
    uint8_t archive_receipt[16];
    uint32_t prior_valid,header_crc;
};
_Static_assert(sizeof(struct header)==64 && offsetof(struct header,header_crc)==60,"SPC1 header");
static const struct header *head(const struct sp_store *s){return (const struct header *)s->slot;}
static const struct sp_profile *body(const struct sp_store *s){return (const struct sp_profile *)(s->slot+64);}
static bool nonzero(const uint8_t *p,unsigned n){unsigned bits=0;while(n--)bits|=*p++;return bits!=0;}
uint32_t sp_store_crc(const void *bytes,unsigned count)
{
    const uint8_t *p=bytes;uint32_t crc=~0u;
    while(count--){crc^=*p++;for(unsigned bit=0;bit<8;bit++)crc=(crc>>1)^((0u-(crc&1))&0xedb88320u);}
    return ~crc;
}
static bool valid_body(const struct sp_store *s)
{
    const struct header *h=head(s);
    if(h->format!=1 || memcmp(h->magic,"SPC1",4) || memcmp(h->uid,s->uid,12) ||
       !h->generation || !h->transaction || h->prior_valid>1 || (!h->prior_valid && h->prior_generation) ||
       !nonzero(h->archive_receipt,16) || sp_store_crc(s->slot+2,58)!=h->header_crc ||
       sp_store_crc(body(s),SP_BODY_BYTES)!=h->body_crc)return false;
    for(unsigned i=SP_HEADER_BYTES+SP_BODY_BYTES;i<SP_SLOT_BYTES;i++)if(s->slot[i]!=255)return false;
    return s->io.validate(body(s));
}
static bool committed(const struct sp_store *s){return head(s)->marker==VALID && valid_body(s);}
static void finish(struct sp_store *s,bool valid)
{
    s->valid=valid;s->verified=false;
    s->record_crc=sp_store_crc(s->slot,SP_SLOT_BYTES);
    s->io.finish(s->io.context,valid?body(s):0);
    s->updating=false;
}
void sp_store_boot(struct sp_store *s,const uint8_t *slot,const uint8_t uid[12],struct sp_store_io io)
{
    memset(s,0,sizeof *s);s->slot=slot;s->io=io;memcpy(s->uid,uid,12);
    /* Boot wiring must already be released; finish never restores a goal. */
    finish(s,committed(s));
}
uint32_t sp_store_generation(const struct sp_store *s){return s->valid?head(s)->generation:0;}
const struct sp_profile *sp_store_active(const struct sp_store *s){return s->valid&&!s->updating?body(s):0;}
void sp_store_status(const struct sp_store *s,struct sp_store_status *out)
{
    memset(out,0,sizeof *out);memcpy(out->uid,s->uid,12);
    out->valid=s->valid;out->updating=s->updating;out->verified=s->verified;out->received=s->received;
    out->generation=sp_store_generation(s);
    /* A committed slot is immutable until enter(). Status while controlling
     * must not spend a full-Flash CRC interval starving angle acquisition. */
    out->record_crc=s->valid?s->record_crc:sp_store_crc(s->slot,SP_SLOT_BYTES);
    if(s->valid || s->updating){
        out->stage_generation=s->updating?head(s)->generation:0;
        out->transaction=head(s)->transaction;out->body_crc=head(s)->body_crc;
        memcpy(out->archive_receipt,head(s)->archive_receipt,16);
    }
}
static unsigned owned(const struct sp_store *s,uint32_t tx)
{
    if(!s->io.quiescent(s->io.context))return SP_NOT_RELEASED;
    return tx && s->updating && tx==s->transaction?SP_OK:SP_STALE;
}
static unsigned failed(struct sp_store *s){finish(s,false);return SP_FLASH_ERROR;}
static bool program(struct sp_store *s,unsigned offset,const void *data,unsigned count)
{return s->io.quiescent(s->io.context) && s->io.program(s->io.context,offset,data,count);}
unsigned sp_store_begin(struct sp_store *s,const struct sp_store_request *r)
{
    if(memcmp(r->uid,s->uid,12))return SP_WRONG_UID;
    if(!r->transaction || !r->generation || !nonzero(r->archive_receipt,16) ||
       (!r->prior_valid && r->prior_generation))return SP_BAD_COMMAND;
    struct header h={0xffff,1,{'S','P','C','1'},{0},r->generation,r->transaction,r->body_crc,
                     r->prior_generation,r->prior_record_crc,{0},r->prior_valid,0};
    memcpy(h.uid,s->uid,12);memcpy(h.archive_receipt,r->archive_receipt,16);
    h.header_crc=sp_store_crc((const uint8_t *)&h+2,58);
    if(s->updating)return !memcmp(s->slot+2,(const uint8_t *)&h+2,62)?owned(s,r->transaction):SP_BUSY;
    /* Even an invalid request must not run full-Flash CRC/validation while
     * an active controller depends on timely foreground acquisition. */
    if(!s->io.enter(s->io.context))return SP_NOT_RELEASED;
    s->updating=true;
    bool prior=committed(s);
    if(prior!=r->prior_valid || (prior && (head(s)->generation!=r->prior_generation ||
       r->generation!=r->prior_generation+1u || r->transaction==head(s)->transaction)) ||
       sp_store_crc(s->slot,SP_SLOT_BYTES)!=r->prior_record_crc){finish(s,prior);return SP_STALE;}
    /* Receipt binds a host assertion to the exact old image. MCU cannot prove
     * PC fsync; the host must archive and verify before making this call. */
    s->valid=false;s->updating=true;s->verified=false;s->received=0;s->transaction=r->transaction;
    if(!s->io.quiescent(s->io.context))return failed(s);
    const uint16_t invalid=0;
    if(!program(s,0,&invalid,2) || !s->io.quiescent(s->io.context) || !s->io.erase(s->io.context) ||
       !program(s,2,(const uint8_t *)&h+2,62))return failed(s);
    return SP_OK;
}
unsigned sp_store_chunk(struct sp_store *s,uint32_t tx,unsigned offset,const uint8_t *p,unsigned count)
{
    unsigned status=owned(s,tx);if(status)return status;
    if(!count || count>SP_CHUNK_BYTES || ((offset|count)&1) || offset>SP_BODY_BYTES || count>SP_BODY_BYTES-offset)return SP_BAD_CHUNK;
    const uint8_t *prior=s->slot+SP_HEADER_BYTES+offset;
    if(offset<s->received)return offset+count<=s->received && !memcmp(prior,p,count)?SP_OK:SP_BAD_CHUNK;
    if(offset!=s->received || s->verified)return SP_BAD_CHUNK;
    if(!program(s,SP_HEADER_BYTES+offset,p,count))return failed(s);
    if(memcmp(prior,p,count))return failed(s);
    s->received+=count;return SP_OK;
}
unsigned sp_store_verify(struct sp_store *s,uint32_t tx)
{
    unsigned status=owned(s,tx);if(status)return status;
    s->verified=s->received==SP_BODY_BYTES && valid_body(s);
    return s->verified?SP_OK:SP_BAD_PROFILE;
}
unsigned sp_store_commit(struct sp_store *s,uint32_t tx)
{
    if(s->valid && tx && tx==head(s)->transaction)return SP_OK;
    unsigned status=owned(s,tx);if(status)return status;
    if(!s->verified || !valid_body(s))return SP_BAD_PROFILE;
    const uint16_t marker=VALID;
    bool written=program(s,0,&marker,2);
    /* Lost completion indication can follow a durable marker. Exact readback
     * decides; never perform a second erase or invent an old-profile fallback. */
    if(!committed(s))return failed(s);
    (void)written;finish(s,true);return SP_OK;
}
unsigned sp_store_abort(struct sp_store *s,uint32_t tx)
{
    unsigned status=owned(s,tx);if(status)return status;
    finish(s,false);return SP_OK;
}
int sp_store_read(const struct sp_store *s,unsigned offset,uint8_t *out,unsigned count)
{
    if(offset>SP_SLOT_BYTES || count>SP_SLOT_BYTES-offset)return -1;
    memcpy(out,s->slot+offset,count);return (int)count;
}
