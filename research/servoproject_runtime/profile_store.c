/* New implementation for offline profile-transaction/size research.
 * Mirrors existing commit-last / immutable VERIFIED stage rules, but stores
 * all full-size reference tables without quantization or compression.
 */
#include "profile_store.h"
#include <string.h>

enum { VALID=0x5a3c };
static uint32_t u32(const void *p){uint32_t v;memcpy(&v,p,4);return v;}
static uint16_t u16(const void *p){uint16_t v;memcpy(&v,p,2);return v;}
static void put32(void *p,uint32_t v){memcpy(p,&v,4);}
uint32_t sp_store_crc(const void *bytes,unsigned count)
{
    const uint8_t *p=bytes;uint32_t crc=~0u;
    while(count--){crc^=*p++;for(unsigned bit=0;bit<8;bit++)crc=(crc>>1)^((0u-(crc&1))&0xedb88320u);}
    return ~crc;
}
static const struct sp_profile *body(const struct sp_store *s,int bank)
{return bank<0?0:(const struct sp_profile *)(s->bank[bank]+SP_HEADER_BYTES);}
static bool valid_body(const struct sp_store *s,int bank)
{
    const uint8_t *p=s->bank[bank];
    return !memcmp(p+4,"SPR1",4) && !memcmp(p+8,s->uid,12) &&
        sp_store_crc(p+4,28)==u32(p+32) &&
        sp_store_crc(p+SP_HEADER_BYTES,SP_BODY_BYTES)==u32(p+28) &&
        s->io.validate(body(s,bank));
}
static bool committed(const struct sp_store *s,int bank)
{return u16(s->bank[bank])==VALID && u16(s->bank[bank]+2)==0xffff && valid_body(s,bank);}
static void clear_stage(struct sp_store *s)
{s->stage=-1;s->received=0;s->verified=s->preview=false;s->transaction=0;}
static void select_active(struct sp_store *s)
{
    s->active=-1;
    for(int i=0;i<2;i++)if(committed(s,i) &&
        (s->active<0 || (int32_t)(u32(s->bank[i]+20)-u32(s->bank[s->active]+20))>0))s->active=i;
}
void sp_store_boot(struct sp_store *s,const uint8_t *first,const uint8_t *second,const uint8_t uid[12],struct sp_store_io io)
{
    memset(s,0,sizeof *s);s->bank[0]=first;s->bank[1]=second;s->io=io;memcpy(s->uid,uid,12);
    clear_stage(s);select_active(s);
}
uint32_t sp_store_generation(const struct sp_store *s)
{return s->active<0?0:u32(s->bank[s->active]+20);}
const struct sp_profile *sp_store_active(const struct sp_store *s){return body(s,s->active);}
const struct sp_profile *sp_store_effective(const struct sp_store *s){return body(s,s->preview?s->stage:s->active);}
void sp_store_end_preview(struct sp_store *s){s->preview=false;}
static unsigned owned(const struct sp_store *s,uint32_t tx)
{
    if(!s->io.released(s->io.context))return SP_NOT_RELEASED;
    return tx && s->stage>=0 && tx==s->transaction?SP_OK:SP_STALE;
}
unsigned sp_store_begin(struct sp_store *s,const uint8_t uid[12],uint32_t generation,uint32_t tx,uint32_t crc)
{
    if(!s->io.released(s->io.context))return SP_NOT_RELEASED;
    if(memcmp(uid,s->uid,12))return SP_WRONG_UID;
    if(!tx || generation!=sp_store_generation(s) || (s->active>=0 && tx==u32(s->bank[s->active]+24)))return SP_STALE;
    if(s->stage>=0)return tx==s->transaction && crc==u32(s->bank[s->stage]+28)?SP_OK:SP_BUSY;
    unsigned dest=s->active==0?1:0;uint8_t header[32];
    memcpy(header,"SPR1",4);memcpy(header+4,s->uid,12);
    put32(header+16,generation+1);put32(header+20,tx);put32(header+24,crc);put32(header+28,sp_store_crc(header,28));
    if(!s->io.erase(s->io.context,dest) || !s->io.program(s->io.context,dest,4,header,sizeof header))return SP_FLASH_ERROR;
    s->stage=dest;s->transaction=tx;s->received=0;s->verified=s->preview=false;return SP_OK;
}
unsigned sp_store_chunk(struct sp_store *s,uint32_t tx,unsigned offset,const uint8_t *p,unsigned count)
{
    unsigned status=owned(s,tx);if(status)return status;
    if(!count || count>SP_CHUNK_BYTES || ((offset|count)&1) || offset>SP_BODY_BYTES || count>SP_BODY_BYTES-offset)return SP_BAD_CHUNK;
    const uint8_t *prior=s->bank[s->stage]+SP_HEADER_BYTES+offset;
    if(offset<s->received)return offset+count<=s->received && !memcmp(prior,p,count)?SP_OK:SP_BAD_CHUNK;
    if(offset!=s->received || s->verified)return SP_BAD_CHUNK;
    if(!s->io.program(s->io.context,s->stage,SP_HEADER_BYTES+offset,p,count)){clear_stage(s);return SP_FLASH_ERROR;}
    s->received+=count;return SP_OK;
}
unsigned sp_store_verify(struct sp_store *s,uint32_t tx)
{
    unsigned status=owned(s,tx);if(status)return status;
    s->verified=s->received==SP_BODY_BYTES && valid_body(s,s->stage);
    return s->verified?SP_OK:SP_BAD_PROFILE;
}
unsigned sp_store_preview(struct sp_store *s,uint32_t tx)
{
    unsigned status=owned(s,tx);if(status)return status;
    if(!s->verified)return SP_BAD_PROFILE;
    s->preview=true;return SP_OK;
}
unsigned sp_store_commit(struct sp_store *s,uint32_t tx)
{
    if(!s->io.released(s->io.context))return SP_NOT_RELEASED;
    if(s->active>=0 && tx==u32(s->bank[s->active]+24))return SP_OK;
    unsigned status=owned(s,tx);if(status)return status;
    if(!s->verified || !valid_body(s,s->stage))return SP_BAD_PROFILE;
    const uint16_t marker=VALID;
    if(!s->io.program(s->io.context,s->stage,0,&marker,2))return SP_FLASH_ERROR;
    s->active=s->stage;clear_stage(s);return SP_OK;
}
unsigned sp_store_abort(struct sp_store *s,uint32_t tx)
{
    if(!s->io.released(s->io.context))return SP_NOT_RELEASED;
    if(s->stage<0)return SP_OK;
    if(tx!=s->transaction)return SP_STALE;
    clear_stage(s);return SP_OK;
}
unsigned sp_store_rollback(struct sp_store *s,const uint8_t uid[12],uint32_t generation)
{
    if(!s->io.released(s->io.context))return SP_NOT_RELEASED;
    if(memcmp(uid,s->uid,12))return SP_WRONG_UID;
    if(s->stage>=0)return SP_BUSY;
    if(s->active<0 || generation!=sp_store_generation(s) || !committed(s,1-s->active))return SP_STALE;
    const uint16_t revoked=0;
    if(!s->io.program(s->io.context,s->active,2,&revoked,2))return SP_FLASH_ERROR;
    select_active(s);return SP_OK;
}
int sp_store_read(const struct sp_store *s,unsigned offset,uint8_t *out,unsigned count)
{
    if(s->active<0 || offset>SP_BODY_BYTES || count>SP_BODY_BYTES-offset)return -1;
    memcpy(out,(const uint8_t *)sp_store_active(s)+offset,count);return count;
}
