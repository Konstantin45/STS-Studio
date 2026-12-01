#include "profile_wire.h"
#include <string.h>

static uint16_t get16(const uint8_t *p){return (uint16_t)(p[0]|p[1]<<8);}
static uint32_t get32(const uint8_t *p){return get16(p)|(uint32_t)get16(p+2)<<16;}
static void put16(uint8_t *p,unsigned v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static void put32(uint8_t *p,uint32_t v){put16(p,v);put16(p+2,v>>16);}

int profile_wire_read(struct profile_wire *w,uint8_t address,uint8_t *out,unsigned n)
{
    if(address==PW_DATA && n==w->count && n)
        return sp_store_read(w->store,w->offset,out,n);
    if(address!=PW_STATUS || n!=PW_STATUS_SIZE)return -1;
    struct sp_store_status s;sp_store_status(w->store,&s);
    memcpy(out,"SP1\0",4);memcpy(out+4,s.uid,12);memcpy(out+16,s.archive_receipt,16);
    put32(out+32,s.generation);put32(out+36,s.stage_generation);
    put32(out+40,s.transaction);put32(out+44,s.body_crc);put32(out+48,s.record_crc);
    put16(out+52,s.received);out[54]=s.valid|(s.updating<<1)|(s.verified<<2);out[55]=w->result;
    return (int)n;
}

bool profile_wire_write(struct profile_wire *w,const uint8_t *p,unsigned n)
{
    unsigned result=SP_BAD_COMMAND;
    if(n<4 || memcmp(p,"SP1",3))goto done;
    switch(p[3]){
    case PW_BEGIN:
        if(n==53 && p[52]<=1){
            struct sp_store_request r;
            memcpy(r.uid,p+4,12);memcpy(r.archive_receipt,p+16,16);
            r.prior_generation=get32(p+32);r.prior_record_crc=get32(p+36);
            r.generation=get32(p+40);r.transaction=get32(p+44);r.body_crc=get32(p+48);r.prior_valid=p[52];
            result=sp_store_begin(w->store,&r);
        }
        break;
    case PW_CHUNK:
        if(n>10 && n<=10+SP_CHUNK_BYTES)
            result=sp_store_chunk(w->store,get32(p+4),get16(p+8),p+10,n-10);
        break;
    case PW_VERIFY: if(n==8)result=sp_store_verify(w->store,get32(p+4));break;
    case PW_COMMIT: if(n==8)result=sp_store_commit(w->store,get32(p+4));break;
    case PW_ABORT: if(n==8)result=sp_store_abort(w->store,get32(p+4));break;
    case PW_WINDOW:
        if(n==7 && p[6] && p[6]<=120 && get16(p+4)<=SP_SLOT_BYTES-p[6]){
            w->offset=get16(p+4);w->count=p[6];result=SP_OK;
        }
        break;
    }
done:
    w->result=(uint8_t)result;return result==SP_OK;
}
