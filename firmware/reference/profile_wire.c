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
    memcpy(out,"SP2\0",4);memcpy(out+4,s.uid,12);
    put32(out+16,s.generation);put32(out+20,s.body_crc);put16(out+24,s.received);
    out[26]=s.valid|(s.updating<<1);out[27]=w->result;
    put16(out+28,SP_BODY_BYTES);put16(out+30,SP_CHUNK_BYTES);
    return (int)n;
}

bool profile_wire_write(struct profile_wire *w,const uint8_t *p,unsigned n)
{
    unsigned result=SP_BAD_COMMAND;
    if(n<4 || memcmp(p,"SP2",3))goto done;
    switch(p[3]){
    case PW_BEGIN:
        if(n==24){
            struct sp_store_request r;
            memcpy(r.uid,p+4,12);r.generation=get32(p+16);r.body_crc=get32(p+20);
            result=sp_store_begin(w->store,&r);
        }
        break;
    case PW_CHUNK:
        if(n>6 && n<=6+SP_CHUNK_BYTES)
            result=sp_store_chunk(w->store,get16(p+4),p+6,n-6);
        break;
    case PW_COMMIT: if(n==4)result=sp_store_commit(w->store);break;
    case PW_ABORT: if(n==4)result=sp_store_abort(w->store);break;
    case PW_WINDOW:
        if(n==7 && p[6] && p[6]<=120 && get16(p+4)<=SP_SLOT_BYTES-p[6]){
            w->offset=get16(p+4);w->count=p[6];result=SP_OK;
        }
        break;
    }
done:
    w->result=(uint8_t)result;return result==SP_OK;
}
