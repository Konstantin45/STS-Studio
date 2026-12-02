#include "profile_wire.h"
#include "byte_io.h"
#include "profile_flash.h"
#include <string.h>

int profile_wire_read(struct profile_wire *w,uint8_t address,uint8_t *out,unsigned n)
{
    if(address==PW_DATA && n==w->count && n)
        return w->flash ? sp_store_read_flash(w->store,w->offset,out,n) : sp_store_read(w->store,w->offset,out,n);
    if(address!=PW_STATUS || n!=PW_STATUS_SIZE)return -1;
    struct sp_store_status s;sp_store_status(w->store,&s);
    memcpy(out,"SP4\0",4);memcpy(out+4,s.uid,12);
    put32(out+16,s.generation);put32(out+20,s.body_crc);put16(out+24,0);
    out[26]=s.valid;out[27]=w->result;
    put16(out+28,SP_BODY_BYTES);put16(out+30,SP_CHUNK_BYTES);
    return (int)n;
}
bool profile_wire_write(struct profile_wire *w,const uint8_t *p,unsigned n)
{
    unsigned result=SP_BAD_COMMAND,offset=0,bytes=0;
    const uint8_t *data=0;
    const uint16_t marker=SP_MARKER;
    if(n>=4 && !memcmp(p,"SP4",3)){
        switch(p[3]){
        case PW_BEGIN:
            if(n==4)bytes=SP_SLOT_BYTES;
            break;
        case PW_BLOCK:
            if(n<=6 || n>70)break;
            offset=get16(p+4);bytes=n-6;data=p+6;
            if((offset|bytes)&1u || offset>SP_MARKER_OFFSET-bytes)bytes=0;
            break;
        case PW_FINISH:
            if(n!=4)break;
            offset=SP_MARKER_OFFSET;data=(const uint8_t *)&marker;bytes=2;break;
        case PW_WINDOW:
        case PW_FLASH_WINDOW: {
            if(n!=7 || !p[6] || p[6]>120)break;
            unsigned limit=p[3]==PW_FLASH_WINDOW?SP_FLASH_BYTES:SP_SLOT_BYTES;
            if(get16(p+4)>limit-p[6])break;
            w->offset=get16(p+4);w->count=p[6];w->flash=p[3]==PW_FLASH_WINDOW;result=SP_OK;
        }
        }
        if(bytes){
            profile_write_begin();w->store->valid=false;
            profile_flash(offset,data,bytes);
            if(p[3]==PW_FINISH)profile_write_finish();
            result=SP_OK;
        }
    }
    w->result=(uint8_t)result;return result==SP_OK;
}
