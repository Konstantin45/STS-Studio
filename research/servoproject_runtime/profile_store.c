#include "profile_store.h"
#include "byte_io.h"
#include <string.h>

uint32_t sp_store_crc(const void *bytes,unsigned count){return bytes_crc32(bytes,count);}
static const struct sp_profile *body(const struct sp_store *s)
{return (const struct sp_profile *)(s->slot+SP_HEADER_BYTES);}
void sp_store_boot(struct sp_store *s,const uint8_t *slot,const uint8_t uid[12])
{
    memset(s,0,sizeof *s);s->slot=slot;memcpy(s->uid,uid,12);
    s->valid=!memcmp(slot,"SP4\0",4) && get32(slot+4) && get16(slot+8)==SP_BODY_BYTES &&
        get16(slot+10)==SP_NATIVE_BYTES && !get32(slot+12) &&
        !get16(slot+5116) && get16(slot+SP_MARKER_OFFSET)==SP_MARKER &&
        sp_store_crc(slot,SP_CRC_OFFSET)==get32(slot+SP_CRC_OFFSET);
    /* Status reads must not stall the controller with a full-model CRC pass. */
    if(s->valid)s->body_crc=sp_store_crc(body(s),SP_BODY_BYTES);
}
uint32_t sp_store_generation(const struct sp_store *s){return s->valid?get32(s->slot+4):0;}
const struct sp_profile *sp_store_active(const struct sp_store *s){return s->valid?body(s):0;}
const uint8_t *sp_store_native(const struct sp_store *s){return s->valid?s->slot+SP_NATIVE_OFFSET:0;}
void sp_store_status(const struct sp_store *s,struct sp_store_status *out)
{
    memset(out,0,sizeof *out);memcpy(out->uid,s->uid,12);out->valid=s->valid;
    if(s->valid){out->generation=sp_store_generation(s);out->body_crc=s->body_crc;}
}
int sp_store_read(const struct sp_store *s,unsigned offset,uint8_t *out,unsigned count)
{
    if(offset>SP_SLOT_BYTES||count>SP_SLOT_BYTES-offset)return -1;
    memcpy(out,s->slot+offset,count);return (int)count;
}
int sp_store_read_flash(const struct sp_store *s,unsigned offset,uint8_t *out,unsigned count)
{
    if(offset>SP_FLASH_BYTES||count>SP_FLASH_BYTES-offset)return -1;
    const uint8_t *flash=(const uint8_t *)((uintptr_t)s->slot-SP_SLOT_OFFSET);
    memcpy(out,flash+offset,count);return (int)count;
}
