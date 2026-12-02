#include "provisioner.h"
#include "flash_store.h"
#include <string.h>
static unsigned u16(const uint8_t *p){return p[0]|(unsigned)p[1]<<8;}
static uint32_t u32(const uint8_t *p){return u16(p)|(uint32_t)u16(p+2)<<16;}
uint32_t pv_crc(const void *data,unsigned n)
{
    const uint8_t *p=data;uint32_t crc=~0u;
    while(n--){crc^=*p++;for(unsigned i=0;i<8;i++)crc=(crc>>1)^(0xedb88320u&-(crc&1u));}
    return ~crc;
}
bool pv_valid(const uint8_t *p)
{
    unsigned model=u16(p+8);
    if(memcmp(p,"SP4\0",4)||!u32(p+4)||(model!=4844&&model!=4892)||
       u16(p+10)!=49||u32(p+12)||u16(p+5116)||u16(p+PV_MARKER)!=0x5a3c||
       u32(p+PV_CRC)!=pv_crc(p,PV_CRC))return false;
    for(unsigned i=16+model;i<5048;i++)if(p[i]!=255)return false;
    for(unsigned i=5097;i<5112;i++)if(p[i])return false;
    return true;
}
enum pv_result pv_apply(const uint8_t *slot,const uint8_t *image,
                       const uint8_t expected[12],const uint8_t actual[12],bool read_only)
{
    if(read_only)return PV_READ_ONLY;
    if(memcmp(expected,actual,12))return PV_WRONG_UID;
    if(!pv_valid(image))return PV_BAD_RECORD;
    if(!memcmp(slot,image,PV_BYTES))return PV_ALREADY;
    /* Invalidate the old final-page marker before erasing any earlier page. */
    const uint16_t invalid=0;
    if(!reference_flash_program(PV_BASE+PV_MARKER,&invalid,2)||
       !reference_flash_erase(PV_BASE,PV_BYTES)||
       !reference_flash_program(PV_BASE,image,PV_MARKER)||
       memcmp(slot,image,PV_MARKER)||pv_crc(slot,PV_CRC)!=u32(image+PV_CRC))return PV_FLASH_ERROR;
    if(!reference_flash_program(PV_BASE+PV_MARKER,image+PV_MARKER,2)||
       memcmp(slot,image,PV_BYTES)||!pv_valid(slot))return PV_FLASH_ERROR;
    return PV_WRITTEN;
}
