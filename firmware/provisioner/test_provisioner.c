#include "provisioner.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint8_t slot[5120],image[5120],old[5120];
static unsigned cuts,mutations;
static bool stopped;
static bool mutate(void){if(mutations++==cuts){stopped=true;return false;}return true;}
bool reference_flash_program(uint32_t address,const void *data,unsigned n)
{
    assert(address>=PV_BASE&&address+n<=PV_BASE+PV_BYTES&&!(address&1)&&!(n&1));
    const uint8_t *p=data;
    for(unsigned i=0;i<n;i+=2){
        unsigned offset=address-PV_BASE+i;
        assert((slot[offset]&p[i])==p[i]&&(slot[offset+1]&p[i+1])==p[i+1]);
        if(!mutate())return false;
        slot[offset]=p[i];slot[offset+1]=p[i+1];
    }
    return true;
}
bool reference_flash_erase(uint32_t address,unsigned n)
{
    assert(address==PV_BASE&&n==5120);
    for(unsigned i=0;i<n;i+=1024){if(!mutate())return false;memset(slot+i,255,1024);}
    return true;
}
static void put16(uint8_t *p,unsigned v){p[0]=v;p[1]=v>>8;}
static void put32(uint8_t *p,uint32_t v){put16(p,v);put16(p+2,v>>16);}
static void record(uint8_t *p,unsigned generation,unsigned model)
{
    memset(p,255,5120);memcpy(p,"SP4\0",4);put32(p+4,generation);put16(p+8,model);put16(p+10,49);put32(p+12,0);
    memset(p+16,17,model);memset(p+5048,0,64);put32(p+PV_CRC,pv_crc(p,PV_CRC));put16(p+5116,0);put16(p+PV_MARKER,0x5a3c);
    assert(pv_valid(p));
}
int main(void)
{
    uint8_t uid[12]={1},wrong[12]={2};record(old,1,4844);record(image,2,4892);
    memcpy(slot,old,5120);cuts=~0u;
    assert(pv_apply(slot,image,uid,wrong,false)==PV_WRONG_UID&&!mutations);
    assert(pv_apply(slot,image,uid,uid,true)==PV_READ_ONLY&&!mutations);
    image[300]^=1;assert(pv_apply(slot,image,uid,uid,false)==PV_BAD_RECORD&&!mutations);image[300]^=1;
    const unsigned bad_offsets[]={0,4,8,10,12,4908,5097,5116,5118};
    uint8_t valid[5120];memcpy(valid,image,5120);
    for(unsigned i=0;i<sizeof bad_offsets/sizeof *bad_offsets;i++){
        unsigned offset=bad_offsets[i];image[offset]=offset==4?0:(uint8_t)(image[offset]^1);
        put32(image+PV_CRC,pv_crc(image,PV_CRC));
        assert(pv_apply(slot,image,uid,uid,false)==PV_BAD_RECORD&&!mutations);
        memcpy(image,valid,5120);
    }
    assert(pv_apply(slot,image,uid,uid,false)==PV_WRITTEN);unsigned count=mutations;
    assert(!memcmp(slot,image,5120)&&pv_apply(slot,image,uid,uid,false)==PV_ALREADY&&mutations==count);
    for(unsigned stop=0;stop<=count;stop++){
        memcpy(slot,old,5120);cuts=stop;mutations=0;stopped=false;
        unsigned result=pv_apply(slot,image,uid,uid,false);
        if(result==PV_WRITTEN)assert(!memcmp(slot,image,5120));
        else{assert(result==PV_FLASH_ERROR&&stopped);assert(!pv_valid(slot)||!memcmp(slot,old,5120));}
        if(stop>0&&stop<count)assert(!pv_valid(slot));
    }
    printf("PASS %u interrupted mutation boundaries, UID/read-only/CRC guards, exact readback and marker-last\n",count+1);
}
