#include "profile_flash.h"
#include "profile_store.h"
#include <string.h>
#define FMC ((volatile uint32_t *)0x40022000u)
#define WATCHDOG (*(volatile uint32_t *)0x40003000u)
void profile_flash(unsigned offset,const uint8_t *data,unsigned bytes)
{
    unsigned step=data?2:1024;
    while(FMC[3]&1u){}
    FMC[1]=0x45670123u;FMC[1]=0xcdef89abu;
    for(unsigned i=0;i<bytes;i+=step){
        uintptr_t address=0x08000000u+SP_SLOT_OFFSET+offset+i;
        FMC[3]=0x34u;
        if(data){
            FMC[4]=1;
            uint16_t value;memcpy(&value,data+i,2);
            *(volatile uint16_t *)address=value;
        }else{FMC[4]=2;FMC[5]=address;FMC[4]=66;}
        uint32_t status;
        do{status=FMC[3];}while((status&1u) || !(status&0x34u));
        WATCHDOG=0xaaaau;
    }
    FMC[4]=128;
}
