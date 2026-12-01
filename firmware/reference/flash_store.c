#include "flash_store.h"
#include <stddef.h>

enum { BUSY=1,PGERR=4,WPERR=16,END=32,PG=1,PER=2,START=64,LOCK=128 };
#define RAM __attribute__((section(".ramfunc"),noinline,noclone))
#ifdef REFERENCE_FLASH_TEST
#include "flash_store_test_io.h"
#else
#define FMC ((volatile uint32_t *)0x40022000u)
#define SYSTICK ((volatile uint32_t *)0xe000e010u)
#define GATE (*(volatile uint32_t *)0x48000014u)
#define FLASH(address) ((volatile uint16_t *)(uintptr_t)(address))
static inline __attribute__((always_inline)) uint32_t irq_lock(void){uint32_t p;__asm__ volatile("mrs %0,primask\n cpsid i":"=r"(p)::"memory");return p;}
static inline __attribute__((always_inline)) void irq_restore(uint32_t p){__asm__ volatile("msr primask,%0"::"r"(p):"memory");}
static inline __attribute__((always_inline)) void clear_status(void){FMC[3]=PGERR|WPERR|END;}
static inline __attribute__((always_inline)) void unlock(void){FMC[1]=0x45670123;FMC[1]=0xcdef89ab;}
static inline __attribute__((always_inline)) void poll(void){}
static inline __attribute__((always_inline)) void feed_watchdog(void){*(volatile uint32_t *)0x40003000u=0xaaaau;}
#endif

static RAM bool timeout_reset(void)
{
#ifdef REFERENCE_FLASH_TEST
    return flash_test_reset();
#else
    /* Never return into Flash or enable an IRQ while the controller is stuck. */
    *(volatile uint32_t *)0x48000028u=1u<<6;
    *(volatile uint32_t *)0xe000ed0cu=0x05fa0004u;
    for(;;)__asm__ volatile("nop");
    __builtin_unreachable();
#endif
}

static RAM bool operation(uint32_t address,uint16_t value,bool erase)
{
    uint32_t mask=irq_lock(),start=SYSTICK[2],limit=erase?3600000u:12000u;
    if((GATE&(1u<<6)) || (SYSTICK[0]&5u)!=1u){
        irq_restore(mask);return false;
    }
    if(FMC[3]&BUSY)return timeout_reset();
    feed_watchdog();
    unlock();
    if(FMC[4]&LOCK){irq_restore(mask);return false;}
    clear_status();
    if(erase){FMC[4]=PER;FMC[5]=address;FMC[4]=PER|START;}
    else{FMC[4]=PG;*FLASH(address)=value;}
    for(;;){
        poll();
        uint32_t status=FMC[3];
        /* ENDF/error is required: BUSY may assert after the START write. */
        if(!(status&BUSY)&&(status&(END|PGERR|WPERR))){
            bool good=(status&(PGERR|WPERR))==0;
            FMC[4]=LOCK;clear_status();feed_watchdog();irq_restore(mask);return good;
        }
        if(((start-SYSTICK[2])&0xffffffu)>=limit)return timeout_reset();
    }
}

static bool region(uint32_t address,unsigned bytes,unsigned alignment)
{
    uint32_t end=address<REF_SETTINGS_BASE?REF_SETTINGS_BASE:REF_SETTINGS_BASE+REF_SETTINGS_BYTES;
    return bytes && !(address&(alignment-1)) && !(bytes&(alignment-1)) &&
        address>=REF_PROFILE_BASE && address<end && bytes<=end-address;
}
bool reference_flash_erase(uint32_t address,unsigned bytes)
{
    if(!region(address,bytes,1024))return false;
    for(unsigned offset=0;offset<bytes;offset+=1024){
        if(!operation(address+offset,0,true))return false;
        for(unsigned i=0;i<1024;i+=2)if(*FLASH(address+offset+i)!=0xffff)return false;
    }
    return true;
}
bool reference_flash_program(uint32_t address,const void *data,unsigned bytes)
{
    const uint8_t *p=data;
    if(!data||!region(address,bytes,2))return false;
    for(unsigned i=0;i<bytes;i+=2){
        uint16_t value=(uint16_t)(p[i]|(uint16_t)p[i+1]<<8),old=*FLASH(address+i);
        if((old&value)!=value)return false;
        if(old!=value && !operation(address+i,value,false))return false;
        if(*FLASH(address+i)!=value)return false;
    }
    return true;
}
