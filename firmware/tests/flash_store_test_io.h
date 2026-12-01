#pragma once
#include <assert.h>
extern uint32_t flash_test_fmc[6],flash_test_systick[3],flash_test_gate,flash_test_mask;
extern uint16_t flash_test_memory[16384];
extern unsigned flash_test_polls,flash_test_delay,flash_test_starts;
extern unsigned flash_test_feeds;
extern bool flash_test_stuck,flash_test_error,flash_test_unlock_fail,flash_test_reset_called;
#define FMC flash_test_fmc
#define SYSTICK flash_test_systick
#define GATE flash_test_gate
#define FLASH(address) (&flash_test_memory[((address)-0x08000000u)/2])
static inline uint32_t irq_lock(void){uint32_t p=flash_test_mask;flash_test_mask=1;return p;}
static inline void irq_restore(uint32_t p){flash_test_mask=p;}
static inline void clear_status(void){FMC[3]=0;flash_test_polls=0;}
static inline void unlock(void){if(!flash_test_unlock_fail)FMC[4]&=~128u;}
static inline void feed_watchdog(void){flash_test_feeds++;}
static inline void poll(void)
{
    assert(flash_test_mask);flash_test_polls++;
    SYSTICK[2]=(SYSTICK[2]-6000u)&0xffffffu;
    if(flash_test_polls<=flash_test_delay)return; /* BUSY has not asserted yet. */
    FMC[3]=1;
    if(flash_test_stuck)return;
    if(FMC[4]&2){for(unsigned i=0;i<512;i++)FLASH(FMC[5])[i]=0xffff;}
    flash_test_starts++;FMC[3]=flash_test_error?4u:32u;
}
static inline bool flash_test_reset(void)
{flash_test_reset_called=true;GATE=0;return false;}
