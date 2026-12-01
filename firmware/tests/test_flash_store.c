#include "../reference/flash_store.h"
#include "flash_store_test_io.h"
#include <stdio.h>
#include <string.h>
uint32_t flash_test_fmc[6],flash_test_systick[3],flash_test_gate,flash_test_mask;
uint16_t flash_test_memory[16384];
unsigned flash_test_polls,flash_test_delay,flash_test_starts;
unsigned flash_test_feeds;
bool flash_test_stuck,flash_test_error,flash_test_unlock_fail,flash_test_reset_called;
static void init(void)
{
    memset(FMC,0,sizeof flash_test_fmc);FMC[4]=128;SYSTICK[0]=1;SYSTICK[2]=100;
    memset(flash_test_memory,0x55,sizeof flash_test_memory);
    flash_test_delay=1;flash_test_polls=flash_test_starts=flash_test_feeds=0;GATE=flash_test_mask=0;
    flash_test_stuck=flash_test_error=flash_test_unlock_fail=flash_test_reset_called=false;
}
int main(void)
{
    uint8_t data[4]={0x12,0x34,0x56,0x78};init();
    assert(reference_flash_erase(REF_SETTINGS_BASE,1024));assert(flash_test_starts==1&&!flash_test_mask&&(FMC[4]&128));
    for(unsigned i=0;i<sizeof flash_test_memory/2;i++)assert(flash_test_memory[i]==(i>=0x7400/2&&i<0x7800/2?0xffff:0x5555));
    assert(reference_flash_program(REF_SETTINGS_BASE,data,4));assert(*FLASH(REF_SETTINGS_BASE)==0x3412&&FLASH(REF_SETTINGS_BASE)[1]==0x7856);
    unsigned starts=flash_test_starts;assert(reference_flash_program(REF_SETTINGS_BASE,data,4)&&flash_test_starts==starts);
    assert(!reference_flash_program(REF_SETTINGS_BASE,(uint8_t[]){255,255},2));
    assert(!reference_flash_erase(0x08005c00,1024));assert(!reference_flash_erase(REF_PROFILE_BASE,6144));
    assert(!reference_flash_erase(0x08007800,1024));assert(!reference_flash_erase(REF_SETTINGS_BASE+1,1024));
    assert(!reference_flash_program(0xfffffff0,data,32));assert(!reference_flash_program(REF_SETTINGS_BASE+1022,data,4));
    assert(flash_test_starts==starts);init();assert(reference_flash_erase(REF_PROFILE_BASE,5120)&&flash_test_starts==5);
    assert(flash_test_feeds==10);
    assert(*FLASH(REF_SETTINGS_BASE)==0x5555);GATE=64;starts=flash_test_starts;
    assert(!reference_flash_erase(REF_PROFILE_BASE,1024)&&flash_test_starts==starts);GATE=0;
    SYSTICK[0]=0;assert(!reference_flash_erase(REF_PROFILE_BASE,1024));init();flash_test_error=true;
    assert(!reference_flash_erase(REF_SETTINGS_BASE,1024)&&!flash_test_mask&&(FMC[4]&128));
    init();flash_test_unlock_fail=true;assert(!reference_flash_erase(REF_SETTINGS_BASE,1024)&&!flash_test_starts);
    init();flash_test_stuck=true;assert(!reference_flash_erase(REF_SETTINGS_BASE,1024)&&flash_test_reset_called&&flash_test_mask);
    init();*FLASH(REF_SETTINGS_BASE)=0xffff;flash_test_delay=2;
    assert(!reference_flash_program(REF_SETTINGS_BASE,data,2)&&flash_test_reset_called); /* no early BUSY=0 success */
    puts("PASS Flash bounds, independent partitions, late BUSY, ENDF, readback, gate, lock, clock wrap, error and bounded reset");
}
