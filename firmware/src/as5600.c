// SPDX-License-Identifier: Apache-2.0
#include "as5600.h"
#include "encoder_bus.h"
#include "cal_motion.h"
#include <string.h>

enum { CONF=7, CONF_LOW=8, STATUS=11, ANGLE=14, AGC=26, MAG=27, SECOND=6000000 };
static const uint8_t registers[]={CONF,STATUS,AGC,MAG,ANGLE};
static struct {
    uint32_t header;
    uint32_t now,raw_tick,angle_tick,meta_tick;
    uint16_t raw,angle,conf;
    uint8_t status,agc;
    uint16_t magnitude;
    uint8_t original,reserved;
} snapshot __attribute__((section(".bss.as_state")));
_Static_assert(sizeof snapshot==32,"AS5600 diagnostic bank");
static __attribute__((section(".bss.as_state"))) uint32_t last_read, last_trial;
static __attribute__((section(".bss.as_state"))) uint8_t scanning,trial,dirty,stage,need_write,complete;
/* A reset of the GD32 alone can leave the sensor's volatile CONF intact. */
#define SAVED_HYST 0xa560ab00u
static volatile uint32_t saved_hyst __attribute__((section(".noinit")));
__attribute__((section(".bss.as_state"))) uint8_t as_write_value,as_profile_hyst;
extern uint8_t servo_regs_arr[];

void as_boot(void)
{
    uint32_t original=saved_hyst-SAVED_HYST;
    snapshot.original=original<=3 ? original : 255;
    dirty=original<=3;
}
void as_command(unsigned op)
{
    if (op>1 || (op && (snapshot.original==255 ||
        (servo_regs_arr[40] && !motion_exclusive())))) return;
    trial=op;
    last_trial=encoder_ticks();
}

unsigned as_next(uint32_t now)
{
    if (trial && (now-last_trial>=SECOND || (servo_regs_arr[40] && !motion_exclusive()))) trial=0;
    if (scanning && now-last_read>=SECOND) { scanning=0; complete=0; }
    if (need_write) return CONF_LOW;
    if (scanning) return registers[stage];
    if (dirty && !as_profile_hyst) return CONF;
    /* A committed profile also applies after boot or switching between profiles. */
    if ((trial || as_profile_hyst) && (snapshot.original==255 || ((snapshot.conf>>2)&3)!=1)) return CONF;
    return 0;
}

void as_complete(unsigned reg,unsigned value,uint32_t now)
{
    if (!reg) { /* A failed optional transfer never publishes sensor data. */
        complete=need_write=stage=0;
        return;
    }
    if (reg==CONF_LOW) {
        need_write=0;
        stage=0; /* Always verify the sensor after a write. */
        return;
    }
    if (reg==CONF) {
        unsigned current=(value>>2)&3;
        snapshot.conf=value;
        if (!dirty) snapshot.original=current;
        unsigned wanted=(trial || as_profile_hyst) ? 1 : snapshot.original;
        if (wanted!=current) {
            as_write_value=(value&~12u)|(wanted<<2);
            saved_hyst=SAVED_HYST+snapshot.original;
            dirty=need_write=1; /* Includes NACK/timeout after a possibly applied write. */
        } else if (!trial && !as_profile_hyst) { saved_hyst=0; dirty=0; }
    } else if (reg==STATUS) snapshot.status=value>>8;
    else if (reg==AGC) snapshot.agc=value>>8;
    else if (reg==MAG) { snapshot.magnitude=value&4095; snapshot.meta_tick=now; }
    else { snapshot.angle=value&4095; snapshot.angle_tick=now; complete=1; }
    if (++stage==sizeof registers) stage=0;
}

int as_read(uint8_t *out,unsigned len,uint32_t raw_tick,uint16_t raw)
{
    if (len!=sizeof snapshot) return -1;
    snapshot.now=last_read=encoder_ticks();
    scanning=1;
    unsigned flags=(!!complete && snapshot.original!=255 && raw_tick!=0) |
        (trial<<1) | ((dirty && !trial && !as_profile_hyst)<<2) | ((snapshot.original!=255)<<3);
    snapshot.header=0x00015341u | (flags<<24); /* "AS", version 1, flags */
    snapshot.raw=raw;
    snapshot.raw_tick=raw_tick;
    memcpy(out,&snapshot,len);
    return len;
}
