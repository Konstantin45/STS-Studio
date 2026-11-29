// SPDX-License-Identifier: Apache-2.0
#include "kinematics.h"
#include "encoder_bus.h"
#include <string.h>

/* Both acquisition callbacks and the UART command dispatcher run in the
 * foreground. Interrupts do not modify this bank. */
struct reading {
    uint32_t tick, rate_tick;
    int64_t counts;
    int32_t speed16, rpm16, acceleration16;
    uint16_t epoch;
    uint8_t valid, reserved;
};
_Static_assert(sizeof(struct reading)==32, "kinematics wire layout");
static struct axis {
    struct reading r;
    int32_t window_counts;
    uint16_t previous;
} axes[2];

enum { CLOCK_HZ=6000000, WINDOW=CLOCK_HZ/50, MOTOR_GAP=9000, OUTPUT_GAP=24000 };

void kinematics_sample(unsigned axis, uint32_t tick, uint16_t raw)
{
    struct axis *a=&axes[axis];
    struct reading *r=&a->r;
    unsigned half=axis ? 2048 : 8192;
    int delta=(int)((raw-a->previous+half)&(2*half-1))-(int)half;
    uint32_t dt=tick-r->tick;
    if (!r->valid || dt>(axis ? OUTPUT_GAP : MOTOR_GAP) || delta==-(int)half || (!dt && delta)) {
        r->counts=0;
        r->rate_tick=tick;
        r->valid=1;
        if (!++r->epoch) ++r->epoch;
        a->window_counts=0;
    } else {
        r->counts+=delta;
        a->window_counts+=delta;
        uint32_t elapsed=tick-r->rate_tick;
        if (elapsed>=WINDOW) {
            /* CLOCK_HZ * 360 * 16 / counts per turn, exactly. */
            int32_t average=(int64_t)a->window_counts*(axis ? 8437500 : 2109375)/elapsed;
            int32_t speed=average;
            if (r->valid&2) {
                speed=(average+r->speed16)/2;
                r->acceleration16=(int64_t)(speed-r->speed16)*CLOCK_HZ/elapsed;
                r->valid=7;
            } else r->valid=3;
            r->speed16=speed;
            r->rpm16=speed/6;
            r->rate_tick=tick;
            a->window_counts=0;
        }
    }
    r->tick=tick;
    a->previous=raw;
}

int kinematics_read(uint8_t *out, unsigned length)
{
    if (length!=72) return -1;
    uint32_t now=encoder_ticks();
    memcpy(out,"SK\1",4);
    memcpy(out+4,&now,4);
    for (unsigned axis=0;axis<2;axis++) {
        const struct reading *r=&axes[axis].r;
        uint8_t *dest=out+8+32*axis;
        memcpy(dest,r,sizeof *r);
        if (now-r->tick>(axis ? OUTPUT_GAP : MOTOR_GAP)) dest[30]=0;
    }
    return length;
}
