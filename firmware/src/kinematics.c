// SPDX-License-Identifier: Apache-2.0
#include "kinematics.h"
#include "encoder_bus.h"
#include "servo_types.h"
#include <string.h>

/* Foreground acquisition publishes to both foreground and USART IRQ readers. */
struct reading {
    uint32_t tick, rate_tick;
    int64_t counts;
    int32_t speed16, rpm16, acceleration16;
    uint16_t epoch;
    uint8_t valid, reserved;
};
_Static_assert(sizeof(struct reading)==32, "kinematics wire layout");
struct axis {
    struct reading r;
    int32_t window_counts;
    uint16_t previous;
    uint8_t reversed, flags;
};
static struct axis axes[2];

enum { CLOCK_HZ=6000000, WINDOW=CLOCK_HZ/50, MOTOR_GAP=9000, OUTPUT_GAP=24000 };
enum { LOST_BOOT_ORIGIN=1, GAP_PENDING=2 };

void __attribute__((noinline)) kinematics_watch_output(uint32_t now)
{
    struct axis *a=&axes[1];
    if (a->r.valid && !(a->flags&GAP_PENDING) && now-a->r.tick>OUTPUT_GAP)
        a->flags |= LOST_BOOT_ORIGIN | GAP_PENDING;
}

void kinematics_sample(unsigned axis, uint32_t tick, uint16_t raw)
{
    struct axis next=axes[axis];
    struct axis *a=&next;
    struct reading *r=&a->r;
    uint8_t reversed=axis ? encoder_output_reversed : 0;
    unsigned half=axis ? 2048 : 8192;
    int delta=(int)((raw-a->previous+half)&(2*half-1))-(int)half;
    uint32_t dt=tick-r->tick;
    if (!r->valid || (a->flags&GAP_PENDING) || reversed!=a->reversed ||
        dt>(axis ? OUTPUT_GAP : MOTOR_GAP) || delta==-(int)half || (!dt && delta)) {
        if (r->valid) a->flags=LOST_BOOT_ORIGIN;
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
            int32_t average=scaled_divide((int64_t)a->window_counts*(axis ? 8437500 : 2109375),elapsed);
            int32_t speed=average;
            if (r->valid&2) {
                speed=(average+r->speed16)/2;
                r->acceleration16=scaled_divide(((int64_t)speed-r->speed16)*CLOCK_HZ,elapsed);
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
    a->reversed=reversed;
    /* Only the publication copy masks interrupts. The UART ISR sees either
     * the entire old sample or the entire new sample, including its phase. */
    uint32_t mask;
    __asm volatile ("mrs %0,primask\ncpsid i":"=r"(mask)::"memory");
    axes[axis]=next;
    __asm volatile ("msr primask,%0"::"r"(mask):"memory");
}

int kinematics_read(uint8_t *out, unsigned length)
{
    if (length!=72 && length!=76) return -1;
    uint32_t now=encoder_ticks();
    memcpy(out,"SK\1",4);
    memcpy(out+4,&now,4);
    for (unsigned axis=0;axis<2;axis++) {
        const struct reading *r=&axes[axis].r;
        uint8_t *dest=out+8+32*axis;
        memcpy(dest,r,sizeof *r);
        if (now-r->tick>(axis ? OUTPUT_GAP : MOTOR_GAP) || (axes[axis].flags&GAP_PENDING)) dest[30]=0;
    }
    if (length==76) {
        const struct axis *output=&axes[1];
        uint32_t phase=out[70] && !(output->flags&LOST_BOOT_ORIGIN) ? output->previous : 0xffff;
        memcpy(out+72,&phase,sizeof phase);
    }
    return length;
}
