// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdint.h>
static inline uint32_t disable_irq(void)
{
    uint32_t mask;
    __asm volatile("mrs %0,primask\ncpsid i":"=r"(mask)::"memory");
    return mask;
}
static inline void restore_irq(uint32_t mask)
{
    __asm volatile("msr primask,%0"::"r"(mask):"memory");
}
