/* Feetech STS3215 — Utility functions */

#include "gd32f1x0.h"
#include "servo_types.h"
#include <stdint.h>
#include <string.h>

/* The control math only needs the low 32 quotient bits and always has a
 * positive 32-bit divisor. Use the Cortex-M3 hardware divider for ordinary
 * samples and binary long division for the remaining bits of large values. */
int32_t scaled_divide(int64_t numerator, uint32_t divisor)
{
    uint64_t magnitude = numerator < 0 ? -(uint64_t)numerator : (uint64_t)numerator;
    uint32_t quotient = (uint32_t)magnitude;
    uint32_t high = (uint32_t)(magnitude >> 32);
    if (!high) {
        quotient /= divisor;
    } else {
        uint32_t remainder = high % divisor;
        for (unsigned bit = 0; bit < 32; ++bit) {
            uint32_t carry = remainder >> 31;
            remainder = (remainder << 1) | (quotient >> 31);
            quotient <<= 1;
            if (carry || remainder >= divisor) {
                remainder -= divisor;
                quotient |= 1;
            }
        }
    }
    return (int32_t)(numerator < 0 ? -quotient : quotient);
}

/* Baud rate table — matches vtables.c baud_rate_config but with struct access */
struct baud_entry { uint32_t baud; uint32_t bit_time; };
const struct baud_entry baud_table_ext[8] = {
    { 1000000, 10 },
    {  500000, 20 },
    {  250000, 40 },
    {  128000, 79 },
    {  115107, 87 },
    {   76800, 131 },
    {   57600, 174 },
    {   38400, 261 },
};

/* The standard library's unrolled copy and fill cost nearly 400 bytes on
 * this 32 KiB part. The same forward loops serve the STS register buffers. */
void *__attribute__((optimize("no-tree-loop-distribute-patterns"))) memcpy(void *restrict dst, const void *restrict src, size_t count)
{
    uint8_t *d = dst;
    const uint8_t *s = src;
    while (count--) *d++ = *s++;
    return dst;
}

void *__attribute__((optimize("no-tree-loop-distribute-patterns"))) memset(void *dst, int value, size_t count)
{
    uint8_t *d = dst;
    while (count--) *d++ = (uint8_t)value;
    return dst;
}

void subsys_memcpy(void *dst, const void *src, int count)
{
    memcpy(dst, src, (size_t)count);
}

int memcmp(const void *left,const void *right,size_t count)
{
    const uint8_t *a=left,*b=right;
    while (count--) {
        int difference=*a++ - *b++;
        if (difference) return difference;
    }
    return 0;
}

void subsys_memset(uint8_t *dst, uint8_t value, int count)
{
    memset(dst, value, (size_t)count);
}

/* Clamp baud rate index to valid range [0,7]. If > 7, returns 0. */
uint32_t __attribute__((noinline)) clamp_baud_index(uint32_t unused, uint32_t idx)
{
    (void)unused;
    if (idx > 7) {
        idx = 0;
    }
    return idx;
}

/* Return the TX bit time for the given baud index. */
uint32_t __attribute__((noinline)) baud_tx_time(uint32_t unused, uint32_t idx)
{
    (void)unused;
    uint32_t val;
    if (idx < 8) {
        val = baud_table_ext[idx].bit_time;
    } else {
        val = 10;
    }
    return val;
}

/* Write a byte at base + offset. */
void __attribute__((noinline)) byte_write(uint8_t *base, uint32_t offset, uint8_t val)
{
    base[offset] = val;
}

