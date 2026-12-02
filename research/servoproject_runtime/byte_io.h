/* Shared little-endian wire/storage primitives; unaligned buffers are valid. */
#pragma once
#include <stdint.h>

static inline uint16_t get16(const uint8_t *p){return (uint16_t)(p[0]|(uint16_t)p[1]<<8);}
static inline uint32_t get32(const uint8_t *p){return get16(p)|(uint32_t)get16(p+2)<<16;}
static inline void put16(uint8_t *p,uint16_t n){p[0]=(uint8_t)n;p[1]=(uint8_t)(n>>8);}
static inline void put32(uint8_t *p,uint32_t n){put16(p,(uint16_t)n);put16(p+2,(uint16_t)(n>>16));}
static inline uint32_t bytes_crc32(const void *bytes,unsigned count)
{
    const uint8_t *p=bytes;uint32_t crc=~0u;
    while(count--){crc^=*p++;for(unsigned bit=0;bit<8;bit++)crc=(crc>>1)^((0u-(crc&1))&0xedb88320u);}
    return ~crc;
}
