#pragma once
#include <stdint.h>

static inline int sample_fresh(uint32_t now,uint32_t tick,uint32_t limit,uint32_t valid)
{return valid && now-tick<=limit;}

static inline uint32_t sample_magnitude(int32_t value)
{return value<0 ? 0u-(uint32_t)value:(uint32_t)value;}
