// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdint.h>

unsigned as_next(uint32_t now);
void as_boot(void);
void as_complete(unsigned reg, unsigned value, uint32_t now);
int as_read(uint8_t *out, unsigned len, uint32_t raw_tick, uint16_t raw);
void as_command(unsigned op);
extern uint8_t as_write_value, as_profile_hyst;
