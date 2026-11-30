// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdint.h>
int motion_command(const uint8_t *p,unsigned len);
int motion_status(uint8_t *out,unsigned len);
void motion_poll(uint32_t now);
void motion_deadline_irq(uint32_t now);
int motion_exclusive(void);
int motion_gate_off(void);
int motion_bias_paused(void);
int32_t motion_position_rate_floor(int32_t configured);
void motion_stop(void);
