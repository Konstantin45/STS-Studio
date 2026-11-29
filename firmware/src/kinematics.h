// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdint.h>

void kinematics_sample(unsigned axis, uint32_t tick, uint16_t raw);
int kinematics_read(uint8_t *out, unsigned length);
