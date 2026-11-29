// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdint.h>

enum { PROFILE_BYTES = 264, PROFILE_CHUNK = 32 };
void profile_boot(void);
int profile_read(uint8_t address, uint8_t *out, unsigned length);
int profile_command(const uint8_t *data, unsigned length);
void dual_load_profile(const uint8_t *profile);
void dual_settings(uint8_t bytes[6],int restore);
int dual_precision_status(uint8_t *out,unsigned length);
int profile_preview(void);
void profile_end_trial(void);
void profile_poll(uint32_t now);
