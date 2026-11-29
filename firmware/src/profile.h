// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdint.h>

enum { PROFILE_BYTES = 264, PRECISION_BYTES = 272, MODEL_BYTES = 424, PROFILE_CHUNK = 32 };
enum { MOTOR_POSITION = 1, DIRECTIONAL_FF = 2, OUTPUT_MAP = 4, DRIVE_MODEL = 8 };
void profile_boot(void);
int profile_read(uint8_t address, uint8_t *out, unsigned length);
int profile_command(const uint8_t *data, unsigned length);
int route_command(const uint8_t *data, unsigned length);
void profile_as_command(const uint8_t *data,unsigned length);
int route_position(unsigned target, unsigned speed, unsigned kind, int turns, int32_t *accepted, int32_t *start);
void dual_load_profile(const uint8_t *profile);
void dual_settings(uint8_t bytes[6],int restore);
int dual_precision_status(uint8_t *out,unsigned length);
int profile_preview(void);
void profile_end_trial(void);
void profile_poll(uint32_t now);
