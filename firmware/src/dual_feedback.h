#pragma once
#include <stdint.h>

void dual_planner_increment(int32_t increment, int32_t fraction);
void dual_motor_sample(uint32_t now, int delta, uint32_t interval);
void dual_output_sample(uint32_t now);
void dual_output_position(int32_t actual);
void dual_output_reset(void);
void dual_watch(uint32_t now);
int dual_configure(const uint8_t *data, unsigned size);
int dual_status(uint8_t *out, unsigned size);
int dual_active(void);
int dual_protected_effort(int effort);
int dual_faulted(void);
int dual_prepare_loaded_sweep(void);
int dual_position_output(int32_t actual, int32_t goal);
int dual_observer_status(uint8_t *out,unsigned len);
int64_t position_planner_step(int32_t *state);
