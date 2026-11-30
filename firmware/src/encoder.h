#pragma once
#include <stdint.h>

int32_t encoder_read(int32_t *ctrl);
void encoder_publish(void);
int32_t encoder_set_initial(int32_t *ctrl,int32_t revolutions);
void encoder_set_initial_pos(int32_t *ctrl);
int32_t encoder_multiturn_track(int32_t *ctrl);
int32_t encoder_get_raw_angle(int32_t *ctrl);
uint32_t encoder_read_complete(uint8_t *ctrl);
