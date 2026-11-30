#pragma once
#include <stdint.h>

/* Called only from the foreground control loop. IRQs still serve the AS5600. */
uint16_t encoder_motor_angle(void);
int encoder_output_fresh(void);
uint32_t encoder_ticks(void);
int encoder_health(uint32_t now,uint16_t *raw,uint32_t *motor_errors,uint32_t *output_errors,uint32_t *oldest);
void encoder_bus_init(void);
void encoder_bus_output_sample(uint16_t output_counts);
int encoder_bus_tick(void);
int encoder_bus_snapshot(uint32_t addr, uint8_t *out, uint8_t len);
extern volatile uint32_t servo_pwm_ticks;
void encoder_pwm_update(void);
struct motor_drive_interval {int16_t mean,low,high;};
extern struct motor_drive_interval motor_drive;

/* Last rejected output transaction: reason, phase, STAT0 or invalid angle. */
extern volatile uint32_t encoder_output_error;
extern uint8_t encoder_output_reversed;
extern uint16_t encoder_as_raw;
int encoder_as_read(uint8_t *out,unsigned len);
int encoder_as_complete(uint8_t reg,uint16_t value);
