/* Interrupt-owned acquisition seam used by the reference application. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
enum { LEAN_CLOCK_HZ=6000000 };
struct lean_sensor_snapshot {
    /* First 20 bytes are the little-endian A5 raw acquisition response. */
    uint32_t now,motor_tick;
    int32_t motor_unwrapped;
    uint32_t output_tick;
    uint16_t output_raw,valid;
    uint32_t motor_count,output_count,motor_errors,output_errors;
    int32_t output_unwrapped;
    uint32_t pwm_tick,pwm_sequence;
    uint16_t motor_phase;
    int16_t physical_pwm;
};
void lean_sensor_snapshot(struct lean_sensor_snapshot *);
void lean_deadline_irq(uint32_t now);
void lean_motor_gap(void); /* Discarded MT epoch; release until explicit rebind. */
void lean_profile_poll(void);
int motion_exclusive(void); /* optional AS diagnostic ownership predicate */
uint32_t encoder_ticks(void);
void encoder_bus_init(void);
int encoder_bus_tick(void);
void encoder_acquisition_irq(void);
void encoder_start_read(uint8_t *);
uint32_t encoder_read_complete(uint8_t *);
void encoder_pwm_update(void);
