/* Original C++ controller boundary. Research only; no device image yet. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
struct sp_profile;
struct sp_cpp_io {
    uint32_t (*micros)(void *);
    /* Limited nominal source units, BEFORE source model back-calculation.
     * The board must enforce current lease, physical PWM/LUT cap and release.
     * This is not permission to return an unclipped nominal request. */
    int (*output)(void *,int nominal,bool damping,bool brake);
    void (*fault)(void *);
    void *context;
    /* Scaled main-encoder units per motor revolution, for the source limiter. */
    float motor_units_per_rev;
};
struct sp_cpp_frame {
    float main_position,output_position;
    uint16_t motor_phase4096;
};
#ifdef __cplusplus
extern "C" {
#endif
void sp_cpp_init(const struct sp_profile *,const struct sp_cpp_frame *,struct sp_cpp_io);
bool sp_cpp_healthy(void);
uint32_t sp_cpp_reference_version(void);
void sp_cpp_unbind(void);
void sp_cpp_native_reference(float position,float velocity,int effort,unsigned mode,bool enabled);
void sp_cpp_native_state(float *position,float *velocity,int *pwm);
void sp_cpp_step(const struct sp_cpp_frame *);
void sp_cpp_capture_bank(void *,uint16_t ints[16],uint8_t chars[16],bool run_cycle_event);
void sp_cpp_receive_bank(void *,const uint16_t ints[16],const uint8_t chars[16],uint16_t int_mask,uint16_t char_mask);
void sp_cpp_idle(void *);
uint32_t sp_cpp_cycle_us(void);
uint32_t sp_cpp_loop_count(void);
#ifdef __cplusplus
}
#endif
