/* Offline budget prototype, NOT a qualified firmware port.
 * Adapted from ServoProject by Adam Backstrom, commit7a80c914 (CC BY3.0US).
 * See README.md for missing adapter/validation and initial-state decisions.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Immutable Flash views. Every original knot/value is retained. */
struct sp_config {
    const int16_t *force512, *friction512, *output1025;
    const uint16_t *pwm256;
    float a01,a11,b0,b1,b1_inverse,max_velocity;
    float a_inverse_k[3],l[7];
    int32_t stall512,emf262144,complementary_a512;
    uint16_t cycle_us,load_us,pwm_divisor;
    uint8_t backlash_size;
    bool pwm_invert,internal_ff;
};
/* Full immutable model/polynomial in Flash. This honors source bandwidth
 * changes on enable; selected-only coefficients are not sufficient for them. */
struct sp_plant { float a[9],b[3],a_inverse[9],poly_k[21]; };
struct sp_gains {
    float inertia;
    uint16_t velocity_speed,filter_speed;
    uint8_t position_speed,outer_speed,outer_velocity_gain,backlash_size;
};
struct sp_reference {
    float pos[3],vel[3],inter_pos,inter_vel;
    int32_t feed[3],inter_feed;
    uint16_t last_update,last_get,load_us,get_us;
    int16_t midpoint;
    bool timing_invalid,ref_invalid;
    float inverse_load,dt_half,inverse_get;
};
struct sp_average { int32_t sum,half,n; bool read; };
struct sp_state {
    struct sp_reference ref;
    float xhat[3],x[3],raw_output,offset,initial_offset,position_timing;
    float integral,control_velocity,position_error,backlash_gain,model_velocity;
    int32_t pwm,model_reference,model_current,model_pwm,kalman_u;
    int32_t filter_output,filter_high,filter_wrap;
    struct sp_average current_average,control_average;
    uint8_t backlash_delay;
    int8_t force_direction;
    bool pending_integral,model_limited;
};
struct sp_input {
    float main_position,output_position;
    uint16_t motor_phase4096,micros;
    bool enabled,open_loop,pwm_open_loop,only_main,has_output;
};
struct sp_channels { uint16_t first,second; int16_t limited; };
/* No I/O callback is called: output flags describe upstream requests only. */
struct sp_result { struct sp_channels channels; bool damping,brake; };
void sp_init(struct sp_state *,const struct sp_config *,float main,float output);
void sp_select(struct sp_state *,struct sp_config *,const struct sp_plant *,const struct sp_gains *);
void sp_load(struct sp_reference *,float position,float velocity,int32_t feed);
void sp_timing(struct sp_reference *,uint16_t micros);
void sp_step(struct sp_state *,const struct sp_config *,const struct sp_input *,struct sp_result *);
float sp_output_map(const int16_t *map,uint16_t sensor,float scaling);
struct sp_channels sp_pwm_channels(const struct sp_config *,int output,bool damping,bool brake);
