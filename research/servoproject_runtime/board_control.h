#pragma once
#include "lean_board.h"
#include "cpp_core.h"
#include "profile_store.h"
#include "source_banks.h"

/* Tested STS3215 board: 345:1 gears, MT6701, AS5600, PA6 gate. */
enum { BOARD_GEAR_RATIO=345, BOARD_PWM_PERIOD=1000, BOARD_PWM_MAX=970 };
void board_init(void);
bool board_bind(const struct sp_profile *,uint32_t generation);
void board_unbind(void);
void board_poll(void);
bool board_native_enable(bool enabled);
bool board_native_snapshot(void *,uint8_t status[22],uint8_t *torque);
bool board_native_validate(void *,const uint8_t candidate[88],unsigned address,unsigned count,unsigned kind);
void board_native_apply(void *,const uint8_t candidate[88],unsigned address,unsigned count,unsigned kind);
bool board_calculate_offset(int desired,uint16_t *encoded);
bool board_released(void);
void board_release(void *,uint32_t faults);
uint32_t board_ticks(void *);
uint32_t board_micros(void *);
uint32_t board_lock(void *);
void board_unlock(void *,uint32_t key);
void board_snapshot(void *,struct sb_snapshot *);
void board_capture_bank(void *,uint16_t ints[16],uint8_t chars[16],bool cycle);
void board_receive_bank(void *,const uint16_t ints[16],const uint8_t chars[16],uint16_t im,uint16_t cm);
void board_idle(void *);
/* Source-bank current_native, R69 and SR28 share (raw >> 2) - boot baseline units. */
void TIMER0_BRK_UP_TRG_COM_IRQHandler(void);

/* Pure board-domain conversions; table arithmetic follows the source. */
float board_output_position(const struct sp_profile *,int32_t unwrapped);
struct sp_cpp_frame board_frame(const struct sp_profile *,const struct lean_sensor_snapshot *,bool output_reversed);
unsigned board_pwm_value(const uint16_t table[256],unsigned nominal);
int board_pwm_limit(const uint16_t table[256],int nominal,unsigned cap);

#ifdef BOARD_CONTROL_TEST
volatile uint32_t *board_test_register(uint32_t address);
void board_adc_sample(unsigned channel,uint16_t raw,uint32_t tick);
int board_output(void *,int nominal,bool damping,bool brake);
#endif
