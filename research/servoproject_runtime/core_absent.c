/* NON-FUNCTIONAL SIZE PROBE. Never use as a motor controller.
 * Every observable core boundary remains opaque to LTO. This measures the
 * retained STS application after removing dual_feedback.c, not a complete port.
 */
#include <stdint.h>
#include <string.h>
#define OPAQUE __attribute__((noinline,noipa))
volatile int research_core_result;
volatile unsigned research_core_call;
#define MARK() (++research_core_call)
OPAQUE void dual_planner_increment(int32_t a,int32_t b) {(void)a;(void)b;MARK();}
OPAQUE void dual_motor_sample(uint32_t a,int b,uint32_t c) {(void)a;(void)b;(void)c;MARK();}
OPAQUE void dual_output_sample(uint32_t a) {(void)a;MARK();}
OPAQUE void dual_watch(uint32_t a) {(void)a;MARK();}
OPAQUE int dual_configure(const uint8_t *a,unsigned b) {(void)a;(void)b;MARK();return research_core_result;}
OPAQUE int dual_active(void) {MARK();return research_core_result;}
OPAQUE int dual_faulted(void) {MARK();return research_core_result;}
OPAQUE int dual_prepare_loaded_sweep(void) {MARK();return research_core_result;}
OPAQUE void dual_load_profile(const uint8_t *a) {(void)a;MARK();}
OPAQUE void dual_settings(uint8_t a[6],int b) {(void)a;(void)b;MARK();}
OPAQUE int dual_position_output(int32_t a,int32_t b) {(void)a;(void)b;MARK();return research_core_result;}
OPAQUE int dual_protected_effort(int a) {(void)a;MARK();return research_core_result;}
OPAQUE int dual_observer_status(uint8_t *a,unsigned b) {(void)a;(void)b;MARK();return research_core_result;}
OPAQUE int dual_precision_status(uint8_t *a,unsigned b) {(void)a;(void)b;MARK();return research_core_result;}
OPAQUE int dual_status(uint8_t *a,unsigned b) {(void)a;(void)b;MARK();return research_core_result;}
