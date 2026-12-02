#ifndef STS_SOURCE_BANKS_H
#define STS_SOURCE_BANKS_H

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { SB_AD=0xad, SB_AE=0xae, SB_AF=0xaf,
       SB_DESCRIPTOR_SIZE=40, SB_REQUEST_SIZE=84, SB_REPLY_SIZE=120 };
/* Descriptor flags are capabilities, not instructions. Future timed/group
 * reference bits remain OFF until their board execution path is implemented. */
enum { SB_CAP_ATOMIC_BANK=1u, SB_CAP_DEVICE_CLOCKS=2u, SB_CAP_STS_ONLY=4u,
       SB_CAP_TIMED_REFERENCE=8u, SB_CAP_GROUP_REFERENCE=16u,
       SB_CAP_INLINE_RECEIPT=32u };
enum sb_result { SB_OK=0, SB_PACKET=1, SB_IDENTITY=2, SB_SEQUENCE=3,
                 SB_LEASE=4, SB_SAFETY=5, SB_INACTIVE=6, SB_NO_RECEIPT=7 };
enum sb_fault { SB_F_PROFILE=1u, SB_F_SENSOR=2u, SB_F_CURRENT=4u,
                SB_F_POSITION=8u, SB_F_PWM=16u, SB_F_ALARM=32u,
                SB_F_CLOCK=128u, SB_F_LEASE=256u,
                SB_F_RELEASE=512u };

struct sb_config {
    uint8_t uid[12];
    uint32_t generation, clock_hz, loop_ticks, max_lease_ticks;
};

/* Explicit authorized physical envelope, independent of renewable command
 * lease. MT units are raw 14-bit ticks; output units are unwrapped AS counts.
 * Board supplies native ADC current units and validity; unknown is NOT zero.
 * No threshold or conversion is inferred by this transport module. */
struct sb_limits {
    int32_t motor_min, motor_max, output_min, output_max;
    uint32_t current_max_native, sensor_age_ticks, current_age_ticks;
    uint16_t pwm_max; /* physical STS scale: 1000 = full duty */
};

struct sb_snapshot {
    uint32_t loop_number, loop_tick, cycle_tick, motor_tick, output_tick;
    /* Source reference LOAD associated with this completed loop snapshot,
     * not interpolated feedforward and not physical PWM application proof.
     * applied_tick/pwm_tick retain events indefinitely; they are not fresh samples. */
    uint32_t applied_sequence, pwm_tick, motor_count, output_count;
    uint32_t applied_tick, pwm_sequence, generation;
    uint32_t motor_errors, output_errors, current_tick;
    int32_t motor_unwrapped, output_unwrapped, current_native;
    uint16_t motor_phase, output_raw, flags, alarms;
    int16_t physical_pwm;
    uint8_t current_valid, released;
    /* Latched sb_fault causes, including SB_F_RELEASE while unbound. */
    uint32_t board_faults;
    /* Latest completed NTC: median12 | raw12<<12 | native temperature8<<24. */
    uint32_t temperature_observation;
};

struct sb_ops {
    uint32_t (*ticks)(void *ctx);
    /* Internally capture each IRQ-owned value/timestamp pair atomically.
     * Foreground-only core/frame assembly must not hold the IRQ lock. */
    void (*physical_snapshot)(void *ctx, struct sb_snapshot *out);
    /* Foreground-only core owner; no snapshot IRQ lock covers this callback.
     * false: copy initialized bank. true: original onComCycleEvent, then copy. */
    void (*capture_bank)(void *ctx, uint16_t ints[16], uint8_t chars[16], bool run_cycle_event);
    /* Apply masked bit patterns, mark their original Changed fields while
     * preserving unmasked Changed state, then original onReceiveCompleteEvent.
     * The original handler clears its consumed flags. Same foreground as step. */
    void (*receive_bank)(void *ctx, const uint16_t ints[16], const uint8_t chars[16],
                         uint16_t write_int_mask, uint16_t write_char_mask);
    void (*idle)(void *ctx); /* original onComIdleEvent, outside core step */
    void (*release)(void *ctx, uint32_t faults); /* immediate physical off */
};

struct sb_state {
    struct sb_config config;
    struct sb_limits limits;
    const struct sb_ops *ops;
    void *ctx;
    uint8_t frozen[SB_REPLY_SIZE];
    uint32_t sequence, deadline, motor_errors, output_errors, faults;
    uint32_t capture_motor_errors, capture_output_errors;
    uint32_t error_sequence, last_tick;
    uint8_t ready, seen, leased, stopped, pending_idle, reply_error;
};

/* Initialize only after constructing/resetting the source handler and board
 * verified release. Does not move, enable, reset a profile or open a port.
 * The immutable callback table must outlive the initialized state. */
int sb_init(struct sb_state *, const struct sb_config *, const struct sb_limits *,
            const struct sb_ops *, void *ctx);
/* All reads/writes/stops are foreground, serialized in packet order with core
 * steps. UART ISR only queues a completely checked native packet and its
 * receive tick; it must NOT directly copy AF while this call is running.
 * No broadcast/REG_WRITE/ACTION.
 * Board snapshots own their short IRQ data copies; bank math stays unmasked. */
enum sb_result sb_write(struct sb_state *, unsigned address, const uint8_t *,
                        size_t size, uint32_t received_tick, int direct_unicast);
/* Error AF frames carry latched sb_fault bits at byte12; successful frames
 * retain the loop_number there and the complete frozen measurement layout.
 * First-failure extension: original snapshot88 at16, inspect tick104, "FD2\0"108,
 * initial fault mask112, temperature_observation116. No marker means no failed inspect.
 * Snapshot clocks are the exact triggering frame, not refreshed at read time. */
int sb_read(const struct sb_state *, unsigned address, uint8_t *, size_t size);
/* Mandatory before every source core step, also during communication silence. */
int sb_check(struct sb_state *);
void sb_stop(struct sb_state *);
/* Mandatory at the physical output edge BEFORE source setOutput's limiting
 * result is computed. Does not reenter core idle from inside setOutput.
 * Rechecks the board-only health snapshot, including asynchronous STOP latch.
 * A 0 result means physically released, not an ordinary requested zero PWM.
 * Core shim owns physical/source LUT conversion and correct returned limitedU. */
uint16_t sb_output_cap_now(struct sb_state *);

#ifdef __cplusplus
}
#endif
#endif
