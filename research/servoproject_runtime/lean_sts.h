/* Board-neutral native STS framing for the reference-runtime candidate.
 * Not linked into the released application. No motor/flash/UART registers.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { LS_NATIVE_BYTES=88, LS_PACKET_BYTES=128, LS_REPLY_DATA=120 };
struct lean_sts_io {
    uint8_t (*id)(void *);
    uint8_t (*status)(void *);
    uint8_t (*reply_level)(void *);
    /* Read a coherent bank; return its actual byte count or a negative error. */
    int (*read)(void *,uint8_t address,uint8_t *,unsigned length);
    /* Validate the ENTIRE write before any effect. apply=false is side-effect
     * free. Native torque/target writes must enter the source controller, never
     * the old PID/planner. Board adapter owns lock/EEPROM/ownership semantics.
     * Extensions are admitted only as addressed immediate writes. */
    bool (*write)(void *,uint8_t address,const uint8_t *,unsigned length,bool apply);
    void (*pending)(void *,bool);
    /* Persistent commands6/11 execute before ACK and report failure. Reset8
     * is deferred until UART TX completes; factory6 also schedules reset8.
     * Handler must release before reset/boot/factory operations. */
    bool (*command)(void *,uint8_t instruction,const uint8_t *,unsigned length);
    void *context;
    bool (*command_valid)(void *,uint8_t,const uint8_t *,unsigned);
};
struct lean_sts {
    struct lean_sts_io io;
    uint8_t packet[LS_PACKET_BYTES],tx[LS_PACKET_BYTES],staged[LS_NATIVE_BYTES];
    uint32_t gap_ticks,last_tick,frame_tick,received_tick;
    uint16_t used,left;
    uint8_t phase,sum,own_id,staged_address,staged_count;
    uint8_t deferred_instruction,deferred_count,deferred_data[2];
    uint8_t slot,read_size;
    bool skip,ready,has_staged,scheduled_reply;
};
void lean_sts_init(struct lean_sts *,struct lean_sts_io,uint32_t inter_byte_gap_ticks);
/* Feed only when no reply is in flight. A true return requires immediate
 * dispatch before more bytes. Interior FF FF bytes never resynchronize a
 * declared-length frame. now is acquisition time from the board's RX path. */
bool lean_sts_feed(struct lean_sts *,uint8_t byte,uint32_t now);
/* Return TX length. scheduled_reply/slot/read_size let the board reproduce
 * native SYNC_READ/broadcast-PING spacing using its actual baud/return delay. */
unsigned lean_sts_dispatch(struct lean_sts *);
void lean_sts_after_tx(struct lean_sts *);
