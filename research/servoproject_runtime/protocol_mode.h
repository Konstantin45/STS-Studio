#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { PM_STS=0, PM_SOURCE=1, PM_BANK=0xac, PM_ESCAPE=0x3f,
       PM_COMMAND_SIZE=20, PM_REPLY_SIZE=32, PM_NONE=255 };
enum { PM_OK=0, PM_PACKET=1, PM_UID=2, PM_BUSY=3, PM_NONCE=4 };
enum { PM_CAN_SWITCH=1, PM_PENDING=2, PM_COMMITTED=4 };
struct protocol_mode_io {
    uint8_t (*id)(void *);
    uint32_t (*generation)(void *);
    /* True only physically released, no source/native movement owner,
     * no staged command, no profile/EEPROM transaction or pending baud. */
    bool (*quiescent)(void *);
    /* After actual UART TC: atomically discard queued old-wire traffic and
     * reset BOTH parser/arbiter states, then select target. No device reset,
     * profile mutation, controller enable or automatic timeout fallback. */
    void (*transition)(void *,uint8_t target);
    void *context;
};
struct protocol_mode {
    struct protocol_mode_io io;
    uint8_t uid[12],mode,pending,last_target,last_result;
    uint32_t last_nonce;
    bool ack_required,committed;
};
void protocol_mode_init(struct protocol_mode *,const uint8_t uid[12],struct protocol_mode_io);
/* Native READ AC32 only, no state changes; echo nonce0. */
bool protocol_mode_read(const struct protocol_mode *,uint8_t out[32]);
/* Only an already checksummed, whole addressed frame in the SELECTED wire
 * protocol. SPbody must contain this extension alone, never other bank ops.
 * Returns -1 for another node/wire (no reply), otherwise a PM result byte.
 * STS wrapper returns success/failure to lean_sts but MUST force its ordinary
 * status ACK via ack_required even when native response level is0. SP returns
 * out32 followed by its normal0xff terminator, including rejected commands. */
int protocol_mode_command(struct protocol_mode *,uint8_t wire,uint8_t node,
                          const uint8_t *body,unsigned size,uint8_t out[32]);
/* Call only after THIS command's OLD-wire response has physically completed
 * transmission, not DMA-buffer completion or a previous frame's delayed TC.
 * One foreground transaction owns TX; do not dispatch another frame before
 * its TC hook. While pending, block unrelated configuration/command dispatch.
 * Read-only inspection never changes last nonce or replays a transition. */
void protocol_mode_after_tx(struct protocol_mode *);
