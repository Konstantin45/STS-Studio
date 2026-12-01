#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { LR_BYTES=88, LR_PERSISTENT_BYTES=49, LR_EEPROM_PAYLOAD=510 };
enum { LR_CONFIG=1, LR_CONTROL=2 };

struct lean_register_io {
    bool (*released)(void *);
    bool (*source_owned)(void *);
    /* Board-only coherent status56..77 + actual torque gate. No I2C waits.
     * Native current remains its original ADC units, not invented mA. */
    bool (*snapshot)(void *,uint8_t status[22],uint8_t *torque);
    /* Pure validation of full candidate and ORIGINAL addressed range. The
     * source adapter owns modes, raw goal/speed/accel/phase/offset conversion,
     * limits and trajectory semantics. Never call the former PID/planner. */
    bool (*validate)(void *,const uint8_t candidate[88],unsigned address,unsigned count,unsigned kind);
    /* Serialized foreground commit after validation/persistence, no fallible
     * I/O. Source output gate still independently enforces health/ownership. */
    void (*apply)(void *,const uint8_t candidate[88],unsigned address,unsigned count,unsigned kind);
    /* Atomic verified primary49 commit; preserve factory backup49 and the
     * remaining native payload. False must not ambiguously claim old/new. */
    bool (*persist)(void *,const uint8_t primary[49]);
    void (*release)(void *); /* unconditional physical STOP + source inhibit */
    void (*baud_after_tx)(void *,uint8_t index);
    void *context;
};

struct lean_registers {
    struct lean_register_io io;
    uint8_t regs[LR_BYTES],deferred_baud;
    bool baud_pending;
};

/* Exact legacy EEPROM byte grouping, without flash addressing/erasure.
 * Payload starts AFTER the status halfword. Only primary49 is written.
 * Invalid/blank headers are rejected, never silently factory-reset. */
bool lean_registers_decode(uint8_t regs[88],const uint8_t payload[510]);
void lean_registers_encode(uint8_t payload[510],const uint8_t regs[88]);
bool lean_registers_init(struct lean_registers *,const uint8_t payload[510],struct lean_register_io);
int lean_registers_read(void *,uint8_t address,uint8_t *,unsigned length);
bool lean_registers_write(void *,uint8_t address,const uint8_t *,unsigned length,bool apply);
void lean_registers_pending(void *,bool);
uint8_t lean_registers_id(void *);
uint8_t lean_registers_status(void *);
uint8_t lean_registers_reply_level(void *);
/* Call AFTER UART transmission-complete, not DMA-empty; also call when no ACK
 * was requested. The parser must not dispatch another frame before this. */
void lean_registers_after_tx(struct lean_registers *);
