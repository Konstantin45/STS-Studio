#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { LR_BYTES=88, LR_PERSISTENT_BYTES=49 };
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
    /* Board storage policy for primary49. SP4 accepts these edits in RAM;
     * persistence requires an explicit host save of the combined image.
     * False leaves native RAM unchanged. */
    bool (*persist)(void *,const uint8_t primary[49]);
    void (*release)(void *); /* unconditional physical STOP + source inhibit */
    void (*baud_after_tx)(void *,uint8_t index);
};

struct lean_registers {
    const struct lean_register_io *io;
    void *context;
    uint8_t regs[LR_BYTES],deferred_baud;
    bool baud_pending,recovered_settings;
};
struct ns_store;

/* Exactly49 persistent native bytes: addresses0..39 followedby78..86.
 * No old510-byte format, factory backup or unused tail is accepted/migrated.
 * Invalid settings require explicit released recovery; never a silent reset. */
bool lean_registers_decode(uint8_t regs[88],const uint8_t primary[49]);
void lean_registers_encode(uint8_t primary[49],const uint8_t regs[88]);
/* The immutable callbacks outlive the table; context remains per instance. */
bool lean_registers_init(struct lean_registers *,const uint8_t primary[49],const struct lean_register_io *,void *context);
/* Boot normally from journal, otherwise explicit released recovery settings:
 * ID1, baud index0 (1Mbps), position range0..4095, torque off and EEPROM locked.
 * Board source control stays inhibited after ns_store.finish(false). Standard
 * STS unlock+WRITE can create a fresh journal; no hidden recovery protocol. */
bool lean_registers_boot(struct lean_registers *,const struct ns_store *,const struct lean_register_io *,void *context);
int lean_registers_read(void *,uint8_t address,uint8_t *,unsigned length);
bool lean_registers_write(void *,uint8_t address,const uint8_t *,unsigned length,bool apply);
void lean_registers_pending(void *,bool);
uint8_t lean_registers_id(void *);
uint8_t lean_registers_status(void *);
uint8_t lean_registers_reply_level(void *);
/* Call AFTER UART transmission-complete, not DMA-empty; also call when no ACK
 * was requested. The parser must not dispatch another frame before this. */
void lean_registers_after_tx(struct lean_registers *);

/* SP4 configuration loads from the combined image; absent data starts released. */
bool lean_registers_load(struct lean_registers *,const uint8_t *primary,const struct lean_register_io *,void *context);
