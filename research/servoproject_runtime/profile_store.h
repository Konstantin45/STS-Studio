/* Experimental raw full-resolution Flash store. No board addresses or I/O.
 * This module is not wired into any released firmware/protocol.
 */
#pragma once
#include "runtime.h"
#include <stddef.h>
enum { SP_SLOT_BYTES=5120,SP_BODY_BYTES=4844,SP_HEADER_BYTES=64,SP_CHUNK_BYTES=64 };
enum { SP_INTERNAL_FEEDFORWARD=1,SP_PWM_INVERTED=2 };
struct sp_provenance {
    uint32_t stage_mask,method_revision;
    uint8_t chain_id[16];
    uint32_t reserved[2];
};
struct sp_profile {
    int16_t force[512],friction[512],output[1025];
    uint16_t pwm[256],alignment;
    struct sp_plant plant;
    float maximum_velocity,stall_current,back_emf,output_scaling;
    struct sp_gains initial_gains;
    struct sp_provenance provenance;
    uint8_t flags,reserved[3];
};
_Static_assert(sizeof(struct sp_profile)==SP_BODY_BYTES,"full raw profile layout");
struct sp_store_io {
    /* Atomic released/quiescent ownership; detach ALL controller Flash views
     * and inhibit commands before returning true, before any Flash mutation. */
    bool (*enter)(void *);
    bool (*quiescent)(void *);
    bool (*erase)(void *);
    bool (*program)(void *,unsigned offset,const void *,unsigned count);
    /* Rebind while released, then release update ownership. NULL keeps STS
     * recovery/control inhibit. Never restore torque/goal/protocol state. */
    void (*finish)(void *,const struct sp_profile *);
    /* Required numerical/model/table validation owned by the reference port;
     * not an optional permission to accept any CRC-correct coefficients. */
    bool (*validate)(const struct sp_profile *);
    void *context;
};
struct sp_store_request {
    uint8_t uid[12],archive_receipt[16];
    uint32_t prior_generation,prior_record_crc,generation,transaction,body_crc;
    bool prior_valid;
};
struct sp_store_status {
    uint8_t uid[12],archive_receipt[16];
    uint32_t generation,stage_generation,transaction,body_crc,record_crc;
    uint16_t received;
    bool valid,updating,verified;
};
struct sp_store {
    const uint8_t *slot;
    struct sp_store_io io;
    uint8_t uid[12];
    bool valid,updating,verified;
    uint16_t received;
    uint32_t transaction,record_crc;
};
enum sp_store_result { SP_OK,SP_BAD_COMMAND,SP_NOT_RELEASED,SP_WRONG_UID,SP_STALE,SP_BUSY,SP_BAD_CHUNK,SP_BAD_PROFILE,SP_FLASH_ERROR };
void sp_store_boot(struct sp_store *,const uint8_t *slot,const uint8_t uid[12],struct sp_store_io);
uint32_t sp_store_generation(const struct sp_store *);
const struct sp_profile *sp_store_active(const struct sp_store *);
void sp_store_status(const struct sp_store *,struct sp_store_status *);
unsigned sp_store_begin(struct sp_store *,const struct sp_store_request *);
unsigned sp_store_chunk(struct sp_store *,uint32_t transaction,unsigned offset,const uint8_t *,unsigned count);
unsigned sp_store_verify(struct sp_store *,uint32_t transaction);
unsigned sp_store_commit(struct sp_store *,uint32_t transaction);
unsigned sp_store_abort(struct sp_store *,uint32_t transaction);
/* Raw entire slot, including invalid/staging bytes and erased tail. */
int sp_store_read(const struct sp_store *,unsigned offset,uint8_t *,unsigned count);
uint32_t sp_store_crc(const void *,unsigned count);
