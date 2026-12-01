/* Experimental raw full-resolution Flash store. No board addresses or I/O.
 * This module is not wired into any released firmware/protocol.
 */
#pragma once
#include "runtime.h"
#include <stddef.h>
enum { SP_SLOT_BYTES=5120,SP_BODY_BYTES=4844,SP_HEADER_BYTES=36,SP_CHUNK_BYTES=64 };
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
    /* Erase/program must operate only on the supplied slot. Production
     * callbacks must enforce bounds, hardware completion and released state. */
    bool (*erase)(void *,unsigned slot);
    bool (*program)(void *,unsigned slot,unsigned offset,const void *,unsigned count);
    bool (*released)(void *);
    /* Required numerical/model/table validation owned by the reference port;
     * not an optional permission to accept any CRC-correct coefficients. */
    bool (*validate)(const struct sp_profile *);
    void *context;
};
struct sp_store {
    const uint8_t *bank[2];
    struct sp_store_io io;
    uint8_t uid[12];
    int8_t active,stage;
    bool verified,preview;
    uint16_t received;
    uint32_t transaction;
};
enum sp_store_result { SP_OK,SP_BAD_COMMAND,SP_NOT_RELEASED,SP_WRONG_UID,SP_STALE,SP_BUSY,SP_BAD_CHUNK,SP_BAD_PROFILE,SP_FLASH_ERROR };
void sp_store_boot(struct sp_store *,const uint8_t *first,const uint8_t *second,const uint8_t uid[12],struct sp_store_io);
uint32_t sp_store_generation(const struct sp_store *);
const struct sp_profile *sp_store_active(const struct sp_store *);
const struct sp_profile *sp_store_effective(const struct sp_store *);
unsigned sp_store_begin(struct sp_store *,const uint8_t uid[12],uint32_t generation,uint32_t transaction,uint32_t body_crc);
unsigned sp_store_chunk(struct sp_store *,uint32_t transaction,unsigned offset,const uint8_t *,unsigned count);
unsigned sp_store_verify(struct sp_store *,uint32_t transaction);
unsigned sp_store_preview(struct sp_store *,uint32_t transaction);
unsigned sp_store_commit(struct sp_store *,uint32_t transaction);
unsigned sp_store_abort(struct sp_store *,uint32_t transaction);
unsigned sp_store_rollback(struct sp_store *,const uint8_t uid[12],uint32_t generation);
int sp_store_read(const struct sp_store *,unsigned offset,uint8_t *,unsigned count);
void sp_store_end_preview(struct sp_store *);
uint32_t sp_store_crc(const void *,unsigned count);
