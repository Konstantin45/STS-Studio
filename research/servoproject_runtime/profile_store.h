/* SP4 single slot; direct writes remain inactive until the normal coldboot load. */
#pragma once
#include "runtime.h"
#include <stddef.h>
enum { SP_SLOT_BYTES=5120,SP_BODY_BYTES=4844,SP_HEADER_BYTES=16,SP_CHUNK_BYTES=64 };
enum { SP_SLOT_OFFSET=0x6400,SP_FLASH_BYTES=32768,SP_NATIVE_OFFSET=5048,
       SP_NATIVE_BYTES=49,SP_CRC_OFFSET=5112,SP_MARKER_OFFSET=5118,SP_MARKER=0x5a3c };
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
struct sp_store_status {
    uint8_t uid[12];
    uint32_t generation,body_crc;
    uint16_t received;
    bool valid,updating;
};
struct sp_store {
    const uint8_t *slot;
    uint8_t uid[12];
    bool valid;
    uint32_t body_crc;
};
enum sp_store_result { SP_OK,SP_BAD_COMMAND };
void sp_store_boot(struct sp_store *,const uint8_t *slot,const uint8_t uid[12]);
uint32_t sp_store_generation(const struct sp_store *);
const struct sp_profile *sp_store_active(const struct sp_store *);
void sp_store_status(const struct sp_store *,struct sp_store_status *);
const uint8_t *sp_store_native(const struct sp_store *);
/* Raw entire slot, including invalid/staging bytes and erased tail. */
int sp_store_read(const struct sp_store *,unsigned offset,uint8_t *,unsigned count);
int sp_store_read_flash(const struct sp_store *,unsigned offset,uint8_t *,unsigned count);
uint32_t sp_store_crc(const void *,unsigned count);
