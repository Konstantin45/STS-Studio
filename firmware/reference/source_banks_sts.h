#ifndef STS_SOURCE_BANKS_STS_H
#define STS_SOURCE_BANKS_STS_H
#include "source_banks.h"
#include "../../research/servoproject_runtime/lean_sts.h"
#include "../../research/servoproject_runtime/lean_registers.h"

/* STS-only routing, no extra queue/copy of a source request. Board owns these
 * three instances and their release/ownership callbacks. No raw source parser
 * or protocol-mode entry point is reachable through this router. */
struct sb_sts_router {
    struct sb_state *source;
    struct lean_registers *native;
    struct lean_sts *parser;
    bool (*native_command)(void *,uint8_t,const uint8_t *,unsigned);
    int (*extension_read)(uint8_t,uint8_t *,unsigned);
    bool (*extension_write)(uint8_t,const uint8_t *,unsigned);
    bool (*command_valid)(uint8_t,const uint8_t *,unsigned);
};
/* Initializes only the parser/router. Does NOT authorize motion, initialize
 * the source core, call sb_init, or supply an implicit calibration envelope.
 * Optional native reset/boot/factory handler uses native->io.context. */
void sb_sts_init(struct sb_sts_router *,struct sb_state *,struct lean_registers *,
                 struct lean_sts *,uint32_t gap_ticks,
                 bool (*native_command)(void *,uint8_t,const uint8_t *,unsigned));
/* Same foreground owner, after physical TX complete (or no reply requested).
 * Preserves existing native deferred commands and baud semantics. */
void sb_sts_after_tx(struct sb_sts_router *);
#endif
