/* Candidate native settings journal. No physical address or Flash driver. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { NS_PAGE_BYTES=1024, NS_RECORD_BYTES=64, NS_RECORDS=16, NS_PAYLOAD_BYTES=49 };
struct ns_store_io {
    /* Acquire foreground ownership only while released, with no source owner.
     * Inhibit control until finish; no concurrent page access or ISR Flash I/O. */
    bool (*enter)(void *);
    bool (*quiescent)(void *);
    bool (*erase)(void *); /* exactly this one 1024-byte page */
    bool (*program)(void *,unsigned page_offset,const void *,unsigned count);
    /* Keep torque released. Invalid storage requires known STS recovery.
     * Do not update native RAM here: persist's caller applies it on true only. */
    void (*finish)(void *,bool valid);
    bool (*validate)(const uint8_t primary[49]);
    void *context;
};
struct ns_store {
    const uint8_t *page;
    struct ns_store_io io;
    uint32_t generation;
    uint8_t active,next;
    bool valid,busy;
};
void ns_store_boot(struct ns_store *,const uint8_t page[1024],struct ns_store_io);
bool ns_store_write(struct ns_store *,const uint8_t primary[49]);
bool ns_store_read(const struct ns_store *,uint8_t primary[49]);
uint32_t ns_store_generation(const struct ns_store *);
