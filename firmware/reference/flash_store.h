#pragma once
#include <stdbool.h>
#include <stdint.h>
enum { REF_PROFILE_BASE=0x08006000u,REF_PROFILE_BYTES=5120,
       REF_SETTINGS_BASE=0x08007400u,REF_SETTINGS_BYTES=1024 };
/* Foreground only, after board_unbind/exclusive released ownership.
 * App/boot, cross-partition operations and unaligned writes are rejected. */
bool reference_flash_erase(uint32_t address,unsigned bytes);
bool reference_flash_program(uint32_t address,const void *data,unsigned bytes);
