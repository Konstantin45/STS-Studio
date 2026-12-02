#pragma once
#include <stdbool.h>
#include <stdint.h>
enum { PV_BASE=0x08006400u, PV_BYTES=5120, PV_CRC=5112, PV_MARKER=5118 };
enum pv_result { PV_READ_ONLY=1,PV_WRONG_UID,PV_BAD_RECORD,PV_ALREADY,PV_WRITTEN,PV_FLASH_ERROR };
uint32_t pv_crc(const void *,unsigned);
bool pv_valid(const uint8_t *);
enum pv_result pv_apply(const uint8_t *slot,const uint8_t *image,
                       const uint8_t expected_uid[12],const uint8_t actual_uid[12],bool read_only);
