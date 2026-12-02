#pragma once
#include <stdint.h>
/* Only the released SP4 endpoint calls this: fixed erase or bounded halfwords.
 * The existing watchdog is running; no Flash readback or CRC pass is done. */
void profile_flash(unsigned offset,const uint8_t *data,unsigned bytes);
