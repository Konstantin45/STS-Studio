#pragma once
#include "profile_store.h"

enum { PW_STATUS=0xa1,PW_COMMAND=0xa2,PW_DATA=0xa3,PW_STATUS_SIZE=32 };
enum { PW_BEGIN=1,PW_BLOCK=2,PW_FINISH=3,PW_WINDOW=6,PW_FLASH_WINDOW=7 };
struct profile_wire {
    struct sp_store *store;
    uint16_t offset;
    uint8_t count,result,flash;
};
int profile_wire_read(struct profile_wire *,uint8_t,uint8_t *,unsigned);
bool profile_wire_write(struct profile_wire *,const uint8_t *,unsigned);
void profile_write_begin(void);
void profile_write_finish(void);
