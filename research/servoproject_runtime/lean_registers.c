#include "lean_registers.h"
#include "settings_store.h"
#include <string.h>

static uint16_t word(const uint8_t *p) { return (uint16_t)(p[0]|(uint16_t)p[1]<<8); }
static bool persistent(unsigned a) { return a<40 || (a>=78 && a<87); }
static bool writable(unsigned a) { return (a>=5 && a<56) || (a>=78 && a<87); }
static bool valid_config(const uint8_t *p)
{
    uint16_t low=word(p+9),high=word(p+11);
    return p[0]==3 && p[3]==9 && p[4]==3 && p[5]<254 && p[6]<8 && p[8]<=2 &&
           low<=4095 && high<=4095 && (p[33] ? low<=high : low<high) &&
           word(p+16)<=1000 && p[33]<=4;
}

bool lean_registers_decode(uint8_t regs[88],const uint8_t payload[49])
{
    memset(regs,0,LR_BYTES);
    memcpy(regs,payload,40);memcpy(regs+78,payload+40,9);
    regs[48]=regs[16];regs[49]=regs[17];regs[55]=1;
    return valid_config(regs);
}

void lean_registers_encode(uint8_t payload[49],const uint8_t regs[88])
{
    memcpy(payload,regs,40);memcpy(payload+40,regs+78,9);
}

bool lean_registers_init(struct lean_registers *s,const uint8_t payload[49],const struct lean_register_io *io,void *context)
{
    memset(s,0,sizeof(*s));s->io=io;s->context=context;
    if (!io || !io->released || !io->source_owned || !io->snapshot || !io->validate || !io->apply ||
        !io->persist || !io->release || !io->baud_after_tx) return false;
    return lean_registers_decode(s->regs,payload);
}

bool lean_registers_boot(struct lean_registers *s,const struct ns_store *store,const struct lean_register_io *io,void *context)
{
    uint8_t payload[LR_PERSISTENT_BYTES];
    return lean_registers_load(s,ns_store_read(store,payload)?payload:0,io,context);
}

bool lean_registers_load(struct lean_registers *s,const uint8_t *primary,const struct lean_register_io *io,void *context)
{
    if(primary && lean_registers_init(s,primary,io,context))return true;
    uint8_t payload[LR_PERSISTENT_BYTES];
    /* These are explicit recovery values, not recovered or factory settings.
     * Reading/rewriting native settings remains possible without any profile. */
    memset(payload,0,sizeof payload);
    payload[0]=3;payload[3]=9;payload[4]=3;payload[5]=1;payload[8]=1;
    payload[11]=255;payload[12]=15;payload[16]=120; /* 12% recovery drive ceiling */
    if(!lean_registers_init(s,payload,io,context))return false;
    s->recovered_settings=true;s->io->release(s->context);return true;
}

static bool refresh(struct lean_registers *s)
{
    uint8_t status[22],torque,pending=s->regs[64];
    if (!s->io->snapshot(s->context,status,&torque) || torque>1) return false;
    memcpy(s->regs+56,status,22);s->regs[64]=pending;s->regs[40]=torque;
    return true;
}

int lean_registers_read(void *ctx,uint8_t address,uint8_t *out,unsigned length)
{
    struct lean_registers *s=ctx;
    if (!out || !length || address>=87 || length>87u-address || !refresh(s)) return -1;
    memcpy(out,s->regs+address,length);return (int)length;
}

bool lean_registers_write(void *ctx,uint8_t address,const uint8_t *data,unsigned length,bool apply)
{
    struct lean_registers *s=ctx;
    uint8_t candidate[88],primary[49];
    unsigned a,kind=0;
    bool save=false,changed=false;
    if (!data || !length || address>=87 || length>87u-address) return false;
    /* This exact stop is available despite alarms, stale telemetry, EEPROM
     * lock, invalid old settings or another source-bank movement owner. */
    if (address==40 && length==1 && !data[0]) {
        if (apply) { s->io->release(s->context);s->regs[40]=0; }
        return true;
    }
    if (s->baud_pending) return false;
    for(a=address;a<address+length;a++) {
        if (!writable(a)) return false;
        if (persistent(a)) save=true;
        kind |= (a>=40 && a<50) ? LR_CONTROL : LR_CONFIG;
    }
    if (s->io->source_owned(s->context) || !refresh(s)) return false;
    memcpy(candidate,s->regs,LR_BYTES);memcpy(candidate+address,data,length);
    if (!valid_config(candidate) || candidate[40]>1 || candidate[55]>1 || word(candidate+48)>1000) return false;
    if (save && s->regs[55]) return false;
    if ((kind&LR_CONFIG) && (!s->io->released(s->context) || candidate[40])) return false;
    if (!s->io->validate(s->context,candidate,address,length,kind)) return false;
    if (!apply) return true;
    changed=memcmp(s->regs+address,candidate+address,length)!=0;
    if (save && (changed || s->recovered_settings)) {
        /* No buffer overrun: primary uses the exact49-byte legacy grouping. */
        memcpy(primary,candidate,40);memcpy(primary+40,candidate+78,9);
        if (!s->io->persist(s->context,primary)) { s->recovered_settings=true;return false; }
        s->recovered_settings=false;
    }
    if (changed || (kind&LR_CONTROL))
        s->io->apply(s->context,candidate,address,length,kind);
    if (candidate[6]!=s->regs[6]) {
        s->deferred_baud=candidate[6];s->baud_pending=true;
    }
    memcpy(s->regs,candidate,LR_BYTES);
    return true;
}

void lean_registers_pending(void *ctx,bool pending) { ((struct lean_registers *)ctx)->regs[64]=(uint8_t)pending; }
uint8_t lean_registers_id(void *ctx) { return ((struct lean_registers *)ctx)->regs[5]; }
uint8_t lean_registers_status(void *ctx)
{
    struct lean_registers *s=ctx;
    return refresh(s) ? s->regs[65] : 0x40;
}
uint8_t lean_registers_reply_level(void *ctx) { return ((struct lean_registers *)ctx)->regs[8]; }
void lean_registers_after_tx(struct lean_registers *s)
{
    if (s->baud_pending) {
        uint8_t index=s->deferred_baud;s->baud_pending=false;
        s->io->baud_after_tx(s->context,index);
    }
}
