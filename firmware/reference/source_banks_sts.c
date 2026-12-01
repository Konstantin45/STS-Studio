#include "source_banks_sts.h"

static uint8_t node(void *v)
{ return lean_registers_id(((struct sb_sts_router *)v)->native); }
static uint8_t status(void *v)
{ return lean_registers_status(((struct sb_sts_router *)v)->native); }
static uint8_t level(void *v)
{ return lean_registers_reply_level(((struct sb_sts_router *)v)->native); }
static int read_bank(void *v,uint8_t address,uint8_t *out,unsigned length)
{
    struct sb_sts_router *r=v;
    if(address<LS_NATIVE_BYTES)return lean_registers_read(r->native,address,out,length);
    if(address<SB_AD && r->extension_read)return r->extension_read(address,out,length);
    /* Convert the source bank's boolean return to the parser's byte count. */
    return sb_read(r->source,address,out,length)?(int)length:-1;
}
static bool write_bank(void *v,uint8_t address,const uint8_t *data,unsigned length,bool apply)
{
    struct sb_sts_router *r=v;
    if(address<LS_NATIVE_BYTES)return lean_registers_write(r->native,address,data,length,apply);
    if(address<SB_AD && apply && r->extension_write)return r->extension_write(address,data,length);
    /* lean_sts admits nonnative writes ONLY by checked unicast immediate WRITE.
     * It must never route REG_WRITE, ACTION or SYNC_WRITE here as an extension. */
    return address==SB_AE&&apply&&sb_write(r->source,address,data,length,
                r->parser->received_tick,1)==SB_OK;
}
static void pending(void *v,bool set)
{ lean_registers_pending(((struct sb_sts_router *)v)->native,set); }
static bool command(void *v,uint8_t instruction,const uint8_t *p,unsigned length)
{
    struct sb_sts_router *r=v;
    return r->native_command(r->native->io.context,instruction,p,length);
}
static bool command_valid(void *v,uint8_t instruction,const uint8_t *p,unsigned length)
{
    struct sb_sts_router *r=v;
    return !r->command_valid || r->command_valid(instruction,p,length);
}
void sb_sts_init(struct sb_sts_router *r,struct sb_state *source,struct lean_registers *native,
                 struct lean_sts *parser,uint32_t gap,
                 bool (*handler)(void *,uint8_t,const uint8_t *,unsigned))
{
    *r=(struct sb_sts_router){.source=source,.native=native,.parser=parser,.native_command=handler};
    struct lean_sts_io io={node,status,level,read_bank,write_bank,pending,handler?command:0,r,command_valid};
    lean_sts_init(parser,io,gap);
}
void sb_sts_after_tx(struct sb_sts_router *r)
{
    lean_sts_after_tx(r->parser);
    lean_registers_after_tx(r->native);
}
